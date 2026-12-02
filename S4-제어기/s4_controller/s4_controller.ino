// Target: ESP32-C3-DevKitM-1, Arduino-ESP32 3.x, Adafruit SSD1306 + GFX.
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_SSD1306.h>
#include "control_math.h"

constexpr uint8_t SDA_PIN = 0, SCL_PIN = 1, BUTTON_PIN = 3;
constexpr uint8_t PWM_PIN[] = {4, 5}, TACH_PIN[] = {6, 7};
constexpr uint8_t MUX_ADDR = 0x70, SENSOR_ADDR = 0x44, OLED_ADDR = 0x3c;
constexpr uint8_t PULSES_PER_REV[] = {2, 2};
constexpr uint8_t SPEED[] = {0, 25, 50, 75, 100};
constexpr uint32_t SAMPLE_MS = 2000, SETTLE_MS = 30000;
const char *const PROBE[] = {"OA", "SA", "RA", "EA"};
const char *const FAN[] = {"SUPPLY", "EXHAUST"};

Preferences prefs;
Adafruit_SSD1306 oled(128, 64, &Wire, -1, 100000, 100000);
bool haveScreen, havePrefs, busReady;
bool pwmReady[2];
uint8_t speedStep[] = {2, 2};
uint8_t page = 0;
float tempC[4] = {NAN, NAN, NAN, NAN}, rh[4] = {NAN, NAN, NAN, NAN};
float rpm[2] = {NAN, NAN}, flow[2] = {NAN, NAN};
float efficiency = NAN;
bool muxOk = false, spinningUp = true, settling = true;
uint32_t bootMs, lastSample, lastChange;
volatile uint32_t pulses[2] = {};
portMUX_TYPE tachMux = portMUX_INITIALIZER_UNLOCKED;

void ARDUINO_ISR_ATTR supplyPulse() {
  portENTER_CRITICAL_ISR(&tachMux);
  ++pulses[0];
  portEXIT_CRITICAL_ISR(&tachMux);
}
void ARDUINO_ISR_ATTR exhaustPulse() {
  portENTER_CRITICAL_ISR(&tachMux);
  ++pulses[1];
  portEXIT_CRITICAL_ISR(&tachMux);
}

bool writeByte(uint8_t address, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

void sampleAir() {
  // Never keep a stale channel or sensor reading after an I2C/CRC fault.
  muxOk = busReady && writeByte(MUX_ADDR, 0);
  for (uint8_t ch = 0; ch < 4; ++ch) {
    tempC[ch] = rh[ch] = NAN;
    if (!muxOk) continue;
    if (!writeByte(MUX_ADDR, 1 << ch)) {
      muxOk = false;
      continue;
    }
    if (!writeByte(SENSOR_ADDR, 0xfd)) continue;
    delay(10);  // SHT4x high-precision conversion, heater disabled.
    uint8_t frame[6];
    if (Wire.requestFrom(SENSOR_ADDR, sizeof(frame)) != sizeof(frame)) continue;
    for (uint8_t &b : frame) b = Wire.read();
    if (shtCrc(frame) != frame[2] || shtCrc(frame + 3) != frame[5]) continue;
    uint16_t rawT = (uint16_t(frame[0]) << 8) | frame[1];
    uint16_t rawRH = (uint16_t(frame[3]) << 8) | frame[4];
    tempC[ch] = -45.0f + 175.0f * rawT / 65535.0f;
    rh[ch] = constrain(-6.0f + 125.0f * rawRH / 65535.0f, 0.0f, 100.0f);
  }
  if (busReady && !writeByte(MUX_ADDR, 0)) muxOk = false;
}

void driveFan(uint8_t fan, uint8_t percent) {
  // N-MOS gate duty is the complement of the fan pin's high/open duty.
  const uint32_t gateDuty = ((100 - percent) * 255U + 50) / 100;
  if (pwmReady[fan]) pwmReady[fan] = ledcWrite(PWM_PIN[fan], gateDuty);
}

void changeSpeed(uint8_t fan) {
  speedStep[fan] = (speedStep[fan] + 1) % sizeof(SPEED);
  if (havePrefs) prefs.putUChar(fan ? "ea" : "sa", speedStep[fan]);
  if (!spinningUp) driveFan(fan, SPEED[speedStep[fan]]);
  lastChange = millis();
  settling = true;
  efficiency = NAN;
  flow[fan] = NAN;
}

void handleButton(uint32_t now) {
  static bool rawLast = false, stable = false, held = false;
  static uint32_t lastEdge = 0, pressStart = 0;
  bool raw = digitalRead(BUTTON_PIN) == LOW;
  if (raw != rawLast) {
    rawLast = raw;
    lastEdge = now;
  }
  if (raw != stable && now - lastEdge >= 30) {
    stable = raw;
    if (stable) {
      pressStart = now;
      held = false;
    } else if (!held) {
      page = (page + 1) % 5;
    }
  }
  if (stable && !held && now - pressStart >= 900) {
    held = true;
    if (page == 1 || page == 2) changeSpeed(page - 1);
  }
}

const char *fanStatus() {
  for (int i = 0; i < 2; ++i) {
    if (!pwmReady[i]) return "PWM?";
    if (SPEED[speedStep[i]] == 0) return "FAN OFF";
    if (!isfinite(rpm[i]) || rpm[i] <= 0) return "TACH?";
  }
  if (spinningUp || settling) return "SETTLING";
  return "OK";
}

const char *effStatus() {
  if (!muxOk) return "MUX?";
  if (!isfinite(tempC[0]) || !isfinite(tempC[1]) || !isfinite(tempC[2]))
    return "SENSOR?";
  if (fabsf(tempC[2] - tempC[0]) < 3) return "SMALL dT";
  return fanStatus();
}

const char *condensationHint() {
  const float dew = dewPoint(tempC[2], rh[2]);
  if (!muxOk || !isfinite(dew) || !isfinite(tempC[3]) || !isfinite(tempC[0]) ||
      tempC[2] - tempC[0] < 3 || strcmp(fanStatus(), "OK") != 0) return "--";
  return tempC[3] <= dew ? "RISK" : "ABOVE DEW";
}

void updateReadings(uint32_t now) {
  uint32_t count[2];
  portENTER_CRITICAL(&tachMux);
  for (int i = 0; i < 2; ++i) {
    count[i] = pulses[i];
    pulses[i] = 0;
  }
  portEXIT_CRITICAL(&tachMux);
  const uint32_t elapsed = now - lastSample;
  lastSample = now;
  for (int i = 0; i < 2; ++i) {
    rpm[i] = 60000.0f * count[i] / (elapsed * float(PULSES_PER_REV[i]));
    const float predicted = i ? calibratedFlow(rpm[i], EXHAUST_CAL)
                              : calibratedFlow(rpm[i], SUPPLY_CAL);
    flow[i] = !spinningUp && !settling && pwmReady[i] && SPEED[speedStep[i]]
                  ? predicted : NAN;
  }
  sampleAir();
  efficiency = strcmp(effStatus(), "OK") == 0
                   ? supplyRecovery(tempC[0], tempC[1], tempC[2]) : NAN;
}

void printValue(Print &out, float value, uint8_t places = 1) {
  if (isfinite(value)) out.print(value, places);
  else out.print("--");
}

void drawScreen() {
  if (!haveScreen) return;
  oled.clearDisplay();
  oled.setCursor(0, 0);
  if (page == 0) {
    oled.println("AIR    degC     %RH");
    for (uint8_t i = 0; i < 4; ++i) {
      oled.print(PROBE[i]); oled.setCursor(38, oled.getCursorY());
      printValue(oled, tempC[i]); oled.setCursor(89, oled.getCursorY());
      printValue(oled, rh[i]); oled.println();
    }
    if (!muxOk) oled.println("I2C MUX?");
  } else if (page == 1 || page == 2) {
    uint8_t i = page - 1;
    oled.print(FAN[i]); oled.println(" FAN");
    oled.print("PWM cmd  "); oled.print(SPEED[speedStep[i]]); oled.println("%");
    oled.print("Tach     "); printValue(oled, rpm[i], 0); oled.println(" RPM");
    oled.print("Est flow "); printValue(oled, flow[i]); oled.println(" m3/h");
    if (!pwmReady[i]) oled.println("PWM ERROR");
    else if (spinningUp && SPEED[speedStep[i]]) oled.println("STARTING 100%");
    else if (SPEED[speedStep[i]] && rpm[i] == 0) oled.println("CHECK FAN/TACH");
    oled.println("Hold: change speed");
  } else if (page == 3) {
    oled.println("SENSIBLE / SUPPLY");
    oled.print("Temp eff "); printValue(oled, efficiency); oled.println("%");
    oled.print("RA-OA    "); printValue(oled, tempC[2] - tempC[0]); oled.println(" C");
    oled.print("SA-OA    "); printValue(oled, tempC[1] - tempC[0]); oled.println(" C");
    oled.println(effStatus());
    if (isfinite(efficiency) && (efficiency < 0 || efficiency > 100))
      oled.println("CHECK CONDITIONS");
  } else {
    oled.println("WINTER CONDENSATION");
    oled.print("RA dew   "); printValue(oled, dewPoint(tempC[2], rh[2])); oled.println(" C");
    oled.print("EA air   "); printValue(oled, tempC[3]); oled.println(" C");
    oled.print("Hint     "); oled.println(condensationHint());
  }
  oled.display();
}

void reportSerial() {
  for (uint8_t i = 0; i < 4; ++i) {
    Serial.print(PROBE[i]); Serial.print('='); printValue(Serial, tempC[i]);
    Serial.print("C/"); printValue(Serial, rh[i]); Serial.print("% ");
  }
  for (uint8_t i = 0; i < 2; ++i) {
    Serial.print(FAN[i]); Serial.print('='); Serial.print(SPEED[speedStep[i]]);
    Serial.print("%/"); printValue(Serial, rpm[i], 0); Serial.print("rpm/");
    printValue(Serial, flow[i]); Serial.print("est_m3h ");
  }
  Serial.print("supply_temp_eff="); printValue(Serial, efficiency);
  Serial.print("% ["); Serial.print(effStatus()); Serial.print("] RA_dew=");
  printValue(Serial, dewPoint(tempC[2], rh[2]));
  Serial.print("C cond_hint="); Serial.println(condensationHint());
}

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  havePrefs = prefs.begin("s4-fans", false);
  for (uint8_t i = 0; i < 2; ++i) {
    if (havePrefs) speedStep[i] = prefs.getUChar(i ? "ea" : "sa", 2);
    if (speedStep[i] >= sizeof(SPEED)) speedStep[i] = 2;
    pinMode(TACH_PIN[i], INPUT);  // external 3.3 V pull-up on each open collector
    pwmReady[i] = ledcAttach(PWM_PIN[i], 25000, 8);
    driveFan(i, SPEED[speedStep[i]] ? 100 : 0);
  }
  attachInterrupt(TACH_PIN[0], supplyPulse, FALLING);
  attachInterrupt(TACH_PIN[1], exhaustPulse, FALLING);
  busReady = Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(30);
  if (busReady) {
    writeByte(MUX_ADDR, 0);
    Wire.beginTransmission(OLED_ADDR);
    haveScreen = Wire.endTransmission() == 0 &&
                 oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, false, false);
    if (haveScreen) {
      oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE); oled.setTextWrap(false);
    }
  }
  bootMs = lastSample = lastChange = millis();
  Serial.println("S4 115200: s/e cycles supply/exhaust PWM; ? prints readings");
  drawScreen();
}

void loop() {
  uint32_t now = millis();
  handleButton(now);
  if (Serial.available()) {
    const int key = Serial.read();
    if (key == 's') changeSpeed(0);
    if (key == 'e') changeSpeed(1);
    if (key == '?') reportSerial();
  }
  // Input processing may record a speed change on the next millisecond.
  now = millis();
  if (spinningUp && now - bootMs >= 2000) {
    spinningUp = false;
    for (int i = 0; i < 2; ++i) driveFan(i, SPEED[speedStep[i]]);
    lastChange = now;
  }
  if (settling && now - lastChange >= SETTLE_MS) settling = false;
  if (now - lastSample >= SAMPLE_MS) {
    updateReadings(now);
    reportSerial();
  }
  static uint8_t lastPage = 0;
  static uint32_t lastDraw = 0;
  if (page != lastPage || now - lastDraw >= 500) {
    lastPage = page;
    lastDraw = now;
    drawScreen();
  }
  delay(2);
}
