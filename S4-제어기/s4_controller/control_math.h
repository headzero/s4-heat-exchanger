#pragma once

#include <math.h>
#include <stddef.h>
#include <stdint.h>

struct FlowPoint {
  float rpm;
  float m3h;
};

// Measure each fan's installed flow over several steady operating points.
// Replace each {0, 0} placeholder with a list of real {RPM, m3/h} pairs
// in ascending order (minimum two). The default tables disable estimation.
constexpr FlowPoint SUPPLY_CAL[] = {{0, 0}};
constexpr FlowPoint EXHAUST_CAL[] = {{0, 0}};

template <size_t N>
inline float calibratedFlow(float rpm, const FlowPoint (&table)[N]) {
  if (N < 2 || !isfinite(rpm) || rpm <= 0) return NAN;
  for (size_t i = 0; i < N; ++i) {
    if (!isfinite(table[i].rpm) || !isfinite(table[i].m3h) ||
        table[i].rpm < 0 || table[i].m3h < 0) return NAN;
    if (i > 0 && (table[i].rpm <= table[i-1].rpm ||
                  table[i].m3h <= table[i-1].m3h)) return NAN;
  }
  if (rpm < table[0].rpm || rpm > table[N-1].rpm) return NAN;
  for (size_t i = 1; i < N; ++i) {
    if (rpm <= table[i].rpm) {
      const FlowPoint &lo = table[i-1], &hi = table[i];
      return lo.m3h + (rpm - lo.rpm) * (hi.m3h - lo.m3h) / (hi.rpm - lo.rpm);
    }
  }
  return NAN;
}

// Supply-air sensible temperature recovery. Works in heating and cooling.
// Leave out-of-range values visible to diagnose gain, leakage or transients.
inline float supplyRecovery(float oa, float sa, float ra) {
  if (!isfinite(oa) || !isfinite(sa) || !isfinite(ra) || fabsf(ra - oa) < 3.0f)
    return NAN;
  return 100.0f * (sa - oa) / (ra - oa);
}

// Magnus/Sonntag dew point over water (deg C), Sensirion humidity application note.
inline float dewPoint(float temperature, float humidity) {
  if (!isfinite(temperature) || temperature < -45 || temperature > 60 ||
      !isfinite(humidity) || humidity <= 0 || humidity > 100) return NAN;
  const float gamma = logf(humidity / 100.0f) + 17.62f * temperature / (243.12f + temperature);
  const float dew = 243.12f * gamma / (17.62f - gamma);
  return dew < -45 ? NAN : dew;
}

inline uint8_t shtCrc(const uint8_t *data) {
  uint8_t crc = 0xff;
  for (int i = 0; i < 2; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1;
    }
  }
  return crc;
}
