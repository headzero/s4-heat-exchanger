# S4 판형 열교환기

Bambu Lab A1으로 출력하는 4회 반전 대향류 열교환기 시제품입니다. 홀수 급기층 20개와 짝수 배기층 20개를 교대로 쌓고, 실내측 분배실에 120 mm 팬 두 개를 장착합니다.

## ESP32-C3 팬·온습도 제어기

실내 팬 두 개를 독립 제어하고 코어 네 포트의 온습도, 팬 RPM, 급기 온도 회수율과 겨울 결로 참고값을 읽습니다. 팬별 실측 보정표를 입력하면 OLED와 시리얼에 추정 풍량도 표시합니다.

[배선도·준비물·보정 방법](S4-제어기/README.md) · [펌웨어 소스 ZIP](https://github.com/headzero/s4-heat-exchanger/releases/download/controller-v0.1.0/S4-ESP32C3-controller-v0.1.0.zip)

## v0.5.1 시험판 · 40층 바닥막 경량판

경량판의 빈 공간 15곳에 0.40 mm 바닥을 두고 그 위의 리브와 보강대를 유지합니다. v0.4.0의 40층 외장과 팬 모듈을 사용합니다.

[프레임 한 장 STL](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.5.1/frame_light_floor_pla04.stl) · [40층 전체 출력 ZIP](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.5.1/S4-light-floor-40-print-pack.zip) · [조립 3MF](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.5.1/S4-light-floor-40.3mf) · [단면과 출력 안내](S4-제작모델/바닥막-경량프레임/제작안내.md)

## v0.5.0 시험판 · 경량 공용판과 30층 분배실

유로 바깥만 비운 공용판으로 40층 외장을 재사용하거나 전용 30층 부품으로 코어를 126 mm로 낮출 수 있습니다. A1 동일 조건에서 경량판 한 장은 49.18 g, 1시간 33분입니다.

[경량판 STL](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.5.0/frame_light_pla04.stl) · [30층 전체 출력 ZIP](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.5.0/S4-light-30-print-pack.zip) · [전체 조립 3MF](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.5.0/S4-light-30.3mf) · [강도·출력량·풍량과 회수율 비교](S4-제작모델/경량프레임/제작안내.md)

## v0.4.0 시험판 · 공용 프레임과 실내 팬 커버

같은 0.40 mm 프레임 40장을 같은 방향으로 쌓습니다. 실내 급기·배기의 구분은 양끝 빗살이 담당합니다. 두 팬을 개별 커버 안에 넣고 실내 배기 빗살의 20개 슬롯에 곡선 베인을 추가했습니다.

[전체 출력 ZIP](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.4.0/S4-enclosed-print-pack.zip) · [전체 조립 3MF](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.4.0/S4-enclosed-assembly.3mf) · [단면과 제작 안내](S4-제작모델/실내-팬모듈/제작안내.md) · [팬 커버 조립](S4-제작모델/실내-팬모듈/팬커버-조립.md)

## v0.3.1 시험판 · 0.40 mm 막과 리브 국부 보강

넓은 바닥막을 0.20 mm 두 겹으로 출력하고 리브와 반원형 베인을 잇는 띠에서만 한 겹을 더 쌓습니다. 기존 덮개와 빗살 분배실에 끼울 수 있습니다. 먼저 홀수층과 짝수층 한 장씩으로 평탄도와 기밀을 시험하세요.

[출력 패키지 ZIP](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.3.1/S4-PLA04-print-pack.zip) · [전체 조립 3MF](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.3.1/S4-PLA04-assembly.3mf) · [단면 그림과 출력 안내](S4-제작모델/PLA-리브보강/제작안내.md)

## v0.3 PLA 바닥막 일체형

**[PLA 일체형 출력 ZIP](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.3.0/S4-PLA-print-pack.zip)** · [박판 없는 실척 조립 3MF](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.3.0/S4-PLA-assembly.3mf) · [출력 조건과 조립 순서](S4-제작모델/PLA-일체형/제작안내.md)

0.60 mm PLA 막과 3.60 mm 높이의 보강 리브를 프레임과 함께 출력합니다. 4.20 mm 층간 피치를 유지해 v0.2 바닥판, 덮개, 커버, 빗살 분배실을 재사용할 수 있습니다. 기존 장비에는 새 홀수층·짝수층만 각각 20개 필요합니다.

![PLA 막과 유로 단면](S4-제작모델/PLA-일체형/PLA-단면과-조립.png)

## 알루미늄 박판형 다운로드

**[v0.2.0 출력 패키지 ZIP 다운로드](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.2.0/S4-print-pack.zip)** · [조립 3MF 다운로드](https://github.com/headzero/s4-heat-exchanger/releases/download/v0.2.0/S4-assembly.3mf) · [출력 수량과 조립 안내](S4-제작모델/출력과-조립.md)

![커버 끼우기와 나사 체결](S4-제작모델/커버-체결순서.png)

## v0.2 커버 체결 방식

측면 커버 두 개를 끼워 40층 적층판을 잡고, 빗살형 분배실을 양 끝에서 짧은 M4 나사로 고정합니다. 긴 전산봉을 쓰던 v0.1 제작 파일은 [이전 릴리스](https://github.com/headzero/s4-heat-exchanger/releases/tag/v0.1.0)에 보관했습니다.

- [프레임과 커버 STL](S4-제작모델/stl) · [분배실과 덕트 칼라 STL](S4-제작모델/분배실)
- [실물 크기 가스켓 재단선](S4-제작모델/분배실/comb-face-gasket.svg) · [전체 조립 구조 그림](S4-제작모델/조립구조.png)
- [유로 계산기](열교환기-모형/S자-유로-계산기.html)는 HTML 파일을 내려받아 브라우저에서 엽니다. 같은 폴더의 3MF와 분해도는 초기 직선형의 참고 자료입니다.

제작용 STL을 A1 설정으로 슬라이싱하고 조립 간섭과 빗살형 포트 연결을 확인했습니다. 실물 출력 공차·기밀·체결력·풍량 및 열회수율은 시제품에서 검증해야 합니다.
