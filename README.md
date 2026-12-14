# 배리어프리 스마트 버스 정류장 (Accessible Smart Bus Stop)

마이크로컨트롤러응용 기말 프로젝트 · Arduino UNO R3 · PlatformIO

교통약자를 위한 스마트 정류장 모형입니다. 승객이 키오스크에서 승차를 요청하면 버스가 다가오고, 정류장이 초음파 센서로 접근과 정차를 감지합니다. 버스가 멈추면 서보모터가 승차 발판을 버스 문 쪽으로 펼치고, 승차가 끝나면 발판을 접은 뒤 버스가 출발합니다. 진행 상황은 NeoPixel, LED, 부저로 빛과 소리를 함께 써서 알려 줍니다.

## 폴더 구성

```
platformio.ini        보드·라이브러리 설정 (환경: main, hw_test)
src/main.cpp          본 프로그램 (상태 머신, 인터럽트, PWM, ADC, UART)
src/hw_test.cpp       부품 점검 프로그램 (시리얼 메뉴로 부품 하나씩 시험)
include/              헤더 폴더 (설명은 include/README)
pc/bus_stop_monitor.py  PC 모니터 프로그램 (Python, tkinter + pyserial)
docs/index.html       웹 모니터 사이트 (HTML + Web Serial, GitHub Pages)
```

## 사용 부품 · 핀

| 핀 | 부품 | 비고 |
|---|---|---|
| D2 | 비상정지 버튼 | INT0 |
| D3 | 승차 요청 버튼 | INT1 |
| D4 | 승차 완료 버튼 | 폴링 |
| D5 | TB6612FNG PWMA | N20 모터 속도 (PWM) |
| D6 | 조명 LED | PWM |
| D7 | 릴레이 IN | 모터 전원(VM) 차단 |
| D8 | SG90 서보 | 승차 발판 |
| D9 | 수동 부저 | tone() |
| D10 / D11 | HC-SR04 Trig / Echo | 버스 접근 감지 |
| D12 | DHT22 | 온습도 (음속 보정) |
| D13 | NeoPixel Ring 16구 (RGBW) | 상태 표시 |
| A0 | 가변저항 B10K | 버스 속도 (ADC) |
| A1 | 조도센서 GL5528 | 야간 조명 (ADC) |
| A2~A5 | LED 4개 | 도착·승차 카운트다운 |

TB6612FNG: AIN1 = 5V, AIN2 = GND, STBY = 5V 고정 연결. 서보·NeoPixel·릴레이 COM은 5V 어댑터 전원, GND는 Arduino와 공통.

## 빌드 · 업로드

```bash
pio run -e main -t upload      # 본 프로그램
pio run -e hw_test -t upload   # 부품 점검 프로그램
pio device monitor             # 시리얼 모니터 (9600)
```

VS Code에서는 하단 상태 표시줄에서 환경(`env:main` / `env:hw_test`)을 고른 뒤 Upload를 누르면 됩니다.

## PC 모니터 프로그램

```bash
cd pc
pip install -r requirements.txt
python bus_stop_monitor.py
```

포트를 고르고 **연결**을 누르면 현재 상태(색상), 버스 거리, 모터 PWM, 온습도, 조도, 정차 시간, 예상 도착 시간이 실시간으로 표시됩니다. 버튼으로 승차 요청, 승차 완료, 비상정지, 상태 조회, 정차 시간 설정을 할 수 있습니다. PlatformIO 시리얼 모니터와 같은 포트를 동시에 열 수 없으니 모니터를 먼저 닫으세요.

## 웹 모니터 사이트

**https://jaejae06.github.io/smart-bus-stop/**

설치 없이 **Chrome / Edge**에서 바로 쓰는 PC 프로그램입니다 (Web Serial API).

1. 아두이노에 본 프로그램(`env:main`)을 업로드하고 VS Code 시리얼 모니터를 닫습니다.
2. 사이트에서 **보드 연결**을 누르고 Arduino의 COM 포트를 고릅니다.
3. 현재 상태(색상), 버스 거리, 모터 PWM, 온습도, 조도, 정차 시간, 예상 도착 시간이 실시간으로 표시됩니다.
4. 버튼으로 승차 요청, 승차 완료, 비상정지, 상태 조회, 정차 시간 설정을 할 수 있습니다.

`docs/index.html` 파일을 Chrome으로 직접 열어도 똑같이 동작합니다.

## UART 명령 (9600 8N1)

| 명령 | 동작 |
|---|---|
| `g` | 승차 요청 |
| `d` | 승차 완료 |
| `e` | 비상정지 / 해제 |
| `?` | 상태 조회 |
| `tNN` | 정차 시간 NN초 (3~60), 예: `t15` |

보드는 상태가 바뀔 때 `[STATE] A -> B`, 안내는 `[INFO] …`, 1초마다 `state=… dist=…cm pwm=…/… temp=…C hum=…% light=…(ON|OFF) board=…s eta=…s`를 보냅니다.

## 동작 순서 (상태 머신)

```
IDLE → (승차 요청) → MOVING → (15cm 이내) → APPROACH → (5cm 이내) → RAMP_DOWN
     → BOARDING → (승차 완료 / 시간 종료) → RAMP_UP → DEPARTING → IDLE
비상정지: 어느 상태에서든 EMERGENCY (릴레이로 모터 전원 차단), 다시 누르면 해제
30초 안에 버스 미감지: FAULT
```
