/*
 * Accessible Smart Bus Stop v2 (배리어프리 스마트 정류장)
 * 보드: Arduino UNO R3  /  지급 키트 부품만 사용
 *
 * 필요 라이브러리 (라이브러리 매니저)
 *  - Adafruit NeoPixel
 *  - DHT sensor library (Adafruit) + Adafruit Unified Sensor
 *  - Servo (기본 내장)
 *
 * v1에서 바뀐 점
 *  - DC 모터: 릴레이 ON/OFF → TB6612FNG + PWM 속도 제어 (가변저항 = 버스 속도)
 *    정류장 접근 시 감속, 정차는 PWM 0 → TB6612 쇼트 브레이크로 정확히 멈춤
 *  - 릴레이: 모터 전원(VM) 안전 차단기. 평소 ON, 비상정지·오류·리셋 시 OFF
 *  - DHT11 → DHT22, 정차 시간은 UART 명령으로 설정
 *
 * 동작 흐름
 *  대기 → [승차 요청] → 버스 이동(LED 카운트다운) → 접근 감지(감속, 노랑+부저)
 *  → 정차(브레이크) → 발판 전개 → 승차 대기 → [승차 완료 or 시간 종료]
 *  → 발판 복귀 → 출발 → 정류장 지나 정지 → 대기
 *  [비상정지] 언제든 릴레이로 모터 전원 차단, 다시 누르면 해제
 *
 * 시리얼(9600bps) 명령: g=승차요청  d=승차완료  e=비상정지/해제  ?=상태  t숫자=정차시간(초) 예: t15
 */

#include <Arduino.h>
#include <Servo.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>

// ===================== 핀 배치 =====================
const uint8_t PIN_BTN_EMERGENCY = 2;   // 인터럽트 0
const uint8_t PIN_BTN_REQUEST   = 3;   // 인터럽트 1
const uint8_t PIN_BTN_DONE      = 4;
const uint8_t PIN_MOTOR_PWM     = 5;   // TB6612 PWMA (Timer0 PWM)
const uint8_t PIN_LIGHT_LED     = 6;   // 정류장 조명 (Timer0 PWM)
const uint8_t PIN_RELAY         = 7;   // 릴레이 IN → 모터 전원(VM) 차단
const uint8_t PIN_SERVO         = 8;   // Servo 라이브러리 → Timer1
const uint8_t PIN_BUZZER        = 9;   // 수동 부저, tone() → Timer2
const uint8_t PIN_TRIG          = 10;
const uint8_t PIN_ECHO          = 11;
const uint8_t PIN_DHT           = 12;
const uint8_t PIN_NEOPIXEL      = 13;
const uint8_t PIN_POT           = A0;  // 버스 속도
const uint8_t PIN_CDS           = A1;
const uint8_t PIN_COUNT_LED[4]  = {A2, A3, A4, A5};
// TB6612: AIN1=5V, AIN2=GND, STBY=5V 고정 연결 (한 방향 회전)

// ===================== 설정값 (테스트하며 조정) =====================
#define DHT_TYPE DHT22
#define CDS_USE_PULLUP 0    // 10kΩ 저항이 없으면 1: CDS를 A1-GND에만 연결 (내부 풀업 사용)

const uint8_t  NEO_COUNT        = 16;   // 키트 NeoPixel Ring 16구
const uint8_t  NEO_BRIGHTNESS   = 60;

const uint8_t  PWM_MIN          = 80;    // 가변저항 최소일 때 (이보다 낮으면 모터가 안 돎)
const uint8_t  PWM_MAX          = 255;
const uint8_t  APPROACH_PERCENT = 55;    // 접근 중 감속 비율(%)
const uint8_t  PWM_APPROACH_MIN = 70;

const float    APPROACH_CM      = 15.0;
const float    STOP_CM          = 5.0;

const int      RAMP_UP_DEG      = 0;
const int      RAMP_DOWN_DEG    = 30;   // 펼침 각도 (0° → 30° 올라가서 승차 끝날 때까지 유지)
const uint8_t  SERVO_STEP_MS    = 15;

const unsigned long MAX_TRAVEL_MS  = 30000;
const unsigned long PARK_DELAY_MS  = 3000;
unsigned long boardingMs           = 10000;   // 정차 시간 (UART t명령으로 변경)

// 부저: 수동 부저는 2~4kHz에서 가장 크게 울림. hw_test 9번으로 가장 큰 주파수를 찾아 넣기
const unsigned int BUZZ_HZ      = 2700;

const int      DARK_ON          = 400;
const int      DARK_OFF         = 450;

// ===================== 상태 =====================
enum State { ST_IDLE, ST_MOVING, ST_APPROACH, ST_RAMP_DOWN, ST_BOARDING,
             ST_RAMP_UP, ST_DEPARTING, ST_EMERGENCY, ST_FAULT };
const char* STATE_NAME[] = { "IDLE", "MOVING", "APPROACH", "RAMP_DOWN", "BOARDING",
                             "RAMP_UP", "DEPARTING", "EMERGENCY", "FAULT" };

Servo ramp;
Adafruit_NeoPixel strip(NEO_COUNT, PIN_NEOPIXEL, NEO_GRBW + NEO_KHZ800);
DHT dht(PIN_DHT, DHT_TYPE);

State state = ST_IDLE;
unsigned long stateStart = 0;
volatile bool reqFlag = false, emgFlag = false;

float distanceCm = 999;  uint8_t closeCount = 0;
float temperature = 20.0, humidity = 50.0;
int   lightLevel = 1023; bool lightsOn = false;
uint8_t setPwm = 150, curPwm = 0;

unsigned long travelStart = 0, etaMs = 10000, leftTime = 0;
bool leftStop = false;
int currentAngle = RAMP_UP_DEG, targetAngle = RAMP_UP_DEG;
bool doneBtnPrev = HIGH; unsigned long doneBtnTime = 0; bool doneRequested = false;
unsigned long tSonar = 0, tDht = 0, tServo = 0, tNeo = 0, tLight = 0, tSerial = 0, tBeep = 0;

// ===================== 인터럽트 =====================
void isrRequest() {
  static unsigned long last = 0; unsigned long now = millis();
  if (now - last > 200) { reqFlag = true; last = now; }
}
void isrEmergency() {
  static unsigned long last = 0; unsigned long now = millis();
  if (now - last > 200) {
    emgFlag = true; last = now;
    digitalWrite(PIN_MOTOR_PWM, LOW);   // PWM 즉시 0
    digitalWrite(PIN_RELAY, LOW);       // 모터 전원 차단
  }
}

// ===================== 유틸 =====================
void motorSpeed(uint8_t pwm) { curPwm = pwm; analogWrite(PIN_MOTOR_PWM, pwm); }  // 0 = 브레이크
void motorPower(bool on)     { digitalWrite(PIN_RELAY, on ? HIGH : LOW); }

void setCountLeds(uint8_t n) {
  for (uint8_t i = 0; i < 4; i++) digitalWrite(PIN_COUNT_LED[i], i < n ? HIGH : LOW);
}
uint8_t readSetPwm() { return map(analogRead(PIN_POT), 0, 1023, PWM_MIN, PWM_MAX); }

float soundCmPerUs() {   // 온도·습도 보정 음속
  return (331.4 + 0.606 * temperature + 0.0124 * humidity) / 10000.0;
}
float measureDistance() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long dur = pulseIn(PIN_ECHO, HIGH, 25000UL);
  if (dur == 0) return 999;
  return dur * soundCmPerUs() / 2.0;
}

void printStatus();

void enterState(State s) {
  State prev = state; state = s; stateStart = millis();
  switch (s) {
    case ST_IDLE:      motorSpeed(0); setCountLeds(0); break;
    case ST_MOVING:    motorPower(true); travelStart = millis(); setCountLeds(4);
                       motorSpeed(setPwm); tone(PIN_BUZZER, BUZZ_HZ, 250); break;
    case ST_APPROACH:  break;
    case ST_RAMP_DOWN: motorSpeed(0);
                       if (prev == ST_MOVING || prev == ST_APPROACH) etaMs = (etaMs + (millis() - travelStart)) / 2;
                       targetAngle = RAMP_DOWN_DEG; setCountLeds(0); tone(PIN_BUZZER, BUZZ_HZ + 300, 500); break;
    case ST_BOARDING:  doneRequested = false; break;
    case ST_RAMP_UP:   targetAngle = RAMP_UP_DEG; setCountLeds(0); break;
    case ST_DEPARTING: leftStop = false; motorPower(true); motorSpeed(setPwm); tone(PIN_BUZZER, BUZZ_HZ - 300, 700); break;
    case ST_EMERGENCY: motorSpeed(0); motorPower(false); setCountLeds(0); tone(PIN_BUZZER, BUZZ_HZ + 500, 1200); break;
    case ST_FAULT:     motorSpeed(0); motorPower(false); setCountLeds(0); break;
  }
  Serial.print(F("[STATE] ")); Serial.print(STATE_NAME[prev]);
  Serial.print(F(" -> "));     Serial.println(STATE_NAME[s]);
}

// ===================== 입력 =====================
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'g') reqFlag = true;
    else if (c == 'd') doneRequested = true;
    else if (c == 'e') { digitalWrite(PIN_MOTOR_PWM, LOW); motorPower(false); emgFlag = true; }
    else if (c == '?') printStatus();
    else if (c == 't') {
      long sec = Serial.parseInt();
      if (sec >= 3 && sec <= 60) {
        boardingMs = sec * 1000UL;
        Serial.print(F("[INFO] 정차 시간 = ")); Serial.print(sec); Serial.println(F("초"));
      } else Serial.println(F("[INFO] 정차 시간은 3~60초 (예: t15)"));
    }
  }
}

void handleDoneButton() {
  bool now = digitalRead(PIN_BTN_DONE);
  if (doneBtnPrev == HIGH && now == LOW && millis() - doneBtnTime > 200) { doneRequested = true; doneBtnTime = millis(); }
  doneBtnPrev = now;
}

// ===================== 상태 머신 =====================
void updateStateMachine() {
  unsigned long now = millis(), elapsed = now - stateStart;
  noInterrupts(); bool emg = emgFlag; emgFlag = false; bool req = reqFlag; reqFlag = false; interrupts();

  if (emg) {
    if (state != ST_EMERGENCY) enterState(ST_EMERGENCY);
    else {
      Serial.println(F("[INFO] 비상정지 해제"));
      motorPower(true);
      enterState(currentAngle != RAMP_UP_DEG ? ST_BOARDING : ST_IDLE);
    }
    return;
  }
  if (req && state != ST_IDLE && state != ST_FAULT && state != ST_EMERGENCY)
    Serial.println(F("[INFO] 이미 처리 중인 요청이 있음"));

  switch (state) {
    case ST_IDLE:
      if (req) enterState(closeCount >= 2 ? ST_RAMP_DOWN : ST_MOVING);
      break;

    case ST_MOVING: {
      int remain = 4 - (int)((now - travelStart) * 4 / etaMs);
      setCountLeds(constrain(remain, 1, 4));
      if (curPwm != setPwm) motorSpeed(setPwm);              // 가변저항 실시간 반영
      if (distanceCm <= APPROACH_CM) enterState(ST_APPROACH);
      else if (elapsed > MAX_TRAVEL_MS) enterState(ST_FAULT);
      break;
    }

    case ST_APPROACH: {
      uint8_t slow = max((int)PWM_APPROACH_MIN, (int)setPwm * APPROACH_PERCENT / 100);
      if (curPwm != slow) motorSpeed(slow);                   // 감속 접근
      if (now - tBeep > 400) { tone(PIN_BUZZER, BUZZ_HZ, 150); tBeep = now; }
      setCountLeds((now / 250) % 2);
      if (closeCount >= 2) enterState(ST_RAMP_DOWN);
      else if (now - travelStart > MAX_TRAVEL_MS) enterState(ST_FAULT);
      break;
    }

    case ST_RAMP_DOWN:
      if (currentAngle == targetAngle) enterState(ST_BOARDING);
      break;

    case ST_BOARDING: {
      unsigned long remainMs = (elapsed < boardingMs) ? boardingMs - elapsed : 0;
      setCountLeds((remainMs * 4 + boardingMs - 1) / boardingMs);
      if (doneRequested)            { Serial.println(F("[INFO] 승차 완료 버튼")); enterState(ST_RAMP_UP); }
      else if (elapsed >= boardingMs) { Serial.println(F("[INFO] 승차 시간 종료")); enterState(ST_RAMP_UP); }
      break;
    }

    case ST_RAMP_UP:
      if (currentAngle == targetAngle) enterState(ST_DEPARTING);
      break;

    case ST_DEPARTING:
      if (curPwm != setPwm) motorSpeed(setPwm);
      if (!leftStop && distanceCm > APPROACH_CM + 5) { leftStop = true; leftTime = now; }
      if ((leftStop && now - leftTime > PARK_DELAY_MS) || elapsed > MAX_TRAVEL_MS) enterState(ST_IDLE);
      break;

    case ST_EMERGENCY: break;
    case ST_FAULT:
      if (req) enterState(ST_MOVING);
      break;
  }
  doneRequested = false;
}

// ===================== 출력 =====================
void updateServo() {
  if (millis() - tServo < SERVO_STEP_MS) return;
  tServo = millis();
  if (currentAngle < targetAngle) currentAngle++;
  else if (currentAngle > targetAngle) currentAngle--;
  ramp.write(currentAngle);
}

void updateNeoPixel() {
  if (millis() - tNeo < 50) return;
  tNeo = millis();
  bool blink = (millis() / 300) % 2;
  uint32_t c;
  switch (state) {
    case ST_IDLE:      c = strip.Color(0, 0, 40); break;
    case ST_MOVING: {
      strip.clear();
      uint8_t pos = (millis() / 80) % NEO_COUNT;
      strip.setPixelColor(pos, strip.Color(0, 0, 255));
      strip.setPixelColor((pos + NEO_COUNT - 1) % NEO_COUNT, strip.Color(0, 0, 60));
      strip.show(); return;
    }
    case ST_APPROACH:  c = blink ? strip.Color(255, 180, 0) : 0; break;
    case ST_RAMP_DOWN: case ST_BOARDING: case ST_RAMP_UP: c = strip.Color(0, 255, 0); break;
    case ST_DEPARTING: c = strip.Color(0, 200, 200); break;
    default:           c = blink ? strip.Color(255, 0, 0) : 0; break;
  }
  strip.fill(c); strip.show();
}

void updateLighting() {
  if (millis() - tLight < 200) return;
  tLight = millis();
  int raw = analogRead(PIN_CDS);
  lightLevel = CDS_USE_PULLUP ? 1023 - raw : raw;     // 값이 클수록 밝음
  if (!lightsOn && lightLevel < DARK_ON) lightsOn = true;
  else if (lightsOn && lightLevel > DARK_OFF) lightsOn = false;
  int pwm = lightsOn ? map(constrain(lightLevel, 0, DARK_OFF), 0, DARK_OFF, 255, 60) : 0;
  analogWrite(PIN_LIGHT_LED, pwm);
}

void printStatus() {
  Serial.print(F("state="));   Serial.print(STATE_NAME[state]);
  Serial.print(F(" dist="));   Serial.print(distanceCm, 1);
  Serial.print(F("cm pwm="));  Serial.print(curPwm); Serial.print('/'); Serial.print(setPwm);
  Serial.print(F(" temp="));   Serial.print(temperature, 1);
  Serial.print(F("C hum="));   Serial.print(humidity, 0);
  Serial.print(F("% light=")); Serial.print(lightLevel);
  Serial.print(lightsOn ? F("(ON)") : F("(OFF)"));
  Serial.print(F(" board="));  Serial.print(boardingMs / 1000);
  Serial.print(F("s eta="));   Serial.print(etaMs / 1000.0, 1);
  Serial.println(F("s"));
}

// ===================== setup / loop =====================
void setup() {
  pinMode(PIN_MOTOR_PWM, OUTPUT); digitalWrite(PIN_MOTOR_PWM, LOW);   // 시작 시 모터 정지
  pinMode(PIN_RELAY, OUTPUT);     digitalWrite(PIN_RELAY, LOW);
  Serial.begin(9600);
  Serial.setTimeout(50);

  pinMode(PIN_BTN_EMERGENCY, INPUT_PULLUP);
  pinMode(PIN_BTN_REQUEST,   INPUT_PULLUP);
  pinMode(PIN_BTN_DONE,      INPUT_PULLUP);
  pinMode(PIN_LIGHT_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_CDS, CDS_USE_PULLUP ? INPUT_PULLUP : INPUT);
  for (uint8_t i = 0; i < 4; i++) pinMode(PIN_COUNT_LED[i], OUTPUT);
  setCountLeds(0);

  ramp.attach(PIN_SERVO); ramp.write(RAMP_UP_DEG);
  strip.begin(); strip.setBrightness(NEO_BRIGHTNESS); strip.show();
  dht.begin();

  attachInterrupt(digitalPinToInterrupt(PIN_BTN_REQUEST),   isrRequest,   FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_BTN_EMERGENCY), isrEmergency, FALLING);

  motorPower(true);   // 초기화가 끝난 뒤에만 모터 전원 연결
  Serial.println(F("=== Accessible Smart Bus Stop v2 ==="));
  Serial.println(F("명령: g=승차요청 d=승차완료 e=비상정지/해제 ?=상태 t15=정차시간15초"));
  stateStart = millis();
}

void loop() {
  unsigned long now = millis();

  if (now - tSonar >= 60) {
    tSonar = now;
    distanceCm = measureDistance();
    closeCount = (distanceCm <= STOP_CM) ? min(closeCount + 1, 10) : 0;
  }
  if (now - tDht >= 2000) {
    tDht = now;
    float t = dht.readTemperature(), h = dht.readHumidity();
    if (!isnan(t)) temperature = t;
    if (!isnan(h)) humidity = h;
  }
  setPwm = readSetPwm();

  handleSerial();
  handleDoneButton();
  updateStateMachine();
  updateServo();
  updateNeoPixel();
  updateLighting();

  if (now - tSerial >= 1000) { tSerial = now; printStatus(); }
}
