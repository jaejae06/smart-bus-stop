/*
 * Smart Bus Stop - 부품별 동작 테스트 (v2 배선 그대로)
 * 시리얼 모니터 9600bps, "줄 끝: 없음" 또는 "새 줄"
 *
 *  1 = LED 5개 차례로 켜기 (A2~A5, D6)
 *  2 = 부저 도-레-미
 *  3 = NeoPixel 16개 빨강→초록→파랑→끄기
 *  4 = 서보 0° → 30° (2초 유지) → 0°
 *  s = 서보 각도 직접 입력 (0~180, x로 끝)
 *  5 = 모터: 릴레이 ON → 천천히 가속 → 정지(브레이크) → 릴레이 OFF
 *  6 = 릴레이만 3초 켰다 끄기 (딸깍 소리)
 *  7 = 센서 값 10번 출력 (초음파 거리, 온습도, 조도, 가변저항)
 *  8 = 버튼 테스트 10초 (누르면 이름 출력)
 *  n = NeoPixel 진단 (LED를 1번부터 하나씩 켜며 번호 출력 → 끊기는 위치 확인)
 *  b = 버튼 3개 상태 실시간 확인 (눌림 / -)
 *  0 = 가변저항 실시간 확인 (다른 번호를 누르면 그 테스트로 바로 넘어감)
 *  9 = 부저 주파수 찾기 (1000~5000Hz, 가장 크게 들린 숫자를 메인 코드 BUZZ_HZ에)
 */
#include <Arduino.h>
#include <Servo.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>

const uint8_t BTN_EMG = 2, BTN_REQ = 3, BTN_DONE = 4;
const uint8_t MOTOR_PWM = 5, LIGHT_LED = 6, RELAY = 7, SERVO_PIN = 8, BUZZER = 9;
const uint8_t TRIG = 10, ECHO = 11, DHT_PIN = 12, NEO_PIN = 13;
const uint8_t POT = A0, CDS = A1;
const uint8_t LEDS[5] = {A2, A3, A4, A5, LIGHT_LED};
const uint8_t NEO_COUNT = 16;
const unsigned int BUZZ_HZ = 2700;

Servo servo;
Adafruit_NeoPixel strip(NEO_COUNT, NEO_PIN, NEO_GRBW + NEO_KHZ800);
DHT dht(DHT_PIN, DHT22);

void menu() {
  Serial.println(F("\n1 LED  2 부저  3 NeoPixel  4 서보  5 모터  6 릴레이  7 센서  8 버튼  9 부저주파수  0 가변저항  b 버튼상태  n 네오픽셀진단  s 서보각도"));
}

void setup() {
  pinMode(MOTOR_PWM, OUTPUT); digitalWrite(MOTOR_PWM, LOW);
  pinMode(RELAY, OUTPUT);     digitalWrite(RELAY, LOW);
  Serial.begin(9600);
  for (uint8_t i = 0; i < 5; i++) pinMode(LEDS[i], OUTPUT);
  pinMode(BTN_EMG, INPUT_PULLUP); pinMode(BTN_REQ, INPUT_PULLUP); pinMode(BTN_DONE, INPUT_PULLUP);
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  servo.attach(SERVO_PIN); servo.write(0);
  strip.begin(); strip.setBrightness(40); strip.show();
  dht.begin();
  Serial.println(F("=== Smart Bus Stop 부품 테스트 ==="));
  menu();
}

void testLeds() {
  const char* names[5] = {"A2", "A3", "A4", "A5", "D6 조명"};
  for (uint8_t i = 0; i < 5; i++) {
    Serial.print(F("LED ")); Serial.println(names[i]);
    digitalWrite(LEDS[i], HIGH); delay(500); digitalWrite(LEDS[i], LOW);
  }
}

void testBuzzer() {
  tone(BUZZER, BUZZ_HZ - 300, 300); delay(350);
  tone(BUZZER, BUZZ_HZ, 300);       delay(350);
  tone(BUZZER, BUZZ_HZ + 300, 300); delay(350);
}

void testBuzzerSweep() {
  Serial.println(F("가장 크게 들리는 숫자를 기억하세요"));
  for (unsigned int f = 1000; f <= 5000; f += 250) {
    Serial.print(f); Serial.println(F(" Hz"));
    tone(BUZZER, f, 400); delay(600);
  }
}

void testNeo() {
  uint32_t cols[3] = {strip.Color(255, 0, 0), strip.Color(0, 255, 0), strip.Color(0, 0, 255)};
  for (uint8_t c = 0; c < 3; c++) {
    for (uint8_t i = 0; i < NEO_COUNT; i++) { strip.setPixelColor(i, cols[c]); strip.show(); delay(40); }
  }
  strip.clear(); strip.show();
}

void testServo() {
  Serial.println(F("서보 30°")); for (int a = 0; a <= 30; a++) { servo.write(a); delay(15); }
  delay(2000);
  Serial.println(F("서보 0°"));  for (int a = 30; a >= 0; a--) { servo.write(a); delay(15); }
}

void testMotor() {
  Serial.println(F("릴레이 ON, 가속"));
  digitalWrite(RELAY, HIGH); delay(200);
  for (int p = 0; p <= 255; p += 15) { analogWrite(MOTOR_PWM, p); Serial.print(F("PWM ")); Serial.println(p); delay(250); }
  analogWrite(MOTOR_PWM, 255); Serial.println(F("PWM 255 (최대) 3초 유지")); delay(3000);
  Serial.println(F("정지(브레이크)")); analogWrite(MOTOR_PWM, 0); delay(500);
  digitalWrite(RELAY, LOW); Serial.println(F("릴레이 OFF"));
}

void testRelay() {
  Serial.println(F("릴레이 ON (3초)")); digitalWrite(RELAY, HIGH);
  for (uint8_t i = 3; i > 0; i--) { Serial.print(F("  D7 = ")); Serial.print(digitalRead(RELAY) ? F("HIGH") : F("LOW")); Serial.print(F("  남은 시간 ")); Serial.println(i); delay(1000); }
  digitalWrite(RELAY, LOW); Serial.println(F("릴레이 OFF"));
}

float readDistance(float tempC) {
  digitalWrite(TRIG, LOW); delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10); digitalWrite(TRIG, LOW);
  unsigned long d = pulseIn(ECHO, HIGH, 25000UL);
  if (d == 0) return -1;
  return d * (331.4 + 0.606 * tempC) / 10000.0 / 2.0;
}

void testSensors() {
  for (uint8_t n = 0; n < 10; n++) {
    float t = dht.readTemperature(), h = dht.readHumidity();
    float tc = isnan(t) ? 20.0 : t;
    float dist = readDistance(tc);
    Serial.print(F("거리=")); if (dist < 0) Serial.print(F("측정 안 됨")); else { Serial.print(dist, 1); Serial.print(F("cm")); }
    Serial.print(F("  온도=")); if (isnan(t)) Serial.print(F("오류")); else Serial.print(t, 1);
    Serial.print(F("  습도=")); if (isnan(h)) Serial.print(F("오류")); else Serial.print(h, 0);
    Serial.print(F("  조도=")); Serial.print(analogRead(CDS));
    Serial.print(F("  가변저항=")); Serial.println(analogRead(POT));
    delay(2000);   // DHT22는 2초 간격
  }
}

void testButtons() {
  Serial.println(F("10초 동안 버튼을 눌러보세요"));
  unsigned long start = millis();
  bool p[3] = {HIGH, HIGH, HIGH};
  const uint8_t pins[3] = {BTN_EMG, BTN_REQ, BTN_DONE};
  const char* names[3] = {"비상정지 (D2)", "승차 요청 (D3)", "승차 완료 (D4)"};
  while (millis() - start < 10000) {
    for (uint8_t i = 0; i < 3; i++) {
      bool now = digitalRead(pins[i]);
      if (p[i] == HIGH && now == LOW) { Serial.println(names[i]); tone(BUZZER, BUZZ_HZ, 200); }
      p[i] = now;
    }
    delay(10);
  }
  Serial.println(F("버튼 테스트 끝"));
}

void testPot() {
  Serial.println(F("가변저항을 돌려보세요 (다른 번호를 입력하면 바로 그 테스트로 넘어감)"));
  delay(50);
  while (Serial.available()) Serial.read();          // '0' 뒤에 따라온 줄바꿈 제거
  while (true) {
    if (Serial.available()) {
      char k = Serial.peek();
      if (k == '\r' || k == '\n' || k == '0') { Serial.read(); continue; }   // 줄바꿈·0은 무시하고 계속
      break;                                          // 다른 키는 남겨 두고 loop()에서 실행
    }
    int raw = analogRead(POT);
    int pct = map(raw, 0, 1023, 0, 100);
    int pwm = map(raw, 0, 1023, 80, 255);          // 메인 코드의 버스 속도 값
    uint8_t n = (raw + 128) / 256;                  // LED 4개로 레벨 표시
    for (uint8_t i = 0; i < 4; i++) digitalWrite(LEDS[i], i < n ? HIGH : LOW);
    Serial.print(F("값=")); Serial.print(raw);
    Serial.print(F("  (")); Serial.print(pct); Serial.print(F("%)  버스속도 PWM="));
    Serial.print(pwm); Serial.print(F("  "));
    for (uint8_t i = 0; i < 20; i++) Serial.print(i < pct / 5 ? '#' : '.');
    Serial.println();
    delay(150);
  }
  for (uint8_t i = 0; i < 4; i++) digitalWrite(LEDS[i], LOW);
  Serial.println(F("가변저항 테스트 끝"));
}

void testButtonsLive() {
  Serial.println(F("버튼 상태 실시간 (다른 번호를 입력하면 넘어감)"));
  delay(50);
  while (Serial.available()) Serial.read();
  while (true) {
    if (Serial.available()) {
      char k = Serial.peek();
      if (k == '\r' || k == '\n' || k == 'b') { Serial.read(); continue; }
      break;
    }
    Serial.print(F("비상(D2): "));  Serial.print(digitalRead(BTN_EMG)  == LOW ? F("눌림") : F("-   "));
    Serial.print(F("   요청(D3): ")); Serial.print(digitalRead(BTN_REQ)  == LOW ? F("눌림") : F("-   "));
    Serial.print(F("   완료(D4): ")); Serial.println(digitalRead(BTN_DONE) == LOW ? F("눌림") : F("-"));
    delay(200);
  }
  Serial.println(F("버튼 상태 확인 끝"));
}

void testNeoDiag() {
  Serial.println(F("LED를 하나씩 켭니다. 화면 번호와 실제로 켜진 LED를 비교하세요"));
  for (uint8_t i = 0; i < NEO_COUNT; i++) {
    strip.clear();
    strip.setPixelColor(i, strip.Color(0, 0, 255));
    strip.show();
    Serial.print(F("LED ")); Serial.print(i + 1); Serial.print(F(" / ")); Serial.println(NEO_COUNT);
    delay(700);
  }
  Serial.println(F("16개 모두 약하게 흰색 5초 (전원 확인)"));
  for (uint8_t i = 0; i < NEO_COUNT; i++) strip.setPixelColor(i, strip.Color(60, 60, 60));
  strip.show(); delay(5000);
  strip.clear(); strip.show();
  Serial.println(F("NeoPixel 진단 끝"));
}

void testServoAngle() {
  Serial.println(F("서보 각도 맞추기: 0~180 숫자 입력 후 엔터 (x 입력하면 끝)"));
  int cur = servo.read();
  while (true) {
    if (!Serial.available()) continue;
    char k = Serial.peek();
    if (k == 'x' || k == 'X') { Serial.read(); break; }
    if (k < '0' || k > '9') { Serial.read(); continue; }
    int a = constrain((int)Serial.parseInt(), 0, 180);
    int step = (a > cur) ? 1 : -1;
    while (cur != a) { cur += step; servo.write(cur); delay(15); }
    Serial.print(F("서보 = ")); Serial.print(a); Serial.println(F("°"));
  }
  Serial.println(F("서보 각도 맞추기 끝"));
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case '1': testLeds(); break;
    case '2': testBuzzer(); break;
    case '3': testNeo(); break;
    case '4': testServo(); break;
    case '5': testMotor(); break;
    case '6': testRelay(); break;
    case '7': testSensors(); break;
    case '8': testButtons(); break;
    case '9': testBuzzerSweep(); break;
    case '0': testPot(); break;
    case 'b': testButtonsLive(); break;
    case 'n': testNeoDiag(); break;
    case 's': testServoAngle(); break;
    default: return;
  }
  menu();
}
