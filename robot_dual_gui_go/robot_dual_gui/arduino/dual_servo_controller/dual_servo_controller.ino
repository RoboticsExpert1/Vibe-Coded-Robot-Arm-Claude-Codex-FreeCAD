/*
  dual_servo_controller.ino
  Arduino + PCA9685 1장으로 6축 로봇 2대 + 그리퍼 2개 제어 (MG996R x12 + SG90 x2)

  필요 라이브러리: "Adafruit PWM Servo Driver Library" (라이브러리 매니저에서 설치)

  채널 배정 (보드 인쇄 번호 1~16 = CH0~CH15)
    클로드 (ASM_RobotArm6)      : J1,J2,J3,J4,J5,J6 = CH0,CH1,CH2,CH7,CH4,CH8 (1,2,3,8,5,9번),  그리퍼 SG90 = CH6 (7번)
    지피티 (R6_MarkedGussets)   : J1~J6 = CH10~CH15 (11~16번), 그리퍼 SG90 = CH9 (10번)
    CH3, CH5 는 사용하지 않음

  캘리브레이션: servo_calibration_dual 의 servo_calib_gui.py 에서 "calib.h 내보내기" 한 파일을
               이 폴더의 calib.h 에 덮어쓰고 다시 업로드하세요. (CH0~CH15 전체 표)
               그리퍼(CH6, CH9)는 calib.h 가 아니라 아래 GRIP_MIN_US / GRIP_MAX_US 를 사용합니다.

  배선
    Arduino 5V  -> PCA9685 VCC,   GND -> GND,   A4(SDA) -> SDA,   A5(SCL) -> SCL  (Uno/Nano)
    서보 전원: 외부 5~6V 대전류 전원 -> PCA9685 V+ (GND 는 Arduino 와 공통)
               MG996R 12개 + SG90 2개. 5V 10A 전원 기준으로 GUI 전류 제한 9A 사용

  시리얼 프로토콜 (115200 baud, 줄 끝 '\n')
    C,j1,j2,j3,j4,j5,j6,g    클로드 관절 6개 + 그리퍼 서보각[deg]
    G,j1,j2,j3,j4,j5,j6,g    지피티 관절 6개 + 그리퍼 서보각[deg]
    H                        사용하는 14채널 모두 90°
    O                        모든 채널 PWM 끄기 (토크 해제)
    P                        -> "PONG"
  부팅 시 사용하는 14채널을 0.6초 간격으로 차례로 90° 로 두고 (약 8.4 s) "READY" 를 보냅니다.
  전류: 서보 전원 5 V 10 A 기준. GUI 가 추정 전류 9 A 이하가 되게 속도를 조절하고,
        이 펌웨어는 채널당 300 °/s 속도 제한으로 큰 점프 명령의 돌입 전류를 막습니다.
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "calib.h"          // SERVO_P0/P90/P180[16], angleToTicks(ch, deg)

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const float SERVO_FREQ = 50.0;           // 캘리브레이션과 같아야 함
const uint8_t CLAUDE_CH[7] = { 0, 1, 2, 7, 4, 8, 6 };          // J1..J6, 그리퍼 (J4=CH7, J6=CH8)
const uint8_t GPT_CH[7]    = { 10, 11, 12, 13, 14, 15, 9 };    // J1..J6, 그리퍼
const uint8_t GRIP_A = 6, GRIP_B = 9;

// 그리퍼 SG90 (0° 펄스, 180° 펄스 [us])
const uint16_t GRIP_MIN_US = 500;
const uint16_t GRIP_MAX_US = 2400;

// 전류 보호용 속도 제한 (GUI 가 전류 한도로 속도를 조절하고, 이건 마지막 안전장치)
//  - 한 채널이 1초에 MAX_DPS 도 이상 움직이지 않게 20 ms 마다 조금씩 이동 -> 큰 점프 명령에도 돌입 전류 억제
//  - 부팅 시에는 현재 위치를 모르므로 채널을 BOOT_GAP_MS 간격으로 하나씩 90° 로 둠 (동시에 1~2개만 기동)
const float MAX_DPS = 300.0;
const uint16_t BOOT_GAP_MS = 600;
float curDeg[16], tgtDeg[16];
bool chOn[16];
unsigned long lastSlew = 0;

char buf[160];
uint8_t bufLen = 0;

void writeServoRaw(uint8_t ch, float deg) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  uint16_t ticks;
  if (ch == GRIP_A || ch == GRIP_B) {
    float us = GRIP_MIN_US + (GRIP_MAX_US - GRIP_MIN_US) * (deg / 180.0);
    ticks = (uint16_t)(us * SERVO_FREQ * 4096.0 / 1000000.0 + 0.5);
  } else {
    ticks = angleToTicks(ch, deg);
  }
  pwm.setPWM(ch, 0, ticks);
}

void writeServo(uint8_t ch, float deg) {     // 목표만 바꿈 (실제 출력은 slewStep 에서)
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  tgtDeg[ch] = deg;
  if (!chOn[ch]) {                            // 꺼져 있던 채널: 위치를 모르므로 바로 출력
    curDeg[ch] = deg;
    chOn[ch] = true;
    writeServoRaw(ch, deg);
  }
}

void slewStep() {
  unsigned long now = millis();
  if (now - lastSlew < 20) return;
  float dt = (now - lastSlew) / 1000.0;
  lastSlew = now;
  if (dt > 0.1) dt = 0.1;
  float maxStep = MAX_DPS * dt;
  for (uint8_t ch = 0; ch < 16; ch++) {
    if (!chOn[ch] || curDeg[ch] == tgtDeg[ch]) continue;
    float d = tgtDeg[ch] - curDeg[ch];
    if (d > maxStep) d = maxStep;
    if (d < -maxStep) d = -maxStep;
    curDeg[ch] += d;
    writeServoRaw(ch, curDeg[ch]);
  }
}

void writeRobot(const uint8_t *chs, char *rest) {
  char *tok = strtok(rest, ",");
  for (uint8_t i = 0; i < 7 && tok != NULL; i++) {
    writeServo(chs[i], atof(tok));
    tok = strtok(NULL, ",");
  }
}

void homeAll(bool boot) {
  for (uint8_t i = 0; i < 7; i++) {
    writeServo(CLAUDE_CH[i], 90.0);
    if (boot) delay(BOOT_GAP_MS);         // 부팅: 하나씩 기동해 전류 급증 방지
    writeServo(GPT_CH[i], 90.0);
    if (boot) delay(BOOT_GAP_MS);
  }
}

void handleLine(char *line) {
  if ((line[0] == 'C' || line[0] == 'G') && line[1] == ',') {
    writeRobot(line[0] == 'C' ? CLAUDE_CH : GPT_CH, line + 2);
  } else if (line[0] == 'H') {
    homeAll(false);
    Serial.println("HOME");
  } else if (line[0] == 'O') {
    for (uint8_t i = 0; i < 16; i++) { pwm.setPWM(i, 0, 4096); chOn[i] = false; }   // full off
    Serial.println("OFF");
  } else if (line[0] == 'P') {
    Serial.println("PONG");
  }
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);  // 캘리브레이션 펌웨어와 같아야 함
  pwm.setPWMFreq(SERVO_FREQ);
  delay(10);
  for (uint8_t i = 0; i < 16; i++) { chOn[i] = false; curDeg[i] = tgtDeg[i] = 90.0; }
  homeAll(true);
  lastSlew = millis();
  Serial.println("READY");
}

void loop() {
  slewStep();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[bufLen] = '\0';
      if (bufLen > 0) handleLine(buf);
      bufLen = 0;
    } else if (bufLen < sizeof(buf) - 1) {
      buf[bufLen++] = c;
    } else {
      bufLen = 0;  // 너무 긴 줄은 버림
    }
  }
}
