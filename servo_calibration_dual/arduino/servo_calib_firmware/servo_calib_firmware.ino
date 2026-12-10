/*
 * MG996R x12 (로봇 2대) 캘리브레이션 펌웨어 (PCA9685 + Arduino)
 * 필요 라이브러리: "Adafruit PWM Servo Driver Library" (라이브러리 매니저에서 설치)
 *
 * 배선: PCA9685 SDA/SCL -> 아두이노 SDA/SCL (UNO: A4/A5), VCC -> 5V, GND -> GND
 *       서보 전원은 PCA9685 V+ 단자에 별도 5~6V 전원(권장 10A 이상), GND 공통
 *       클로드 J1~J6 = CH0,CH1,CH2,CH7,CH4,CH8 (1,2,3,8,5,9번),  지피티 J1~J6 = CH10~CH15 (11~16번)
 *
 * 시리얼 115200bps, 명령은 줄바꿈(\n)으로 끝남
 *   P <ch> <ticks>  : 채널 펄스 설정 (ticks = 0~4095 중 TICK_MIN~TICK_MAX 만 허용)
 *   F <ch>          : 해당 채널 출력 끔 (토크 해제)
 *   X               : 전체 출력 끔
 *   ?               : 상태 확인 -> "READY ..." 응답
 */
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const uint8_t  PCA_ADDR   = 0x40;
const uint8_t  NUM_SERVOS = 16;       // 채널 번호 0~15 허용 (GUI 는 CH0,1,2,7,4,8 / CH10~15 사용)
const int      TICK_MIN   = 80;        // 약 390us  (안전 하한)
const int      TICK_MAX   = 620;       // 약 3030us (안전 상한)
const uint32_t OSC_FREQ   = 27000000;  // PCA9685 내부 발진기 보정값 (보드마다 23~27MHz 편차)
const float    PWM_FREQ   = 50.0;      // 서보 표준 50Hz (20ms 주기)

Adafruit_PWMServoDriver pwm(PCA_ADDR);

char    lineBuf[32];
uint8_t lineLen = 0;

void allOff() {
  for (uint8_t i = 0; i < 16; i++) pwm.setPWM(i, 0, 4096);  // 4096 = full OFF
}

void printReady() {
  Serial.print(F("READY PCA9685 "));
  Serial.print(NUM_SERVOS);
  Serial.print(F("ch "));
  Serial.print(TICK_MIN);
  Serial.print('-');
  Serial.println(TICK_MAX);
}

void handleLine(char *s) {
  while (*s == ' ') s++;
  if (!*s) return;

  char cmd = toupper(*s);
  int ch = -1, val = -1;

  switch (cmd) {
    case 'P':
      if (sscanf(s + 1, "%d %d", &ch, &val) != 2) { Serial.println(F("ERR format: P <ch> <ticks>")); return; }
      if (ch < 0 || ch >= NUM_SERVOS)              { Serial.println(F("ERR channel"));               return; }
      if (val < TICK_MIN || val > TICK_MAX)        { Serial.println(F("ERR range"));                 return; }
      pwm.setPWM(ch, 0, val);
      Serial.print(F("OK P ")); Serial.print(ch); Serial.print(' '); Serial.println(val);
      break;

    case 'F':
      if (sscanf(s + 1, "%d", &ch) != 1 || ch < 0 || ch >= NUM_SERVOS) { Serial.println(F("ERR format: F <ch>")); return; }
      pwm.setPWM(ch, 0, 4096);
      Serial.print(F("OK F ")); Serial.println(ch);
      break;

    case 'X':
      allOff();
      Serial.println(F("OK X"));
      break;

    case '?':
      printReady();
      break;

    default:
      Serial.println(F("ERR unknown"));
  }
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setOscillatorFrequency(OSC_FREQ);
  pwm.setPWMFreq(PWM_FREQ);
  delay(10);
  allOff();          // 전원 인가 시 서보가 튀지 않도록 출력 끔 상태로 시작
  printReady();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
        lineLen = 0;
      }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;
      Serial.println(F("ERR overflow"));
    }
  }
}
