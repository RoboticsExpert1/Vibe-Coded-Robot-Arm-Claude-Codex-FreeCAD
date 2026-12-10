// 자동 생성: servo_calib_gui.py  (2026-12-02 12:28)
// 단위: PCA9685 tick (PWM 50Hz, oscillator 27MHz 설정 기준)
#pragma once
#include <Arduino.h>

// 클로드 J1,J2,J3,J4,J5,J6 = CH0,CH1,CH2,CH7,CH4,CH8 / 지피티 J1~J6 = CH10~15 / CH6·CH9 그리퍼는 펌웨어 GRIP_MIN/MAX_US 사용
// (2026-12-03 채널 변경: 클로드 J4 CH3->CH7, J6 CH5->CH8. 서보는 그대로 옮겨 꽂으므로 측정값도 CH3->CH7, CH5->CH8 로 복사.
//  CH3, CH5 칸은 이제 쓰지 않음)
const uint8_t  SERVO_COUNT = 16;   // 인덱스 = PCA9685 채널
const char*    SERVO_NAME[SERVO_COUNT] = { "J1", "J2", "J3", "-(old J4)", "J5", "-(old J6)", "C-GRIP", "J4", "J6", "G-GRIP", "G-J1", "G-J2", "G-J3", "G-J4", "G-J5", "G-J6" };
const uint16_t SERVO_P0[SERVO_COUNT]   = { 105, 104, 112, 82, 112, 113, 102, 82, 113, 102, 104, 108, 115, 105, 110, 109 };
const uint16_t SERVO_P90[SERVO_COUNT]  = { 301, 286, 294, 276, 294, 293, 307, 276, 293, 307, 296, 297, 308, 297, 301, 283 };
const uint16_t SERVO_P180[SERVO_COUNT] = { 491, 480, 495, 460, 492, 490, 512, 460, 490, 512, 488, 490, 498, 492, 498, 483 };

// 0~90, 90~180 구간별 선형 보간 (P0 > P180 인 역방향 서보도 동작)
inline uint16_t angleToTicks(uint8_t i, float deg) {   // i = 채널 번호
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  float v;
  if (deg <= 90) v = SERVO_P0[i]  + ((float)SERVO_P90[i]  - SERVO_P0[i])  * deg / 90.0f;
  else           v = SERVO_P90[i] + ((float)SERVO_P180[i] - SERVO_P90[i]) * (deg - 90.0f) / 90.0f;
  return (uint16_t)(v + 0.5f);
}
