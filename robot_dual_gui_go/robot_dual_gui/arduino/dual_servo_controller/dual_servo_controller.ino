/*
  dual_servo_controller.ino
  Control two 6-axis robots + two grippers with one Arduino + one PCA9685 (MG996R x12 + SG90 x2)

  Required library: "Adafruit PWM Servo Driver Library" (install from the Library Manager)

  Channel assignment (printed board numbers 1~16 = CH0~CH15)
    Claude (ASM_RobotArm6)      : J1,J2,J3,J4,J5,J6 = CH0,CH1,CH2,CH7,CH4,CH8 (pins 1,2,3,8,5,9),  gripper SG90 = CH6 (pin 7)
    GPT (R6_MarkedGussets)      : J1~J6 = CH10~CH15 (pins 11~16), gripper SG90 = CH9 (pin 10)
    CH3, CH5 are not used

  Calibration: take the file exported with "Export calib.h" from servo_calib_gui.py in servo_calibration_dual,
               overwrite calib.h in this folder with it and upload again. (full CH0~CH15 table)
               The grippers (CH6, CH9) use GRIP_MIN_US / GRIP_MAX_US below, not calib.h.

  Wiring
    Arduino 5V  -> PCA9685 VCC,   GND -> GND,   A4(SDA) -> SDA,   A5(SCL) -> SCL  (Uno/Nano)
    Servo power: external 5~6 V high-current supply -> PCA9685 V+ (GND shared with the Arduino)
               12 x MG996R + 2 x SG90. Based on a 5 V 10 A supply; the GUI current limit is 9 A

  Serial protocol (115200 baud, lines end with '\n')
    C,j1,j2,j3,j4,j5,j6,g    Claude: 6 joints + gripper servo angles [deg]
    G,j1,j2,j3,j4,j5,j6,g    GPT: 6 joints + gripper servo angles [deg]
    H                        all 14 used channels to 90°
    O                        turn off PWM on all channels (release torque)
    P                        -> "PONG"
  On boot, the 14 used channels are put to 90° one after another every 0.6 s (about 8.4 s), then "READY" is sent.
  Current: based on a 5 V 10 A servo supply. The GUI limits speed so the estimated current stays below 9 A,
        and this firmware limits each channel to 300 °/s to suppress the inrush current of big jump commands.
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "calib.h"          // SERVO_P0/P90/P180[16], angleToTicks(ch, deg)

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const float SERVO_FREQ = 50.0;           // must match the calibration firmware
const uint8_t CLAUDE_CH[7] = { 0, 1, 2, 7, 4, 8, 6 };          // J1..J6, gripper (J4=CH7, J6=CH8)
const uint8_t GPT_CH[7]    = { 10, 11, 12, 13, 14, 15, 9 };    // J1..J6, gripper
const uint8_t GRIP_A = 6, GRIP_B = 9;

// Gripper SG90 (0° pulse, 180° pulse [us])
const uint16_t GRIP_MIN_US = 500;
const uint16_t GRIP_MAX_US = 2400;

// Speed limit for current protection (the GUI regulates speed by the current limit; this is the last safeguard)
//  - A channel moves in small steps every 20 ms so it never exceeds MAX_DPS degrees per second -> suppresses inrush current even for big jump commands
//  - At boot the current position is unknown, so channels are put to 90° one at a time every BOOT_GAP_MS (only 1~2 start at once)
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

void writeServo(uint8_t ch, float deg) {     // only changes the target (actual output happens in slewStep)
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  tgtDeg[ch] = deg;
  if (!chOn[ch]) {                            // channel that was off: position unknown, so output immediately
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
    if (boot) delay(BOOT_GAP_MS);         // boot: start one by one to avoid a current surge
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
  pwm.setOscillatorFrequency(27000000);  // must match the calibration firmware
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
      bufLen = 0;  // discard lines that are too long
    }
  }
}
