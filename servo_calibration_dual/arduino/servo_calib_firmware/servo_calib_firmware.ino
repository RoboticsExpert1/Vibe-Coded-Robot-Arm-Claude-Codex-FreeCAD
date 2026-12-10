/*
 * MG996R x12 (two robots) calibration firmware (PCA9685 + Arduino)
 * Required library: "Adafruit PWM Servo Driver Library" (install from the Library Manager)
 *
 * Wiring: PCA9685 SDA/SCL -> Arduino SDA/SCL (UNO: A4/A5), VCC -> 5V, GND -> GND
 *       Servo power: a separate 5~6 V supply (10 A or more recommended) on the PCA9685 V+ terminal, GND shared
 *       Claude J1~J6 = CH0,CH1,CH2,CH7,CH4,CH8 (pins 1,2,3,8,5,9),  GPT J1~J6 = CH10~CH15 (pins 11~16)
 *
 * Serial 115200 bps, commands end with a newline (\n)
 *   P <ch> <ticks>  : set the channel pulse (of ticks 0~4095, only TICK_MIN~TICK_MAX are accepted)
 *   F <ch>          : turn that channel's output off (release torque)
 *   X               : turn all outputs off
 *   ?               : status check -> replies "READY ..."
 */
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const uint8_t  PCA_ADDR   = 0x40;
const uint8_t  NUM_SERVOS = 16;       // channel numbers 0~15 accepted (the GUI uses CH0,1,2,7,4,8 / CH10~15)
const int      TICK_MIN   = 80;        // about 390 us  (safe lower limit)
const int      TICK_MAX   = 620;       // about 3030 us (safe upper limit)
const uint32_t OSC_FREQ   = 27000000;  // PCA9685 internal oscillator calibration (23~27 MHz depending on the board)
const float    PWM_FREQ   = 50.0;      // standard servo 50 Hz (20 ms period)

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
  allOff();          // start with outputs off so the servos don't jump at power-up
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
