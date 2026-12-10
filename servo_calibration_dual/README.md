# MG996R x12 캘리브레이션 (두 로봇, PCA9685 1장)

| 로봇 | 채널 |
| --- | --- |
| 클로드 (ASM_RobotArm6) J1~J6 | 보드 1,2,3,8,5,9번 = CH0,CH1,CH2,**CH7**,CH4,**CH8** (2026-12-03 변경: J4 CH3→CH7, J6 CH5→CH8) |
| 지피티 (R6_MarkedGussets) J1~J6 | 보드 11~16번 = CH10~CH15 |

그리퍼(CH6, CH9 SG90)는 캘리브레이션 대상이 아니며, 제어 펌웨어의 `GRIP_MIN_US / GRIP_MAX_US` 를 씁니다.

## 순서
1. `arduino/servo_calib_firmware/servo_calib_firmware.ino` 업로드 (Adafruit PWM Servo Driver Library 필요, 시리얼 모니터는 닫기)
2. `pip install -r python/requirements.txt` → `python python/servo_calib_gui.py`
3. 포트 연결 → "준비 완료" 확인
4. 한 화면(스크롤)에서 12채널 각각 슬라이더 / ±1, ±10 으로 혼을 각도기에 맞추고 `0° 저장`, `90° 저장`, `180° 저장`
5. `각도 테스트` 로 45°, 135° 등 확인
6. **`calib.h 를 제어기 폴더에 바로 저장`** → `../robot_dual_gui_go/robot_dual_gui/arduino/dual_servo_controller/calib.h` 에 CH0~CH15 표가 써짐 → `dual_servo_controller.ino` 다시 업로드

값은 `python/servo_calib_v2.json` 에 자동 저장됩니다.
예전 배치(CH0~5)로 측정한 `python/servo_calib.json` 은 **수정하지 않습니다.** v2 파일이 없을 때 처음 한 번만 읽어서 CH3→CH7, CH5→CH8 로 옮겨 v2 를 만듭니다 (서보를 그대로 옮겨 꽂았으므로 다시 측정할 필요 없음).

## 주의
- 서보 전원은 PCA9685 V+ 에 별도 전원, GND 공통. 끝단에서 "지잉" 소리가 나면 기계적 한계이므로 안쪽으로 되돌려 저장.
- 값 단위는 PCA9685 tick (50 Hz, oscillator 27 MHz). 보드를 바꾸면 다시 측정하세요.
- `전체 OFF`, 연결 해제, 창 닫기는 `X` 명령으로 CH0~CH15 를 모두 끕니다.
