# Bill of Materials (BOM)

Everything not listed here is 3D-printed — see [Print/](Print/README.md).

## Electronics (shared, whole system)

| Item | Qty | Note |
| --- | ---: | --- |
| Arduino (USB serial, 115200 baud) | 1 | wiring: `wiring_arduino_pca9685.png` |
| PCA9685 16-channel servo driver | 1 | I2C address 0x40 |
| MG996R servo (with horn) | 12 | J1–J6 of both arms |
| SG90 servo | 2 | one per gripper |
| 5 V **10 A** power supply | 1 | thick wires; consider supplementary feeds so everything doesn't go through one V+ terminal |

## GPT arm (R6_MarkedGussets) — buy list

| Item | Qty | Note |
| --- | ---: | --- |
| 688 bearing (8 × 16 × 5 mm) | 6 | J1 track rollers ×3 + J2/J3/J5 opposite side ×3 |
| M4 × 6 screw | 45 | servo ears 24, cartridges 6, roller axles 6, bench mount 3, moving side 3, trunnion outer 3 |
| M4 × 6 screw (gripper mount) | 4 | L6 flange, 18 × 18 pattern |
| M3 × 4 screw | 24 | horn-to-link, 4 per joint |
| Servo center screw | 6 | included in the servo package |

Printed hardware for this arm (27 small parts: axles, sleeves, spacers, washers): `Print/gpt/hardware/`.

## Claude arm (ASM_RobotArm6) — buy list

| Item | Qty | Note |
| --- | ---: | --- |
| 688 bearing (8 × 16 × 5 mm) | — | 2 printed bearing caps (`P05_BearingCap688`) are in the design; exact count and fastener list **not yet compiled** — check your build / open an issue |
| M4 / M3 screws | — | same note as above |

## Base plate
Shared `base_plate_x1.stl`, holes Ø3.65 mm (M4 tap): 8 holes = Claude, 12 holes = GPT. You also need a work surface / board to mount the plate (M4 tapped).

## Not in the model
Gripper body fasteners, servo controller wiring/connectors, cable management, Phillips screwdriver (Ø5 shaft) for the servo ears.