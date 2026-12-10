# Hardware and wiring

## Components

| Function | Component |
|:--|:--|
| Flight controller | Pixhawk 6X |
| Companion computer | Raspberry Pi 5 |
| Camera | Inno Maker U20CAM-1080P (USB) |
| GPS | M10N |
| Release mechanism | SG90 micro servo (PWM from Raspberry Pi GPIO18) |
| Motors | High Torque 900KV 3115 brushless x4 |
| ESC | Tekko32 F4 Metal 4-in-1 65A (AM32) |
| Frame | S500 |
| Battery | 6S |
| Telemetry | SiK radio, 915 MHz |

## Wiring

On each UART link, the transmit line of one device goes to the receive line of the other. Pixhawk 6X TELEM ports are 6-pin JST-GH: pin 1 = 5 V, 2 = TX (out), 3 = RX (in), 4 = CTS (in), 5 = RTS (out), 6 = GND. TELEM1, TELEM2 and TELEM3 map to UART7, UART5 and UART2.

| Link | Pixhawk / Pi side | Device side and notes |
|:--|:--|:--|
| M10 GPS | Pixhawk GPS1 (JST-GH 10-pin) | Holybro 10-pin cable, one-to-one. GPS on UART, compass on I2C |
| ELRS RC receiver | Pixhawk TELEM3 (UART2) | Pin 1 5 V to receiver 5 V; pin 2 TX to receiver RX; pin 3 RX from receiver TX; pin 6 GND. PX4: `RC_CRSF_PRT_CFG` = TELEM3 |
| SiK telemetry radio | Pixhawk TELEM1 (UART7) | TX7 to radio RX; RX7 from radio TX; CTS and RTS crossed; 5 V; GND |
| Raspberry Pi 5 | Pixhawk TELEM2 (UART5) | Pi GPIO14 (TXD, header pin 8) to TELEM2 pin 3 RX; Pi GPIO15 (RXD, header pin 10) from TELEM2 pin 2 TX; Pi GND to TELEM2 pin 6. TELEM2 pin 1 (5 V) is **not** connected to the Pi |
| SG90 servo (gripper) | Pi GPIO18 (header pin 12) | PWM signal from GPIO18. Servo power from a BEC fed by the 6S battery, with servo ground tied to the BEC ground and to a Pi ground. The servo is not powered from the Pi's 5 V pin |
| USB camera | Pi USB port | USB power and video |
| ESC and motors | Pixhawk motor outputs 1 to 4 | AM32 4-in-1 ESC drives four 3115 motors; powered from the 6S battery |

## Release mechanism

An SG90 micro servo drives a gripper claw that clamps the bottle between its jaws. The claw arm was changed from a 3D-printed part in the first semester to aluminum in the second, for reliability.

Load check: the bottle weighs 0.5 lb (0.227 kg), so W = 2.22 N. The SG90 stall torque is about 1.8 kg·cm at 4.8 V (0.177 N·m). For an assumed 2 cm arm the load torque is 0.044 N·m, a safety factor of 4.0. In a 2 g manoeuvre the load doubles and the factor is still 2.0. These figures are conservative, since part of the weight is carried by the claw's contact with the bottle rather than the servo shaft.

## Pre-flight checks used

RC mode switch and kill switch tested with propellers off, 3D GPS fix, props tight, battery checked and swapped below about 30% charge.
