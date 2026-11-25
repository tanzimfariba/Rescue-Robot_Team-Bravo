# Rover pin map (rulebook 3.2.2: pin map of the rover circuit)

Source: `docs/Rescue_Rover_Wiring_Diagrams.pdf` (final, 22 Nov 2026). Three ESP32 boards, no wires between them:
the rover board and the camera board talk to the dashboard over Wi-Fi, the handheld talks to the rover by ESP-NOW.
Common GND on everything. The ESP32-S3-CAM is fixed to the chassis.

## ESP32 DevKit V1 (rover) - `ESP32_Rover_Drive/ESP32_Rover_Drive.ino`
| Pin | Goes to | Via |
|---|---|---|
| VIN | +5V rail (5 V logic buck OUT+) | |
| GND | GND rail | |
| 3V3 | OLED VCC, E-stop pull-up | 3.3 V output |
| GPIO13 | Servo signal (servo turns the OLED display) | |
| GPIO14 | Front HC-SR04 TRIG | |
| GPIO16 | BTS7960 #2 (right) RPWM | |
| GPIO17 | BTS7960 #2 (right) LPWM | |
| GPIO18 | BTS7960 #1 (left) RPWM | |
| GPIO19 | BTS7960 #1 (left) LPWM | |
| GPIO21 | OLED SDA | I2C |
| GPIO22 | OLED SCL | I2C |
| GPIO23 | Relay IN (motor power) | relay VCC to +5V |
| GPIO25 | Front-left HC-SR04 TRIG | |
| GPIO26 | E-stop push button to GND | 10 k pull-up to 3V3 |
| GPIO27 | Front-right HC-SR04 TRIG | |
| GPIO32 | BTS7960 #1 R_EN + L_EN | jumper R_EN-L_EN |
| GPIO33 | BTS7960 #2 R_EN + L_EN | jumper R_EN-L_EN |
| GPIO34 | Front-right HC-SR04 ECHO | 10 k / 2 x 10 k divider |
| GPIO35 | BAT+ (switched) | 4 x 10 k / 10 k divider + 100 nF |
| GPIO36 (VP) | Front HC-SR04 ECHO | 10 k / 2 x 10 k divider |
| GPIO39 (VN) | Front-left HC-SR04 ECHO | 10 k / 2 x 10 k divider |

The VL53L0X ToF sensor was removed (replaced by the Hazmat sensor; its pins are not assigned yet).
The wiring PDF still shows the VL53L0X on GPIO21/22.

The wiring PDF labels the GPIO25/39 and GPIO27/34 sensors "rear" and "side"; the pins are identical.
Mount them where they are useful; only the dashboard labels (front-left / front-right) depend on it.

## GOOUUU ESP32-S3-CAM N16R8 - `ESP32S3_CAM_MJPEG_only/ESP32S3_CAM_MJPEG_only.ino`
| Pin | Goes to | Via |
|---|---|---|
| 5V | +5V rail | |
| GND | GND rail | |
| 3V3 | INMP441 VDD, QMC5883P (GY-273) VCC | 3.3 V output |
| GPIO1 / GPIO2 | QMC5883P (GY-273, I2C 0x2C) SDA / SCL | |
| GPIO14 | INMP441 WS + MAX98357A LRC | shared |
| GPIO41 | INMP441 SCK + MAX98357A BCLK | shared |
| GPIO42 | INMP441 SD | |
| GPIO47 | MAX98357A DIN | |
| OV2640 | onboard connector | do not reuse GPIO 4-13, 15-18, 35-37 |

GPIO8 / GPIO9 are OV2640 data lines on this board: do not use them for the magnetometer.

INMP441 L/R to GND. MAX98357A Vin to +5V, GAIN and SD open. Speaker on the amp's + / - screws.

## Handheld ESP32 - `ESP32_Handheld_Controller/ESP32_Handheld_Controller.ino`
| Pin | Goes to |
|---|---|
| GPIO32 / 33 / 25 / 26 | Forward / Reverse / Left / Right button to GND |
| GPIO27 / 13 | Speed + / Speed - button to GND |
| USB | power bank |

## Power
Battery + -> 15 A fuse -> main switch -> BAT+ (switched). BAT+ -> relay COM; relay NO -> both BTS7960 B+ and the
servo buck. BAT+ -> 5 V logic buck -> +5V rail. Battery - is the GND star point. See page 2 of the wiring PDF.


## Autonomous obstacle-avoidance sonar (drive ESP32)

| Direction | TRIG | ECHO |
|---|---:|---:|
| Front | GPIO14 | GPIO36 (VP) |
| Left/front-left | GPIO25 | GPIO39 (VN) |
| Right/front-right | GPIO27 | GPIO34 |

HC-SR04 ECHO is 5 V: use a voltage divider on each ECHO line before the ESP32 input. All sensor grounds must be common. Autonomous obstacle avoidance uses only these on-board readings; the dashboard is telemetry/control UI and does not compute navigation.
