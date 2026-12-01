# FORCE Mobile Robot Integrated with Robotic Arm and Gripper

This repository contains a reconstructed ESP32 firmware implementation for the FORCE mobile robot project, based on the team's project report.

> **Source note:** The report contains control algorithms and code excerpts, but not the complete original firmware. This code is a reconstruction that follows the documented pin assignments, control modes, joystick mappings, and calibrated automatic-arm angles. It should not be described as the recovered original source.

## Hardware

- Vietduino ESP32
- PS2 controller receiver
- L298N motor driver
- Four DC geared motors (controlled as left and right motor groups)
- PCA9685 16-channel servo driver
- EEZYbotARM 4-DOF arm
- Three MG90S servos and one G90/SG90 gripper servo
- 2-cell 18650 battery pack, LM2596S regulators, and separate ESP32 supply as described in the report

## Pin mapping

### PS2 receiver

| ESP32 | PS2 receiver |
|---|---|
| GPIO19 | DAT |
| GPIO23 | CMD |
| GPIO18 | CLK |
| GPIO5 | ATT |
| 3V3 | 3V3 |
| GND | GND |

### PCA9685

| ESP32 | PCA9685 |
|---|---|
| GPIO21 | SDA |
| GPIO22 | SCL |
| 3V3 | VCC (logic) |
| GND | GND |

### PCA9685 servo channels

This mapping was checked and confirmed by the project owner:

| PCA9685 channel | Joint |
|---|---|
| CH0 | Base |
| CH1 | Shoulder |
| CH2 | Elbow |
| CH3 | Gripper |

### L298N

| ESP32 | L298N |
|---|---|
| GPIO14 | IN1 |
| GPIO12 | IN2 |
| GPIO25 | IN3 |
| GPIO26 | IN4 |
| GPIO13 | ENA |
| GPIO27 | ENB |
| GND | GND |

The report describes two motor groups (left/right) for differential-drive behavior. Confirm how the four physical motors are wired to the two L298N channels.

## Control modes

Press **SELECT** to cycle:

`CAR_MODE -> MANUAL_ARM_MODE -> AUTOMATIC_ARM_MODE -> CAR_MODE`

The vehicle is stopped when switching modes.

### CAR_MODE

- D-pad UP: forward
- D-pad DOWN: backward
- D-pad LEFT: turn left
- D-pad RIGHT: turn right
- TRIANGLE: increase speed
- CROSS: decrease speed
- No direction pressed: stop

### MANUAL_ARM_MODE

- Right stick RX: shoulder
- Left stick LY: elbow (reversed mapping)
- L1 / L2: decrease / increase gripper angle
- CIRCLE / SQUARE: rotate base in opposite directions

A joystick dead zone of 20 around 127 and smoothing factor `alpha = 0.05` are implemented as documented.

### AUTOMATIC_ARM_MODE

- D-pad UP: forward grab (base 90 degrees)
- D-pad RIGHT: right grab (base 0 degrees)
- D-pad LEFT: left grab (base 180 degrees)

Documented calibrated positions:
- Approach: shoulder 161°, elbow 123°
- Gripper open: 40°
- Gripper closed: 75°
- Retracted posture: shoulder 90°, elbow 180°

The report does not provide the complete original timing or every intermediate command in the automatic routine. The sequence in this repository is therefore a documented reconstruction.

## Arduino IDE setup

1. Install Arduino IDE.
2. Install the ESP32 board package compatible with the actual Vietduino ESP32 board.
3. Install these libraries:
   - PS2X_lib (PS2 controller library; the header used here is `PS2X_lib.h`)
   - Adafruit PWM Servo Driver Library
   - Adafruit BusIO (usually installed as a dependency)
4. Open `FORCE_Robot.ino`.
5. Select the matching ESP32 board and COM port.
6. Compile first, then upload.
7. Open Serial Monitor at **115200 baud**.

If your installed PS2 library uses a different API/header, install a compatible PS2X_lib version rather than changing the wiring blindly.

## First power-on checklist

1. Lift the wheels clear of the floor.
2. Disconnect motor power while checking servo channel assignments.
3. Ensure PCA9685 logic VCC is 3.3 V and servo V+ is supplied by the regulated servo supply (the report specifies 6 V).
4. Do not power servos from the ESP32 3.3 V pin.
5. Check that each servo is connected to its intended PCA9685 channel.
6. Verify servo direction and mechanical limits using small movements before allowing full travel.
7. Reconnect motor power only after servo checks; test movement at low speed.

## Important implementation notes

- `speedFactor = 150` and `stepSpeed = 15` are code defaults because the report does not specify their initial values.
- Initial servo pose (base 90°, shoulder 90°, elbow 180°, gripper 40°) is a safe starting assumption for initial testing, not a value specified in the report. Verify it against the physical arm.
- Servo pulse range is initially set to 500–2500 µs at 50 Hz. Calibrate for the actual servo model and linkage.
- GPIO12 is an ESP32 strapping pin. The report assigns it to L298N IN2; verify the board boots reliably with the actual driver wiring connected.
- On the L298N module, remove the ENA/ENB jumpers if PWM speed control is driven from GPIO13/GPIO27.
- If motor direction is reversed, verify motor polarity and wiring before changing the control logic.

## Project provenance

This is a team project. Update this section with each member's actual contributions before publishing. Do not claim work that was completed by another team member.
