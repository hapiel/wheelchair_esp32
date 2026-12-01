# Wheelchair — Hardware

## Hardware
- **MCU**: ESP32 DevKit V1
- **Motor drivers**: 2x BTS7960 (IBT-2), one per motor
- **Motors**: 2x DC motors, differential drive (left/right)
- **Power**: separate supplies for motors and ESP32 logic. The BTS7960 has no 5V regulator; its logic VCC comes from the ESP32 rail.
- **E-stop**: the BTS7960 enable pins (R_EN/L_EN on both modules) are driven by a hardware e-stop circuit, not by the ESP32.

## Wiring
Each BTS7960 gets PWM on RPWM for one direction and LPWM for the other; the inactive input is held at 0.
The right motor is wired the other way round (positive output = backwards); `RIGHT_MOTOR_REVERSED` in
`src/receiver/drive.cpp` corrects that in firmware.

| ESP32 Pin | BTS7960 | Pin | Function |
|---|---|---|---|
| GPIO33 | Left | RPWM | Left motor direction A (PWM) |
| GPIO32 | Left | LPWM | Left motor direction B (PWM) |
| GPIO26 | Right | RPWM | Right motor direction A (PWM) |
| GPIO25 | Right | LPWM | Right motor direction B (PWM) |
| — | Both | R_EN / L_EN | E-stop circuit |
| — | Both | R_IS / L_IS | Not used |
| GPIO2 | — | — | Onboard status LED |
| GPIO15 | — | — | Active buzzer (HIGH = on) |
| GPIO0 | — | — | BOOT button: hold 1 s = show/maintenance mode |
| GPIO21 | TCA9548A | SDA | I2C to the wheel encoders |
| GPIO22 | TCA9548A | SCL | |

## Wheel encoders
2x AS5600 (magnetic, 12-bit absolute angle) behind a TCA9548A I2C multiplexer (0x70): channel 0 = left wheel,
channel 1 = right wheel. Each encoder is geared to turn 2x per wheel turn. Wheels 0.285 m, 0.537 m apart (chair fully unfolded).
These values are settings on the chair (`SET wheel_d ...`), see `motion_plan.md`.

PWM: 5 kHz, 10-bit (`ledc` channels 0–3).

## Dongle
LilyGO T-Dongle-S3 (ESP32-S3, 0.96" ST7735 80x160 display), plugged into the laptop's USB.
Display: SPI MOSI 3, SCLK 5, CS 4, DC 2, RST 1, backlight GPIO38 (active low). Button: GPIO0.

## Software
See `CLAUDE.md` for the project layout, protocol, safety rules, pairing and testing.
