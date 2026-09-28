# ESP32 OSC-Controlled Wheelchair — Project Plan

## Hardware
- **MCU**: ESP32 DevKit V1
- **Motor drivers**: 2x BTS7960 (IBT-2), one per motor
- **Motors**: 2x DC motors, differential drive (left/right)
- **Power**: separate supplies for motors and ESP32 logic. The BTS7960 has no 5V regulator; its logic VCC comes from the ESP32 rail.
- **E-stop**: the BTS7960 enable pins (R_EN/L_EN on both modules) are driven by a hardware e-stop circuit, not by the ESP32.

## Wiring
Each BTS7960 gets PWM on RPWM for one direction and LPWM for the other; the inactive input is held at 0.

| ESP32 Pin | BTS7960 | Pin | Function |
|---|---|---|---|
| GPIO33 | Left | RPWM | Left motor direction A (PWM) |
| GPIO32 | Left | LPWM | Left motor direction B (PWM) |
| GPIO26 | Right | RPWM | Right motor direction A (PWM) |
| GPIO25 | Right | LPWM | Right motor direction B (PWM) |
| — | Both | R_EN / L_EN | E-stop circuit |
| — | Both | R_IS / L_IS | Not used |
| GPIO2 | — | — | Onboard status LED |

PWM: 5 kHz, 10-bit (`ledc` channels 0–3).

## Software (PlatformIO, Arduino framework)

### WiFi
- `WiFiManager` tries the saved network for 5 s. If that fails, it opens an AP with a captive config portal.
- AP: **SSID `esp32car`, password `esp32car`**
- After new credentials are saved in the portal, the ESP32 reboots once, so the main web page gets port 80.
- mDNS hostname: `wheelchair.local`
- Status LED (GPIO2): on = connected to saved network, blinking = AP/config portal, off = no connection.
- Hold BOOT for 3 s while running: clears saved WiFi and reboots into the config portal.
- WiFi modem sleep is disabled, so incoming packets aren't delayed.

### Web page (`http://wheelchair.local/`)
- Link to `/update` (ElegantOTA firmware upload)
- "Forget WiFi" button: clears saved credentials and reboots into the config portal

### OTA
- Web upload at `/update`
- From PlatformIO: `pio run -e ota -t upload` (ArduinoOTA, no password)
- USB: `pio run -e esp32dev -t upload`

### OSC control
- UDP port `8000`
- `/car/drive <float throttle -1..1> <float steering -1..1>`
- Mixed in software: `left = throttle + steering`, `right = throttle - steering`, each clamped to -1..1
- `/car/heartbeat` (no arguments): send every 50 ms. `/car/drive` also counts as a heartbeat.
- **Failsafe**: if nothing arrives for 250 ms (`HEARTBEAT_TIMEOUT_MS`), the motors stop. They stay stopped until the next `/car/drive`; a heartbeat alone doesn't restart them.
- Motors also stop when an ArduinoOTA upload starts.

## Libraries
```ini
platform = espressif32@6.9.0
lib_deps =
    tzapu/WiFiManager @ ^2.0.17
    esp32async/ESPAsyncWebServer @ ^3.7.3
    esp32async/AsyncTCP @ ^3.3.2
    ayushsharma82/ElegantOTA @ ^3.1.6
    cnmat/OSC @ ^1.0.0
```
Use the `esp32async` forks of ESPAsyncWebServer/AsyncTCP; ElegantOTA 3.x doesn't compile with the others.

## Testing
1. **Serial bring-up**: `pio run -e esp32dev -t upload -t monitor`. Check that the boot log shows WiFi connecting (or the AP coming up) and the IP, with no reboot loop.
2. **Network**: `ping wheelchair.local`, then open `http://wheelchair.local/`.
3. **OSC, motors unpowered**: send `/car/drive` to `wheelchair.local:8000` and check the received values (temporary serial print in `handleDriveMessage()`).
4. **Motors, wheels off the ground**: check `throttle=±1, steering=0` and `throttle=0, steering=±1` each drive the correct wheel in the correct direction.
5. **Heartbeat**: while driving, stop the sender (or turn off the laptop's WiFi). The motors should stop and the serial log should show `Heartbeat lost - motors stopped.`
6. **E-stop**: with OSC commands still arriving, press the e-stop and confirm both motors stop.
7. **WiFi reset**: hold BOOT for 3 s. The LED should start blinking and the `esp32car` AP should appear.
8. **OTA**: confirm both `pio run -e ota -t upload` and the `/update` page work.
