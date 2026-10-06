#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <ESPAsyncWebServer.h>
#include <ElegantOTA.h>
#include <WiFiUdp.h>
#include <OSCMessage.h>

// ---------------------------------------------------------------------------
// Configuration - adjust to match the actual wiring on the breadboard.
// ---------------------------------------------------------------------------

// WiFi fallback AP (served when no saved network is reachable).
static const char *AP_SSID = "esp32car";
static const char *AP_PASSWORD = "esp32car";
static const uint8_t WIFI_CONNECT_TIMEOUT_S = 5;

// Hostname used for mDNS (wheelchair.local), ArduinoOTA, and WiFiManager's AP.
static const char *HOSTNAME = "wheelchair";

// OSC control: single combined "/car/drive <throttle -1..1> <steering -1..1>"
// message, differential-drive mixed in software. Simpler than separate
// per-direction messages and avoids conflicting forward/backward state.
static const uint16_t OSC_PORT = 8000;
static const char *OSC_DRIVE_ADDRESS = "/car/drive";

// Failsafe: the controller must send "/car/heartbeat" (or "/car/drive")
// regularly. If nothing arrives within this window, the motors stop and stay
// stopped until the next "/car/drive" message.
static const char *OSC_HEARTBEAT_ADDRESS = "/car/heartbeat";
static const uint32_t HEARTBEAT_TIMEOUT_MS = 250;

// Soft start: whenever control (re)starts after the heartbeat was lost (or at
// boot), motor output is scaled from 0 up to 100% over this window, so a
// controller that is already sending when the chair comes up can't jerk it.
static const uint32_t SOFT_START_MS = 5000;

// Onboard status LED: on = connected to a saved network, blinking = serving
// its own fallback AP / config portal, off = no connection at all.
static const uint8_t LED_PIN = 2;

// Active buzzer (HIGH = sounding). Beeps briefly when the heartbeat is lost,
// and on "/car/beep <ms>" for the given duration (0 silences it).
static const uint8_t BUZZER_PIN = 15;
static const char *OSC_BEEP_ADDRESS = "/car/beep";
static const uint32_t HEARTBEAT_LOST_BEEP_MS = 50;

// Motor controller
static const uint8_t PIN_LEFT_RPWM = 33;
static const uint8_t PIN_LEFT_LPWM = 32;
static const uint8_t PIN_RIGHT_RPWM = 26;
static const uint8_t PIN_RIGHT_LPWM = 25;

static const uint8_t PWM_CHANNEL_LEFT_RPWM = 0;
static const uint8_t PWM_CHANNEL_LEFT_LPWM = 1;
static const uint8_t PWM_CHANNEL_RIGHT_RPWM = 2;
static const uint8_t PWM_CHANNEL_RIGHT_LPWM = 3;
static const uint32_t PWM_FREQ_HZ = 5000;
static const uint8_t PWM_RESOLUTION_BITS = 10; // duty range 0-1023
static const uint32_t PWM_MAX_DUTY = (1 << PWM_RESOLUTION_BITS) - 1;

// ---------------------------------------------------------------------------

WiFiManager wifiManager;
AsyncWebServer server(80);
WiFiUDP oscUdp;

uint32_t lastHeartbeatMs = 0;
bool heartbeatLost = true; // motors stay stopped until the first message
uint32_t softStartBeginMs = 0;

// Latest commanded values; applied (with soft-start scaling) from loop().
float targetThrottle = 0.0f;
float targetSteering = 0.0f;

void setMotor(uint8_t channelIn1, uint8_t channelIn2, float speed)
{
  speed = constrain(speed, -1.0f, 1.0f);
  uint32_t duty = (uint32_t)(fabsf(speed) * PWM_MAX_DUTY);

  if (speed > 0.0f)
  {
    ledcWrite(channelIn1, duty);
    ledcWrite(channelIn2, 0);
  }
  else if (speed < 0.0f)
  {
    ledcWrite(channelIn1, 0);
    ledcWrite(channelIn2, duty);
  }
  else
  {
    ledcWrite(channelIn1, 0);
    ledcWrite(channelIn2, 0);
  }
}

void stopMotors()
{
  setMotor(PWM_CHANNEL_LEFT_RPWM, PWM_CHANNEL_LEFT_LPWM, 0.0f);
  setMotor(PWM_CHANNEL_RIGHT_RPWM, PWM_CHANNEL_RIGHT_LPWM, 0.0f);
}

void applyDrive(float throttle, float steering)
{
  float left = constrain(throttle + steering, -1.0f, 1.0f);
  float right = constrain(throttle - steering, -1.0f, 1.0f);
  setMotor(PWM_CHANNEL_LEFT_RPWM, PWM_CHANNEL_LEFT_LPWM, left);
  setMotor(PWM_CHANNEL_RIGHT_RPWM, PWM_CHANNEL_RIGHT_LPWM, right);
}

bool buzzerOn = false;
uint32_t buzzerStartMs = 0;
uint32_t buzzerDurationMs = 0;

void beep(uint32_t durationMs)
{
  buzzerOn = durationMs > 0;
  buzzerStartMs = millis();
  buzzerDurationMs = durationMs;
  digitalWrite(BUZZER_PIN, buzzerOn ? HIGH : LOW);
}

void updateBuzzer()
{
  if (buzzerOn && millis() - buzzerStartMs >= buzzerDurationMs)
  {
    buzzerOn = false;
    digitalWrite(BUZZER_PIN, LOW);
  }
}

void handleBeepMessage(OSCMessage &msg, int /*addrOffset*/)
{
  if (msg.size() < 1)
  {
    return;
  }

  float durationMs;
  if (msg.isInt(0))
  {
    durationMs = msg.getInt(0);
  }
  else if (msg.isFloat(0))
  {
    durationMs = msg.getFloat(0);
  }
  else
  {
    return;
  }
  beep(durationMs > 0.0f ? (uint32_t)durationMs : 0);
}

void feedHeartbeat()
{
  lastHeartbeatMs = millis();
  if (heartbeatLost)
  {
    heartbeatLost = false;
    softStartBeginMs = lastHeartbeatMs;
    Serial.println("Heartbeat OK - soft start.");
  }
}

void handleHeartbeatMessage(OSCMessage & /*msg*/, int /*addrOffset*/)
{
  feedHeartbeat();
}

void handleDriveMessage(OSCMessage &msg, int /*addrOffset*/)
{
  if (msg.size() < 2 || !msg.isFloat(0) || !msg.isFloat(1))
  {
    return;
  }

  feedHeartbeat();
  targetThrottle = msg.getFloat(0);
  targetSteering = msg.getFloat(1);
}

void updateMotors()
{
  if (heartbeatLost)
  {
    return;
  }
  uint32_t elapsed = millis() - softStartBeginMs;
  float scale = elapsed >= SOFT_START_MS ? 1.0f : (float)elapsed / SOFT_START_MS;
  applyDrive(targetThrottle * scale, targetSteering * scale);
}

void checkHeartbeat()
{
  if (!heartbeatLost && millis() - lastHeartbeatMs > HEARTBEAT_TIMEOUT_MS)
  {
    heartbeatLost = true;
    targetThrottle = 0.0f;
    targetSteering = 0.0f;
    stopMotors();
    beep(HEARTBEAT_LOST_BEEP_MS);
    Serial.println("Heartbeat lost - motors stopped.");
  }
}

// Runs on its own FreeRTOS task so the LED still reacts while the main task
// is blocked inside WiFiManager's captive portal loop.
void ledStatusTask(void * /*param*/)
{
  bool blinkPhase = false;
  for (;;)
  {
    if (WiFi.status() == WL_CONNECTED)
    {
      digitalWrite(LED_PIN, HIGH);
      vTaskDelay(pdMS_TO_TICKS(200));
    }
    else if (WiFi.getMode() == WIFI_AP || WiFi.getMode() == WIFI_AP_STA)
    {
      blinkPhase = !blinkPhase;
      digitalWrite(LED_PIN, blinkPhase ? HIGH : LOW);
      vTaskDelay(pdMS_TO_TICKS(300));
    }
    else
    {
      digitalWrite(LED_PIN, LOW);
      vTaskDelay(pdMS_TO_TICKS(200));
    }
  }
}

void setupMotors()
{
  ledcSetup(PWM_CHANNEL_LEFT_RPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_LEFT_RPWM, PWM_CHANNEL_LEFT_RPWM);
  ledcSetup(PWM_CHANNEL_LEFT_LPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_LEFT_LPWM, PWM_CHANNEL_LEFT_LPWM);
  ledcSetup(PWM_CHANNEL_RIGHT_RPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_RIGHT_RPWM, PWM_CHANNEL_RIGHT_RPWM);
  ledcSetup(PWM_CHANNEL_RIGHT_LPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_RIGHT_LPWM, PWM_CHANNEL_RIGHT_LPWM);

  stopMotors();
}

static const uint8_t PIN_WIFI_RESET_BTN = 0; // BOOT button
static const uint32_t WIFI_RESET_HOLD_MS = 3000;

// Polled from loop(): holding BOOT for WIFI_RESET_HOLD_MS at runtime clears
// the saved WiFi and reboots into the config portal. (Holding it during
// power-on would put the ESP32 into flash download mode instead.)
void checkWifiResetButton()
{
  static uint32_t pressedSinceMs = 0;

  if (digitalRead(PIN_WIFI_RESET_BTN) != LOW)
  {
    pressedSinceMs = 0;
    return;
  }

  if (pressedSinceMs == 0)
  {
    pressedSinceMs = millis();
    Serial.println("BOOT held - keep holding to clear WiFi...");
  }
  else if (millis() - pressedSinceMs > WIFI_RESET_HOLD_MS)
  {
    Serial.println("Clearing WiFi settings and rebooting.");
    stopMotors();
    wifiManager.resetSettings();
    delay(200);
    ESP.restart();
  }
}

bool wifiConfigSaved = false;

void setupWiFi()
{
  wifiManager.setConnectTimeout(WIFI_CONNECT_TIMEOUT_S);
  wifiManager.setHostname(HOSTNAME);
  wifiManager.setSaveConfigCallback([]()
                                    { wifiConfigSaved = true; });
  // Blocks here: tries the last saved network first; on failure, brings up
  // the esp32car AP with a captive config portal until credentials are set.
  wifiManager.autoConnect(AP_SSID, AP_PASSWORD);
  // The portal's web server can keep port 80 busy after it closes, so our
  // own web page wouldn't load. Reboot once to start clean on the new network.
  if (wifiConfigSaved)
  {
    Serial.println("New WiFi saved - rebooting.");
    delay(200);
    ESP.restart();
  }
  // Modem sleep delays incoming packets by up to a few hundred ms, which
  // would trip the heartbeat timeout.
  WiFi.setSleep(false);
}

void setupWebServer()
{
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request)
            {
    String page =
        "<html><body>"
        "<h1>ESP32 Rover</h1>"
        "<p><a href=\"/update\">Firmware update (OTA)</a></p>"
        "<form action=\"/resetwifi\" method=\"POST\">"
        "<button type=\"submit\">Forget WiFi &amp; reopen config portal</button>"
        "</form>"
        "</body></html>";
    request->send(200, "text/html", page); });

  server.on("/resetwifi", HTTP_POST, [](AsyncWebServerRequest *request)
            {
    request->send(200, "text/plain", "WiFi settings cleared, rebooting...");
    wifiManager.resetSettings();
    delay(500);
    ESP.restart(); });

  ElegantOTA.begin(&server);
  server.begin();
}

void setupOTA()
{
  ArduinoOTA.setHostname(HOSTNAME);
  // The upload blocks loop(), so the heartbeat check can't stop the motors.
  ArduinoOTA.onStart([]()
                     {
    stopMotors();
    beep(0); });
  ArduinoOTA.begin();
}

void setupMDNS()
{
  if (MDNS.begin(HOSTNAME))
  {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("osc", "udp", OSC_PORT);
  }
}

void setup()
{
  // Drive the motor pins low first thing: until then they float, which can
  // make the motor driver twitch during boot.
  setupMotors();

  Serial.begin(115200);
  delay(1000); // let the USB-serial bridge / monitor catch up before we print
  Serial.println("\nBooting...");

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  xTaskCreate(ledStatusTask, "ledStatus", 2048, nullptr, 1, nullptr);
  pinMode(PIN_WIFI_RESET_BTN, INPUT_PULLUP);

  Serial.println("Starting WiFiManager (autoConnect)...");
  setupWiFi();
  Serial.print("WiFi state: ");
  Serial.println(WiFi.status() == WL_CONNECTED ? "connected to saved network" : "running as esp32car AP");

  Serial.println("Starting mDNS...");
  setupMDNS();

  Serial.println("Starting web server...");
  setupWebServer();

  Serial.println("Starting ArduinoOTA...");
  setupOTA();

  oscUdp.begin(OSC_PORT);

  Serial.print("Ready. IP: ");
  Serial.println(WiFi.localIP());
}

void loop()
{
  ArduinoOTA.handle();

  int packetSize = oscUdp.parsePacket();
  if (packetSize > 0)
  {
    OSCMessage msg;
    while (packetSize--)
    {
      msg.fill(oscUdp.read());
    }
    if (!msg.hasError())
    {
      msg.route(OSC_DRIVE_ADDRESS, handleDriveMessage);
      msg.route(OSC_HEARTBEAT_ADDRESS, handleHeartbeatMessage);
      msg.route(OSC_BEEP_ADDRESS, handleBeepMessage);
    }
  }

  checkHeartbeat();
  updateMotors();
  updateBuzzer();
  checkWifiResetButton();
}
