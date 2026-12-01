#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <ESPAsyncWebServer.h>
#include <ElegantOTA.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <protocol.h>
#include <espnow_radio.h>
#include <build_info.h>

#include "commands.h"
#include "config.h"
#include "drive.h"
#include "encoders.h"

// ---------------------------------------------------------------------------
// Two boot modes:
//  - SHOW (default, every power-on): ESP-NOW only on a fixed channel, no AP,
//    no WiFi network. Driven by the dongle.
//  - MAINTENANCE: hold BOOT for 1 s while running. Motors locked, the chair
//    opens its own WiFi AP with a web page (pairing info, OTA upload).
//    Hold BOOT 1 s again, use the web page, or power-cycle to go back.
// ---------------------------------------------------------------------------

static const char *HOSTNAME = "wheelchair";
static const char *MAINT_AP_SSID = "wheelchair-setup";
static const char *MAINT_AP_PASSWORD = "wheelchair"; // WPA2 needs >= 8 chars

static const uint8_t PIN_BOOT_BTN = 0;
static const uint32_t MODE_SWITCH_HOLD_MS = 1000;

// Onboard status LED. Show mode: on = driving, fast blink = radio link OK but
// laptop not live, off = no radio link. Maintenance mode: slow blink.
static const uint8_t LED_PIN = 2;

// Telemetry switches itself off when the dongle has been gone this long.
static const uint32_t TELEMETRY_LINK_TIMEOUT_MS = 2000;

static const uint32_t PAIRED_BEEP_MS = 400;
static const uint32_t MAINTENANCE_BEEP_MS = 150;

// Lives in RTC memory: survives ESP.restart() but not a power cycle, so
// maintenance mode is always a deliberate one-off and power-on is show mode.
static const uint32_t MAINTENANCE_MAGIC = 0x4D41494E; // "MAIN"
RTC_NOINIT_ATTR uint32_t bootIntoMaintenance;

// ---------------------------------------------------------------------------

bool maintenanceMode = false;
Preferences prefs;
AsyncWebServer server(80);
DNSServer dnsServer; // maintenance mode only: captive portal
bool rebootRequested = false;

// Paired dongle. Written by loop() / web handlers, read by the ESP-NOW receive
// callback (WiFi task), so access goes through rxMux.
uint8_t dongleMac[6];
bool paired = false;

// ESP-NOW callbacks run on the WiFi task; they hand packets to loop() here.
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
ControlPacket rxControl;
bool rxControlPending = false;
uint8_t rxPairMac[6];
bool rxPairPending = false;
bool rxSetupPending = false;
TextRequest rxText;
bool rxTextPending = false;

// Sequence / beep tracking for accepted ControlPackets (loop() only).
bool seqValid = false;
uint16_t lastSeq = 0;
uint32_t lastAcceptMs = 0;
uint8_t lastBeepId = 0;
uint8_t lastDriveId = 0; // changes on every D line: switch to power mode

// Relayed text commands: each msgId is executed once; a repeat (the dongle
// didn't get all reply lines) only resends the stored replies.
bool textEver = false;
uint16_t lastTextMsgId = 0;
String textReplies[TEXT_REPLY_MAX_LINES];
uint8_t textReplyCount = 0;

String macToString(const uint8_t *mac)
{
  char buf[18];
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(buf);
}

bool parseMac(const String &text, uint8_t *mac)
{
  unsigned int b[6];
  if (sscanf(text.c_str(), "%x:%x:%x:%x:%x:%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6)
  {
    return false;
  }
  for (int i = 0; i < 6; i++)
  {
    if (b[i] > 0xFF)
    {
      return false;
    }
    mac[i] = b[i];
  }
  return true;
}

String ownMac()
{
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA); // the address ESP-NOW uses in show mode
  return macToString(mac);
}

// --- Pairing storage --------------------------------------------------------

void loadPairing()
{
  prefs.begin("wheelchair", true);
  paired = prefs.getBytes("dongle", dongleMac, 6) == 6;
  prefs.end();
}

void savePairing(const uint8_t *mac)
{
  prefs.begin("wheelchair", false);
  prefs.putBytes("dongle", mac, 6);
  prefs.end();
  portENTER_CRITICAL(&rxMux);
  memcpy(dongleMac, mac, 6);
  paired = true;
  portEXIT_CRITICAL(&rxMux);
}

void forgetPairing()
{
  prefs.begin("wheelchair", false);
  prefs.remove("dongle");
  prefs.end();
  portENTER_CRITICAL(&rxMux);
  paired = false;
  portEXIT_CRITICAL(&rxMux);
}

// --- Mode switching ---------------------------------------------------------

void rebootInto(bool maintenance)
{
  driveStop();
  bootIntoMaintenance = maintenance ? MAINTENANCE_MAGIC : 0;
  Serial.println(maintenance ? "Rebooting into MAINTENANCE mode." : "Rebooting into SHOW mode.");
  delay(100);
  ESP.restart();
}

// Polled from loop(). (Holding BOOT during power-on would put the ESP32 into
// flash download mode instead, so this only works while running.)
void checkModeButton()
{
  // Wait for a release first, so the hold that triggered the previous reboot
  // can't immediately trigger another one.
  static bool released = false;
  static uint32_t pressedSinceMs = 0;

  if (digitalRead(PIN_BOOT_BTN) != LOW)
  {
    released = true;
    pressedSinceMs = 0;
    return;
  }
  if (!released)
  {
    return;
  }
  if (pressedSinceMs == 0)
  {
    pressedSinceMs = millis();
  }
  else if (millis() - pressedSinceMs >= MODE_SWITCH_HOLD_MS)
  {
    rebootInto(!maintenanceMode);
  }
}

// --- Show mode: ESP-NOW -----------------------------------------------------

bool addPeer(const uint8_t *mac)
{
  if (esp_now_is_peer_exist(mac))
  {
    return true;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len)
{
  if (len < 1)
  {
    return;
  }

  if (data[0] == PKT_CONTROL)
  {
    ControlPacket pkt;
    if (!packetParse(data, len, PKT_CONTROL, pkt))
    {
      return;
    }
    portENTER_CRITICAL(&rxMux);
    // Only the paired dongle may drive the chair.
    if (paired && memcmp(mac, dongleMac, 6) == 0)
    {
      rxControl = pkt;
      rxControlPending = true;
    }
    portEXIT_CRITICAL(&rxMux);
  }
  else if (data[0] == PKT_PAIR_REQUEST)
  {
    PairPacket pkt;
    if (!packetParse(data, len, PKT_PAIR_REQUEST, pkt) || pkt.key != PAIR_KEY)
    {
      return;
    }
    portENTER_CRITICAL(&rxMux);
    memcpy(rxPairMac, mac, 6);
    rxPairPending = true;
    portEXIT_CRITICAL(&rxMux);
  }
  else if (data[0] == PKT_SETUP_REQUEST)
  {
    PairPacket pkt;
    if (!packetParse(data, len, PKT_SETUP_REQUEST, pkt) || pkt.key != PAIR_KEY)
    {
      return;
    }
    portENTER_CRITICAL(&rxMux);
    // Only the paired dongle may send the chair into maintenance mode.
    if (paired && memcmp(mac, dongleMac, 6) == 0)
    {
      rxSetupPending = true;
    }
    portEXIT_CRITICAL(&rxMux);
  }
  else if (data[0] == PKT_TEXT_REQUEST)
  {
    TextRequest pkt;
    if (!packetParse(data, len, PKT_TEXT_REQUEST, pkt))
    {
      return;
    }
    portENTER_CRITICAL(&rxMux);
    if (paired && memcmp(mac, dongleMac, 6) == 0)
    {
      rxText = pkt;
      rxTextPending = true;
    }
    portEXIT_CRITICAL(&rxMux);
  }
}

bool linkFresh()
{
  return seqValid && millis() - lastAcceptMs <= LINK_TIMEOUT_MS;
}

void handleControl(const ControlPacket &pkt)
{
  if (pkt.throttle < -AXIS_MAX || pkt.throttle > AXIS_MAX ||
      pkt.steering < -AXIS_MAX || pkt.steering > AXIS_MAX)
  {
    return;
  }

  // After a dropout (or a dongle reboot, which restarts seq at 0) accept any
  // seq; otherwise drop duplicates and out-of-order packets.
  bool resync = !linkFresh();
  if (!resync && !seqIsNewer(pkt.seq, lastSeq))
  {
    return;
  }

  bool newDLine = false;
  if (resync)
  {
    // Don't replay a beep, or a mode switch, from before the dropout.
    lastBeepId = pkt.beepId;
    lastDriveId = pkt.driveId;
  }
  else
  {
    if (pkt.beepId != lastBeepId)
    {
      lastBeepId = pkt.beepId;
      beep(pkt.beepMs);
    }
    if (pkt.driveId != lastDriveId)
    {
      lastDriveId = pkt.driveId;
      newDLine = true;
    }
  }

  lastSeq = pkt.seq;
  lastAcceptMs = millis();
  seqValid = true;

  DriveCommand cmd;
  cmd.throttle = (float)pkt.throttle / AXIS_MAX;
  cmd.steering = (float)pkt.steering / AXIS_MAX;
  cmd.laptopLive = pkt.flags & CTRL_FLAG_LAPTOP_LIVE;
  cmd.newDLine = newDLine;
  driveFeed(cmd);
}

void handlePairRequest(const uint8_t *mac)
{
  static bool loggedRefusal = false;

  if (millis() > PAIRING_WINDOW_MS || driveIsActive())
  {
    if (!loggedRefusal)
    {
      loggedRefusal = true;
      Serial.println("Pairing request ignored: only accepted in the first 30 s after power-on.");
    }
    return;
  }

  if (!paired || memcmp(mac, dongleMac, 6) != 0)
  {
    if (paired)
    {
      esp_now_del_peer(dongleMac);
    }
    savePairing(mac);
    addPeer(mac);
    beep(PAIRED_BEEP_MS);
    Serial.println("Paired with dongle " + macToString(mac));
  }

  // Ack every request; the dongle keeps asking until one arrives.
  PairPacket ack = {};
  ack.type = PKT_PAIR_ACK;
  ack.version = PROTOCOL_VERSION;
  ack.key = PAIR_KEY;
  packetSeal(ack);
  esp_now_send(mac, (const uint8_t *)&ack, sizeof(ack));
}

void sendTextReplies(uint16_t msgId)
{
  for (uint8_t i = 0; i < textReplyCount; i++)
  {
    TextReply reply = {};
    reply.type = PKT_TEXT_REPLY;
    reply.version = PROTOCOL_VERSION;
    reply.msgId = msgId;
    reply.index = i;
    reply.count = textReplyCount;
    strlcpy(reply.text, textReplies[i].c_str(), sizeof(reply.text));
    packetSeal(reply);
    esp_now_send(dongleMac, (const uint8_t *)&reply, sizeof(reply));
  }
}

void handleTextRequest(TextRequest &req)
{
  req.text[TEXT_MAX - 1] = 0;
  if (!textEver || req.msgId != lastTextMsgId)
  {
    textEver = true;
    lastTextMsgId = req.msgId;
    textReplyCount = 0;
    Serial.println(String("Command from dongle: ") + req.text);
    commandExecute(req.text, [](const String &line)
                   {
      if (textReplyCount < TEXT_REPLY_MAX_LINES)
      {
        textReplies[textReplyCount++] = line;
      } });
  }
  sendTextReplies(req.msgId);
}

// Commands typed on the chair's own USB serial (bench testing); replies are
// printed there.
void readUsbSerial()
{
  static char buf[TEXT_MAX];
  static size_t len = 0;
  while (Serial.available() > 0)
  {
    char c = Serial.read();
    if (c == 10 || c == 13) // end of line
    {
      if (len > 0)
      {
        buf[len] = 0;
        commandExecute(buf, [](const String &line)
                       { Serial.println(line); });
      }
      len = 0;
    }
    else if (len < TEXT_MAX - 1)
    {
      buf[len++] = c;
    }
  }
}

void sendTelemetry()
{
  static uint16_t seq = 0;

  if (encodersTelemetryMode() != 0 &&
      (!seqValid || millis() - lastAcceptMs > TELEMETRY_LINK_TIMEOUT_MS))
  {
    encodersSetTelemetry(0);
    Serial.println("Telemetry off: dongle gone.");
    return;
  }

  while (paired && encodersTelemetryPending() >= TELEMETRY_SAMPLES_PER_PACKET)
  {
    TelemetryPacket pkt = {};
    pkt.type = PKT_TELEMETRY;
    pkt.version = PROTOCOL_VERSION;
    pkt.seq = seq++;
    pkt.filter = (uint8_t)config.filter;
    while (pkt.count < TELEMETRY_SAMPLES_PER_PACKET && encodersPopTelemetry(pkt.samples[pkt.count]))
    {
      pkt.count++;
    }
    packetSeal(pkt);
    esp_now_send(dongleMac, (const uint8_t *)&pkt, sizeof(pkt));
  }
}

void sendStatus()
{
  static uint32_t lastSentMs = 0;
  if (!paired || millis() - lastSentMs < STATUS_INTERVAL_MS)
  {
    return;
  }
  lastSentMs = millis();

  WheelReading left, right;
  Odometry odom;
  encodersRead(left, right, odom);
  uint8_t filter = (uint8_t)config.filter < FILTER_COUNT ? (uint8_t)config.filter : FILTER_PLL;

  StatusPacket status = {};
  status.type = PKT_STATUS;
  status.version = PROTOCOL_VERSION;
  status.lastSeq = lastSeq;
  status.flags = (driveIsActive() ? STATUS_FLAG_DRIVING : 0) |
                 (left.ok ? STATUS_FLAG_ENC_LEFT : 0) |
                 (right.ok ? STATUS_FLAG_ENC_RIGHT : 0);
  status.x = odom.x;
  status.y = odom.y;
  status.heading = odom.heading;
  status.v = odom.v;
  status.w = odom.w;
  status.speedLeft = left.speed[filter];
  status.speedRight = right.speed[filter];
  status.distLeft = odom.distLeft;
  status.distRight = odom.distRight;
  status.mode = driveMode();
  status.fault = driveFault();
  packetSeal(status);
  esp_now_send(dongleMac, (const uint8_t *)&status, sizeof(status));
}

void setupEspNow()
{
  if (!espnowRadioBegin())
  {
    Serial.println("radio / ESP-NOW init failed - rebooting.");
    delay(1000);
    ESP.restart();
  }
  esp_now_register_recv_cb(onEspNowRecv);

  if (paired)
  {
    addPeer(dongleMac);
  }
}

void loopShow()
{
  ControlPacket pkt;
  bool haveControl = false;
  uint8_t pairMac[6];
  bool havePair = false;

  portENTER_CRITICAL(&rxMux);
  if (rxControlPending)
  {
    pkt = rxControl;
    rxControlPending = false;
    haveControl = true;
  }
  if (rxPairPending)
  {
    memcpy(pairMac, rxPairMac, 6);
    rxPairPending = false;
    havePair = true;
  }
  bool haveSetup = rxSetupPending;
  TextRequest textReq;
  bool haveText = rxTextPending;
  if (haveText)
  {
    textReq = rxText;
    rxTextPending = false;
  }
  portEXIT_CRITICAL(&rxMux);

  if (haveSetup)
  {
    Serial.println("Dongle requested setup mode.");
    rebootInto(true); // stops the motors first
  }

  if (haveControl)
  {
    handleControl(pkt);
  }
  if (havePair)
  {
    handlePairRequest(pairMac);
  }
  if (haveText)
  {
    handleTextRequest(textReq);
  }

  driveUpdate();
  sendStatus();
  sendTelemetry();

  if (driveIsActive())
  {
    digitalWrite(LED_PIN, HIGH);
  }
  else if (linkFresh())
  {
    digitalWrite(LED_PIN, (millis() / 100) % 2);
  }
  else
  {
    digitalWrite(LED_PIN, LOW);
  }
}

// --- Maintenance mode: own AP, web page, OTA --------------------------------
//
// Besides its own AP, maintenance mode joins a saved WiFi network (entered on
// the web page), so a laptop can flash it over its normal network while
// keeping internet. Show mode never joins a network: a router dictates the
// radio channel and the long-range mode can't talk to it.

String homeSsid;    // saved network, empty = none
String homePass;
bool homeWifiChangeRequested = false;

void loadHomeWifi()
{
  prefs.begin("wheelchair", true);
  homeSsid = prefs.getString("wifi_ssid", "");
  homePass = prefs.getString("wifi_pass", "");
  prefs.end();
}

void saveHomeWifi(const String &ssid, const String &pass)
{
  prefs.begin("wheelchair", false);
  prefs.putString("wifi_ssid", ssid);
  prefs.putString("wifi_pass", pass);
  prefs.end();
  homeSsid = ssid;
  homePass = pass;
}

void connectHomeWifi()
{
  WiFi.disconnect();
  if (homeSsid.length() > 0)
  {
    Serial.println("Joining WiFi \"" + homeSsid + "\"...");
    WiFi.begin(homeSsid.c_str(), homePass.c_str());
  }
}

String htmlEscape(const String &text)
{
  String out;
  for (char c : text)
  {
    switch (c)
    {
    case '&':
      out += "&amp;";
      break;
    case '<':
      out += "&lt;";
      break;
    case '>':
      out += "&gt;";
      break;
    case '"':
      out += "&quot;";
      break;
    default:
      out += c;
    }
  }
  return out;
}

String homeWifiSection()
{
  String state;
  if (homeSsid.length() == 0)
  {
    state = "none saved";
  }
  else if (WiFi.status() == WL_CONNECTED)
  {
    state = "connected to \"" + htmlEscape(homeSsid) + "\", IP " + WiFi.localIP().toString() +
            " (on that network: http://" + String(HOSTNAME) + ".local/ or http://" + WiFi.localIP().toString() + "/)";
  }
  else
  {
    state = "<b>not connected</b> to \"" + htmlEscape(homeSsid) + "\" (still trying)";
  }
  return "<h2>WiFi network (maintenance mode only)</h2>"
         "<p>Network: " + state + "</p>"
         "<form action=\"/wifi\" method=\"POST\">"
         "Name: <input name=\"ssid\" value=\"" + htmlEscape(homeSsid) + "\"> "
         "Password: <input name=\"pass\" type=\"password\"> "
         "<button type=\"submit\">Save &amp; connect</button></form>"
         "<form action=\"/wififorget\" method=\"POST\">"
         "<button type=\"submit\">Forget network</button></form>"
         "<p><small>Joining a network can move this setup WiFi to another channel; "
         "if the page stops responding, reconnect.</small></p>";
}

String maintenancePage()
{
  String dongle;
  if (paired)
  {
    dongle = macToString(dongleMac);
  }
  else
  {
    dongle = "<b>not paired</b>";
  }

  String settings = "<h2>Settings</h2><table>";
  for (uint8_t i = 0; i < configCount(); i++)
  {
    settings += String("<tr><td>") + configKey(i) + "</td><td>"
                "<form action=\"/config\" method=\"POST\" style=\"margin:0\">"
                "<input type=\"hidden\" name=\"key\" value=\"" + configKey(i) + "\">"
                "<input name=\"value\" size=\"8\" value=\"" + String(configValue(i), 4) + "\"> "
                "<button type=\"submit\">Save</button></form></td><td><small>" + configHelp(i) +
                "</small></td></tr>";
  }
  settings += "</table>";

  return "<html><head><meta name=\"viewport\" content=\"width=device-width\"></head><body>"
         "<h1>Wheelchair - maintenance</h1>"
         "<p>Motors are locked in this mode.</p>"
         "<p>Firmware built: " BUILD_INFO "</p>"
         "<p>Chair MAC: " + ownMac() + "<br>"
         "Paired dongle: " + dongle + "</p>"
         "<p>Encoders: " + encodersDescribe() + "</p>" + homeWifiSection() + settings +
         "<form action=\"/pair\" method=\"POST\">"
         "Set dongle MAC: <input name=\"mac\" placeholder=\"AA:BB:CC:DD:EE:FF\"> "
         "<button type=\"submit\">Save</button></form>"
         "<form action=\"/forget\" method=\"POST\">"
         "<button type=\"submit\">Forget paired dongle</button></form>"
         "<p><a href=\"/update\">Firmware update (OTA)</a></p>"
         "<form action=\"/reboot\" method=\"POST\">"
         "<button type=\"submit\">Reboot into show mode</button></form>"
         "</body></html>";
}

void setupMaintenance()
{
  WiFi.persistent(false); // credentials live in our own NVS keys
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(MAINT_AP_SSID, MAINT_AP_PASSWORD, ESPNOW_CHANNEL);
  WiFi.setHostname(HOSTNAME);
  WiFi.setSleep(false);
  loadHomeWifi();
  connectHomeWifi();

  server.on("/wifi", HTTP_POST, [](AsyncWebServerRequest *request)
            {
    if (!request->hasParam("ssid", true) || !request->hasParam("pass", true))
    {
      request->send(400, "text/plain", "Missing network name or password.");
      return;
    }
    String ssid = request->getParam("ssid", true)->value();
    ssid.trim();
    String pass = request->getParam("pass", true)->value();
    if (ssid.length() == 0 || ssid.length() > 32 || pass.length() > 63)
    {
      request->send(400, "text/plain", "Invalid network name or password.");
      return;
    }
    saveHomeWifi(ssid, pass);
    homeWifiChangeRequested = true;
    request->redirect("/"); });

  server.on("/wififorget", HTTP_POST, [](AsyncWebServerRequest *request)
            {
    saveHomeWifi("", "");
    homeWifiChangeRequested = true;
    request->redirect("/"); });

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request)
            { request->send(200, "text/html", maintenancePage()); });

  server.on("/pair", HTTP_POST, [](AsyncWebServerRequest *request)
            {
    uint8_t mac[6];
    if (!request->hasParam("mac", true) || !parseMac(request->getParam("mac", true)->value(), mac))
    {
      request->send(400, "text/plain", "Invalid MAC. Use the format AA:BB:CC:DD:EE:FF.");
      return;
    }
    savePairing(mac);
    request->redirect("/"); });

  server.on("/config", HTTP_POST, [](AsyncWebServerRequest *request)
            {
    if (!request->hasParam("key", true) || !request->hasParam("value", true))
    {
      request->send(400, "text/plain", "Missing key or value.");
      return;
    }
    String key = request->getParam("key", true)->value();
    String text = request->getParam("value", true)->value();
    char *end;
    float value = strtof(text.c_str(), &end);
    if (end == text.c_str() || *end != '\0' || configSet(key.c_str(), value) != CFG_OK)
    {
      request->send(400, "text/plain", "Invalid value for " + key + ".");
      return;
    }
    request->redirect("/"); });

  server.on("/forget", HTTP_POST, [](AsyncWebServerRequest *request)
            {
    forgetPairing();
    request->redirect("/"); });

  server.on("/reboot", HTTP_POST, [](AsyncWebServerRequest *request)
            {
    request->send(200, "text/plain", "Rebooting into show mode...");
    rebootRequested = true; });

  // Captive portal: answer every DNS lookup with our own address and send any
  // unknown URL to the setup page, so phones/laptops open it automatically
  // after joining the AP.
  dnsServer.start(53, "*", WiFi.softAPIP());
  // (Visitors from the saved network get redirected to the address they used.)
  server.onNotFound([](AsyncWebServerRequest *request)
                    { request->redirect("http://" + request->client()->localIP().toString() + "/"); });

  ElegantOTA.begin(&server);
  server.begin();

  ArduinoOTA.setHostname(HOSTNAME);
  // The upload blocks loop(); make sure nothing is running.
  ArduinoOTA.onStart([]()
                     {
    driveStop();
    beep(0); });
  ArduinoOTA.begin(); // also starts mDNS, so the chair is HOSTNAME.local
  MDNS.addService("http", "tcp", 80);

  Serial.print("Maintenance AP \"");
  Serial.print(MAINT_AP_SSID);
  Serial.print("\" up, web page at http://");
  Serial.print(HOSTNAME);
  Serial.print(".local/ or http://");
  Serial.println(WiFi.softAPIP());
}

void loopMaintenance()
{
  dnsServer.processNextRequest();
  ArduinoOTA.handle();
  ElegantOTA.loop();
  driveUpdate(); // never fed in this mode, so it only keeps the buzzer going
  digitalWrite(LED_PIN, (millis() / 500) % 2);

  if (homeWifiChangeRequested)
  {
    homeWifiChangeRequested = false;
    connectHomeWifi();
  }
  static bool wasConnected = false;
  bool connected = WiFi.status() == WL_CONNECTED;
  if (connected != wasConnected)
  {
    wasConnected = connected;
    if (connected)
    {
      Serial.println("Joined WiFi \"" + homeSsid + "\": http://" + String(HOSTNAME) + ".local/ or http://" +
                     WiFi.localIP().toString() + "/, OTA: pio run -e receiver_ota_wifi -t upload");
      beep(MAINTENANCE_BEEP_MS);
    }
    else
    {
      Serial.println("Left WiFi \"" + homeSsid + "\".");
    }
  }

  if (rebootRequested)
  {
    delay(200); // let the HTTP response go out
    rebootInto(false);
  }
}

// ---------------------------------------------------------------------------

void setup()
{
  driveBegin(); // motor pins low before anything else

  maintenanceMode = bootIntoMaintenance == MAINTENANCE_MAGIC;
  bootIntoMaintenance = 0; // next reset goes back to show mode

  Serial.begin(115200);
  delay(1000); // let the USB-serial bridge / monitor catch up before we print
  Serial.println("\nBooting...");
  Serial.println("Firmware built: " BUILD_INFO);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(PIN_BOOT_BTN, INPUT_PULLUP);

  configBegin();
  encodersBegin();
  Serial.println("Encoders: " + encodersDescribe());

  loadPairing();
  Serial.println("Chair MAC:     " + ownMac());
  Serial.println("Paired dongle: " + (paired ? macToString(dongleMac) : String("none")));

  if (maintenanceMode)
  {
    Serial.println("MAINTENANCE mode - motors locked.");
    beep(MAINTENANCE_BEEP_MS);
    setupMaintenance();
  }
  else
  {
    Serial.println("SHOW mode - ESP-NOW on channel " + String(ESPNOW_CHANNEL) +
                   ". Pairing accepted for the first 30 s.");
    setupEspNow();
  }
}

void loop()
{
  checkModeButton();
  readUsbSerial();
  if (maintenanceMode)
  {
    loopMaintenance();
  }
  else
  {
    loopShow();
  }
}
