#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <Preferences.h>
#include <TFT_eSPI.h>
#include <protocol.h>
#include <espnow_radio.h>
#include <build_info.h>

// ---------------------------------------------------------------------------
// LilyGO T-Dongle-S3: laptop (USB serial, text lines) -> ESP-NOW -> chair.
//
// Serial commands from the laptop, one per line ("\n", "\r\n" also fine).
// Fields may be separated by spaces or commas:
//   D <x> <y>                 drive, joystick order, floats -1..1: x = turn
//                             (positive = clockwise / right), y = forward.
//                             Also counts as heartbeat.
//   H                         heartbeat only, keeps the last D values
//   B <ms>                    beep the chair's buzzer (0..5000 ms)
//   PAIR                      start pairing (same as holding the button 1 s)
//   FORGET                    forget the paired chair
//   INFO                      print MACs and state
//   SETUP                     reboot the chair into maintenance (setup) mode
// Any other line is relayed to the chair, which executes it and answers with
// text lines that are printed as-is (e.g. SET, GET, ZERO, TELEM, HELP). So new
// chair commands need no dongle update. Relayed lines never count as heartbeat.
// The laptop must send D or H at least every SERIAL_TIMEOUT_MS (200 ms);
// otherwise the chair stops until they resume.
//
// Dongle -> laptop, every 250 ms and on change ("name value", space separated):
//   chair 0|1     chair is answering over ESP-NOW
//   laptop 0|1    laptop heartbeat is fresh
//   driving 0|1   chair reports motors enabled
//   enc 0|1       both wheel encoders healthy
//   mode power|velocity   what the motors follow: D (power) or V (speed control)
//   fault <n>     0 = none; otherwise velocity mode stopped the chair (plus an "error" line)
//   odom <x m> <y m> <heading deg>
//   vel <v m/s> <w deg/s>
//   wheels <left m/s> <right m/s>
//   dist <left m> <right m>   per wheel since the last ZERO
//   temp <C>      dongle chip temperature
// odom / vel / wheels / dist come every time the chair reports (20 Hz) while
// it is connected, so the laptop can react to motion, e.g. someone pushing it.
// plus "config <key> <value>", "tel ...", "info ..." and "error ..." lines.
// ---------------------------------------------------------------------------

static const uint8_t PIN_BUTTON = 0;          // BOOT button
static const uint8_t PIN_TFT_BACKLIGHT = 38;  // active low
static const uint8_t DISPLAY_ROTATION = 1;    // 3 flips it upside down

// Heat: the dongle is tiny and enclosed, and at full speed its chip reached
// ~100 C. The work here is trivial, so run the CPU at the lowest speed the
// radio allows and dim the backlight. Radio power is left untouched.
static const uint32_t CPU_FREQ_MHZ = 80;        // 240 = full speed; WiFi needs >= 80
static const uint8_t BACKLIGHT_BRIGHTNESS = 255; // 0..255
static const uint8_t BACKLIGHT_PWM_CHANNEL = 0;
static const uint32_t PAIR_HOLD_MS = 1000;
static const uint32_t DISPLAY_INTERVAL_MS = 100;
static const uint32_t STATUS_REPORT_INTERVAL_MS = 250;
static const uint32_t BEEP_MAX_MS = 5000;
static const uint8_t SETUP_REQUEST_COUNT = 10; // sent over 200 ms
static const size_t SERIAL_LINE_MAX = TEXT_MAX - 1;
static const size_t SERIAL_TX_BUFFER = 8192; // room for telemetry bursts

// Relayed lines are resent until all reply lines arrived.
static const uint32_t RELAY_RETRY_MS = 100;
static const uint8_t RELAY_MAX_TRIES = 10;
static const uint8_t RELAY_QUEUE_LEN = 16;

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ---------------------------------------------------------------------------

TFT_eSPI tft;
Preferences prefs;

// Shared between loop(), the sender task and the ESP-NOW receive callback
// (WiFi task); always accessed under stateMux.
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
float cmdThrottle = 0.0f;
float cmdSteering = 0.0f;
bool serialEver = false;
uint32_t lastSerialMs = 0;
uint8_t beepId = 0;
uint8_t driveId = 0; // increments on every D line (the chair switches to power mode)
uint16_t beepMs = 0;
uint8_t chairMac[6];
bool paired = false;
bool pairing = false;
bool statusEver = false;
uint32_t lastStatusMs = 0;
uint8_t statusFlags = 0;
uint8_t ackMac[6];
bool ackPending = false;
uint8_t setupRequestsLeft = 0; // SETUP command: packets still to send
StatusPacket lastStatus = {};  // latest status from the chair (odometry etc.)
uint32_t statusCount = 0;      // StatusPackets received, to print each one once

// Filled by the receive callback, drained by loop().
QueueHandle_t textReplyQueue;
QueueHandle_t telemetryQueue;

// Diagnostics (loop() only).
float chipTempC = 0.0f;         // internal temperature sensor, read once a second
uint32_t rejectedLines = 0;     // bad serial lines since the last valid one
uint32_t laptopDropouts = 0;    // times the laptop heartbeat was lost since boot
uint32_t longestSerialGapMs = 0; // longest time without a valid line since boot

uint32_t pairingUntilMs = 0; // loop() only

struct Snapshot
{
  bool chair;   // chair answered recently
  bool laptop;  // laptop heartbeat fresh
  bool driving; // chair says motors are enabled
  bool paired;
  bool pairing;
  float throttle;
  float steering;
  bool encoders; // chair reports both encoders healthy
  StatusPacket status;
  uint32_t statusCount;
};

Snapshot snapshot()
{
  Snapshot s;
  portENTER_CRITICAL(&stateMux);
  uint32_t now = millis();
  s.chair = paired && statusEver && now - lastStatusMs <= DONGLE_STATUS_TIMEOUT_MS;
  s.laptop = serialEver && now - lastSerialMs <= SERIAL_TIMEOUT_MS;
  s.driving = s.chair && (statusFlags & STATUS_FLAG_DRIVING);
  s.paired = paired;
  s.pairing = pairing;
  s.throttle = cmdThrottle;
  s.steering = cmdSteering;
  s.status = lastStatus;
  s.statusCount = statusCount;
  s.encoders = s.chair && (statusFlags & STATUS_FLAG_ENC_LEFT) && (statusFlags & STATUS_FLAG_ENC_RIGHT);
  portEXIT_CRITICAL(&stateMux);
  return s;
}

String macToString(const uint8_t *mac)
{
  char buf[18];
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(buf);
}

// Never blocks: if the laptop isn't reading the port, output is dropped
// rather than stalling the dongle.
void out(const String &line)
{
  if (Serial.availableForWrite() >= (int)line.length() + 1)
  {
    Serial.print(line);
    Serial.print('\n');
  }
}

// --- ESP-NOW ----------------------------------------------------------------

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

  if (data[0] == PKT_STATUS)
  {
    StatusPacket pkt;
    if (!packetParse(data, len, PKT_STATUS, pkt))
    {
      return;
    }
    portENTER_CRITICAL(&stateMux);
    if (paired && memcmp(mac, chairMac, 6) == 0)
    {
      lastStatusMs = millis();
      statusEver = true;
      statusFlags = pkt.flags;
      lastStatus = pkt;
      statusCount++;
    }
    portEXIT_CRITICAL(&stateMux);
  }
  else if (data[0] == PKT_TEXT_REPLY || data[0] == PKT_TELEMETRY)
  {
    portENTER_CRITICAL(&stateMux);
    bool fromChair = paired && memcmp(mac, chairMac, 6) == 0;
    portEXIT_CRITICAL(&stateMux);
    if (!fromChair)
    {
      return;
    }
    if (data[0] == PKT_TEXT_REPLY)
    {
      TextReply pkt;
      if (packetParse(data, len, PKT_TEXT_REPLY, pkt))
      {
        xQueueSend(textReplyQueue, &pkt, 0);
      }
    }
    else
    {
      TelemetryPacket pkt;
      if (packetParse(data, len, PKT_TELEMETRY, pkt))
      {
        xQueueSend(telemetryQueue, &pkt, 0);
      }
    }
  }
  else if (data[0] == PKT_PAIR_ACK)
  {
    PairPacket pkt;
    if (!packetParse(data, len, PKT_PAIR_ACK, pkt) || pkt.key != PAIR_KEY)
    {
      return;
    }
    portENTER_CRITICAL(&stateMux);
    if (pairing)
    {
      memcpy(ackMac, mac, 6);
      ackPending = true;
    }
    portEXIT_CRITICAL(&stateMux);
  }
}

// Runs at a fixed 50 Hz on its own task, so display drawing or serial work in
// loop() can't delay the control stream.
void senderTask(void * /*param*/)
{
  TickType_t lastWake = xTaskGetTickCount();
  uint16_t seq = 0;
  uint32_t lastPairRequestMs = 0;

  for (;;)
  {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(CONTROL_INTERVAL_MS));

    Snapshot s = snapshot();
    uint8_t mac[6];
    uint8_t bId;
    uint16_t bMs;
    uint8_t dId;
    portENTER_CRITICAL(&stateMux);
    memcpy(mac, chairMac, 6);
    bId = beepId;
    bMs = beepMs;
    dId = driveId;
    portEXIT_CRITICAL(&stateMux);

    if (s.pairing)
    {
      if (millis() - lastPairRequestMs >= PAIRING_REQUEST_INTERVAL_MS)
      {
        lastPairRequestMs = millis();
        PairPacket req = {};
        req.type = PKT_PAIR_REQUEST;
        req.version = PROTOCOL_VERSION;
        req.key = PAIR_KEY;
        packetSeal(req);
        esp_now_send(BROADCAST_MAC, (const uint8_t *)&req, sizeof(req));
      }
      continue;
    }

    if (!s.paired)
    {
      continue;
    }

    // Keep sending even when the laptop is silent: the chair then sees a live
    // radio link with laptopLive = false and zero speeds, and stands still.
    ControlPacket pkt = {};
    pkt.type = PKT_CONTROL;
    pkt.version = PROTOCOL_VERSION;
    pkt.seq = seq++;
    pkt.throttle = s.laptop ? (int16_t)lroundf(s.throttle * AXIS_MAX) : 0;
    pkt.steering = s.laptop ? (int16_t)lroundf(s.steering * AXIS_MAX) : 0;
    pkt.flags = s.laptop ? CTRL_FLAG_LAPTOP_LIVE : 0;
    pkt.beepId = bId;
    pkt.beepMs = bMs;
    pkt.driveId = dId;
    packetSeal(pkt);
    esp_now_send(mac, (const uint8_t *)&pkt, sizeof(pkt));

    // SETUP command: repeated a few times in case a packet gets lost.
    bool sendSetup = false;
    portENTER_CRITICAL(&stateMux);
    if (setupRequestsLeft > 0)
    {
      setupRequestsLeft--;
      sendSetup = true;
    }
    portEXIT_CRITICAL(&stateMux);
    if (sendSetup)
    {
      PairPacket req = {};
      req.type = PKT_SETUP_REQUEST;
      req.version = PROTOCOL_VERSION;
      req.key = PAIR_KEY;
      packetSeal(req);
      esp_now_send(mac, (const uint8_t *)&req, sizeof(req));
    }
  }
}

void setupEspNow()
{
  if (!espnowRadioBegin())
  {
    out("error radio / ESP-NOW init failed - rebooting");
    delay(1000);
    ESP.restart();
  }
  esp_now_register_recv_cb(onEspNowRecv);
  addPeer(BROADCAST_MAC);
}

// --- Pairing ------------------------------------------------------------------

void loadPairing()
{
  prefs.begin("dongle", true);
  paired = prefs.getBytes("chair", chairMac, 6) == 6;
  prefs.end();
  if (paired)
  {
    addPeer(chairMac);
  }
}

void startPairing()
{
  pairingUntilMs = millis() + PAIRING_DURATION_MS;
  portENTER_CRITICAL(&stateMux);
  pairing = true;
  ackPending = false;
  portEXIT_CRITICAL(&stateMux);
  out("info pairing - power-cycle the chair now (it accepts pairing for 30 s after power-on)");
}

void forgetPairing()
{
  prefs.begin("dongle", false);
  prefs.remove("chair");
  prefs.end();
  portENTER_CRITICAL(&stateMux);
  paired = false;
  statusEver = false;
  portEXIT_CRITICAL(&stateMux);
  out("info pairing forgotten");
}

void updatePairing()
{
  uint8_t mac[6];
  bool gotAck = false;
  portENTER_CRITICAL(&stateMux);
  if (ackPending)
  {
    memcpy(mac, ackMac, 6);
    ackPending = false;
    gotAck = true;
  }
  portEXIT_CRITICAL(&stateMux);

  if (gotAck)
  {
    prefs.begin("dongle", false);
    prefs.putBytes("chair", mac, 6);
    prefs.end();

    portENTER_CRITICAL(&stateMux);
    bool hadOther = paired && memcmp(chairMac, mac, 6) != 0;
    portEXIT_CRITICAL(&stateMux);
    if (hadOther)
    {
      esp_now_del_peer(chairMac);
    }
    addPeer(mac);

    portENTER_CRITICAL(&stateMux);
    memcpy(chairMac, mac, 6);
    paired = true;
    pairing = false;
    statusEver = false;
    portEXIT_CRITICAL(&stateMux);
    out("info paired with chair " + macToString(mac));
    return;
  }

  if (snapshot().pairing && (int32_t)(millis() - pairingUntilMs) >= 0)
  {
    portENTER_CRITICAL(&stateMux);
    pairing = false;
    portEXIT_CRITICAL(&stateMux);
    out("error pairing timed out - no chair answered");
  }
}

void checkPairButton()
{
  // Wait for a release first, so a press held through a reset doesn't count.
  static bool released = false;
  static uint32_t pressedSinceMs = 0;
  static bool handled = false;

  if (digitalRead(PIN_BUTTON) != LOW)
  {
    released = true;
    pressedSinceMs = 0;
    handled = false;
    return;
  }
  if (!released || handled)
  {
    return;
  }
  if (pressedSinceMs == 0)
  {
    pressedSinceMs = millis();
  }
  else if (millis() - pressedSinceMs >= PAIR_HOLD_MS)
  {
    handled = true;
    startPairing();
  }
}

// --- Relaying lines to the chair -----------------------------------------------

struct PendingLine
{
  TextRequest req;
  uint8_t tries;
  uint32_t lastSentMs;
  uint32_t gotMask; // reply lines already printed
};

PendingLine relayQueue[RELAY_QUEUE_LEN]; // loop() only
uint8_t relayHead = 0;
uint8_t relayLen = 0;
uint16_t nextMsgId = 0;

void relayLine(const char *line)
{
  if (relayLen >= RELAY_QUEUE_LEN)
  {
    out(String("error too many commands at once, dropped: ") + line);
    return;
  }
  PendingLine &p = relayQueue[(relayHead + relayLen) % RELAY_QUEUE_LEN];
  p = {};
  p.req.type = PKT_TEXT_REQUEST;
  p.req.version = PROTOCOL_VERSION;
  p.req.msgId = nextMsgId++;
  strlcpy(p.req.text, line, sizeof(p.req.text));
  packetSeal(p.req);
  relayLen++;
}

void relayPop()
{
  relayHead = (relayHead + 1) % RELAY_QUEUE_LEN;
  relayLen--;
}

// One line in flight at a time, so replies come out in command order.
void updateRelay()
{
  TextReply reply;
  while (xQueueReceive(textReplyQueue, &reply, 0) == pdTRUE)
  {
    if (relayLen == 0)
    {
      continue;
    }
    PendingLine &p = relayQueue[relayHead];
    if (reply.msgId != p.req.msgId || reply.index >= 32)
    {
      continue; // late reply to an older line
    }
    reply.text[TEXT_MAX - 1] = 0;
    uint32_t bit = 1UL << reply.index;
    if (!(p.gotMask & bit))
    {
      p.gotMask |= bit;
      out(reply.text);
    }
    uint8_t total = reply.count > 32 ? 32 : reply.count;
    uint32_t full = total >= 32 ? 0xFFFFFFFF : (1UL << total) - 1;
    if ((p.gotMask & full) == full)
    {
      relayPop();
    }
  }

  if (relayLen == 0)
  {
    return;
  }
  PendingLine &p = relayQueue[relayHead];
  if (p.tries > 0 && millis() - p.lastSentMs < RELAY_RETRY_MS)
  {
    return;
  }
  if (p.tries >= RELAY_MAX_TRIES)
  {
    out(String("error chair did not answer: ") + p.req.text);
    relayPop();
    return;
  }
  portENTER_CRITICAL(&stateMux);
  bool isPaired = paired;
  uint8_t mac[6];
  memcpy(mac, chairMac, 6);
  portEXIT_CRITICAL(&stateMux);
  if (!isPaired)
  {
    out(String("error not paired, can't send: ") + p.req.text);
    relayPop();
    return;
  }
  p.tries++;
  p.lastSentMs = millis();
  esp_now_send(mac, (const uint8_t *)&p.req, sizeof(p.req));
}

// "tel <packet seq> <t us> <count L> <count R> <speed L mm/s> <speed R mm/s> <out L> <out R> <flags>
//      <target L mm/s> <target R mm/s>"
void printTelemetry()
{
  TelemetryPacket pkt;
  while (xQueueReceive(telemetryQueue, &pkt, 0) == pdTRUE)
  {
    for (uint8_t i = 0; i < pkt.count && i < TELEMETRY_SAMPLES_PER_PACKET; i++)
    {
      const TelemetrySample &t = pkt.samples[i];
      char line[112];
      snprintf(line, sizeof(line), "tel %u %lu %ld %ld %d %d %d %d %u %d %d", pkt.seq, (unsigned long)t.tUs,
               (long)t.countLeft, (long)t.countRight, t.speedLeft, t.speedRight, t.outLeft, t.outRight, t.flags,
               t.targetLeft, t.targetRight);
      out(line);
    }
  }
}

// --- Serial commands ----------------------------------------------------------

String ownMac()
{
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  return macToString(mac);
}

const char *resetReasonText()
{
  switch (esp_reset_reason())
  {
  case ESP_RST_POWERON:
    return "power-on";
  case ESP_RST_SW:
    return "software restart";
  case ESP_RST_PANIC:
    return "crash";
  case ESP_RST_INT_WDT:
  case ESP_RST_TASK_WDT:
  case ESP_RST_WDT:
    return "watchdog";
  case ESP_RST_BROWNOUT:
    return "brownout (supply voltage dipped)";
  default:
    return "other";
  }
}

void printInfo()
{
  Snapshot s = snapshot();
  out("info firmware built " BUILD_INFO);
  out("info dongle MAC " + ownMac());
  portENTER_CRITICAL(&stateMux);
  String chair = paired ? macToString(chairMac) : String("none");
  portEXIT_CRITICAL(&stateMux);
  out("info paired chair " + chair);
  out("info protocol v" + String(PROTOCOL_VERSION) + ", channel " + String(ESPNOW_CHANNEL));
  out(String("info chair ") + (s.chair ? "connected" : "disconnected") +
      ", laptop " + (s.laptop ? "live" : "no signal"));
  // A restart shows up as a small uptime and a reset reason other than power-on.
  out("info uptime " + String(millis() / 1000) + " s, last reset: " + resetReasonText());
  out("info chip temperature " + String(chipTempC, 1) + " C");
  out("info laptop heartbeat lost " + String(laptopDropouts) + "x since boot, longest gap " +
      String(longestSerialGapMs) + " ms");
}

// Accepts a float in -1..1 (a hair of slack for rounding, then clamped).
bool parseAxis(const char *text, float &value)
{
  char *end;
  float v = strtof(text, &end);
  if (end == text || *end != '\0' || !isfinite(v) || fabsf(v) > 1.001f)
  {
    return false;
  }
  value = constrain(v, -1.0f, 1.0f);
  return true;
}

void markSerialAlive()
{
  uint32_t now = millis();
  portENTER_CRITICAL(&stateMux);
  bool hadBefore = serialEver;
  uint32_t gap = now - lastSerialMs;
  lastSerialMs = now;
  serialEver = true;
  portEXIT_CRITICAL(&stateMux);

  // Diagnostics: say what the dropout looked like, once it is over.
  if (hadBefore)
  {
    if (gap > longestSerialGapMs)
    {
      longestSerialGapMs = gap;
    }
    if (gap > SERIAL_TIMEOUT_MS)
    {
      laptopDropouts++;
      out("info laptop heartbeat was lost: " + String(gap) + " ms without a valid line, " +
          String(rejectedLines) + " rejected line(s) in that time, chip " + String(chipTempC, 1) + " C");
    }
  }
  rejectedLines = 0;
}

void handleLine(char *line)
{
  char original[SERIAL_LINE_MAX + 1];
  strlcpy(original, line, sizeof(original));

  char *tokens[4];
  int count = 0;
  for (char *tok = strtok(line, " ,\t"); tok != nullptr; tok = strtok(nullptr, " ,\t"))
  {
    if (count < 4)
    {
      tokens[count] = tok;
    }
    count++;
  }
  if (count == 0)
  {
    return;
  }
  const char *cmd = tokens[0];

  if (strcasecmp(cmd, "D") == 0 && count == 3)
  {
    // Joystick order: first x (turn), then y (forward).
    float throttle, steering;
    if (parseAxis(tokens[1], steering) && parseAxis(tokens[2], throttle))
    {
      portENTER_CRITICAL(&stateMux);
      cmdThrottle = throttle;
      cmdSteering = steering;
      driveId++;
      portEXIT_CRITICAL(&stateMux);
      markSerialAlive();
      return;
    }
  }
  else if (strcasecmp(cmd, "H") == 0 && count == 1)
  {
    markSerialAlive();
    return;
  }
  else if (strcasecmp(cmd, "B") == 0 && count == 2)
  {
    char *end;
    long ms = strtol(tokens[1], &end, 10);
    if (end != tokens[1] && *end == '\0' && ms >= 0 && ms <= (long)BEEP_MAX_MS)
    {
      portENTER_CRITICAL(&stateMux);
      beepId++;
      beepMs = ms;
      portEXIT_CRITICAL(&stateMux);
      return;
    }
  }
  else if (strcasecmp(cmd, "PAIR") == 0 && count == 1)
  {
    startPairing();
    return;
  }
  else if (strcasecmp(cmd, "FORGET") == 0 && count == 1)
  {
    forgetPairing();
    return;
  }
  else if (strcasecmp(cmd, "INFO") == 0 && count == 1)
  {
    printInfo();
    return;
  }
  else if (strcasecmp(cmd, "SETUP") == 0 && count == 1)
  {
    Snapshot s = snapshot();
    if (!s.chair)
    {
      out("error SETUP: chair is not connected");
      return;
    }
    portENTER_CRITICAL(&stateMux);
    setupRequestsLeft = SETUP_REQUEST_COUNT;
    portEXIT_CRITICAL(&stateMux);
    out("info asked the chair to enter setup mode (motors locked, WiFi \"wheelchair-setup\")");
    return;
  }

  // Not one of ours: let the chair handle it (never counts as heartbeat).
  static const char *const LOCAL[] = {"D", "H", "B", "PAIR", "FORGET", "INFO", "SETUP"};
  bool local = false;
  for (const char *name : LOCAL)
  {
    local |= strcasecmp(cmd, name) == 0;
  }
  if (!local)
  {
    relayLine(original);
    return;
  }

  // A malformed local command is ignored entirely and does NOT count as heartbeat.
  rejectedLines++;
  out(String("error bad command: ") + original);
}

void readSerial()
{
  static char buf[SERIAL_LINE_MAX + 1];
  static size_t len = 0;
  static bool overflow = false;

  while (Serial.available() > 0)
  {
    char c = Serial.read();
    if (c == '\n' || c == '\r')
    {
      if (overflow)
      {
        rejectedLines++;
        out("error line too long");
      }
      else if (len > 0)
      {
        buf[len] = '\0';
        handleLine(buf);
      }
      len = 0;
      overflow = false;
    }
    else if (len < SERIAL_LINE_MAX)
    {
      buf[len++] = c;
    }
    else
    {
      overflow = true;
    }
  }
}

void reportStatus()
{
  static uint32_t lastReportMs = 0;
  static Snapshot last = {};
  static bool first = true;

  static uint32_t lastMotionCount = 0;

  Snapshot s = snapshot();

  // Motion: every new status packet from the chair.
  if (s.chair && s.statusCount != lastMotionCount)
  {
    lastMotionCount = s.statusCount;
    const StatusPacket &st = s.status;
    out("odom " + String(st.x, 3) + " " + String(st.y, 3) + " " + String(st.heading, 1));
    out("vel " + String(st.v, 3) + " " + String(st.w, 1));
    out("wheels " + String(st.speedLeft, 3) + " " + String(st.speedRight, 3));
    out("dist " + String(st.distLeft, 3) + " " + String(st.distRight, 3));
  }

  // The chair stops silently when the laptop heartbeat drops; say so here.
  // (Goes out at once in case the laptop is still listening; the "info" line
  // with the length of the gap follows when lines arrive again.)
  if (!first && last.laptop && !s.laptop)
  {
    out("error laptop heartbeat lost: no valid D/H line for " + String(SERIAL_TIMEOUT_MS) +
        " ms, chair stopped");
  }

  // Velocity mode stopped the chair: say why (once, when it happens).
  uint8_t faultNow = s.chair ? s.status.fault : 0;
  uint8_t faultBefore = last.chair ? last.status.fault : 0;
  if (!first && faultNow != faultBefore && faultNow != FAULT_NONE && faultNow <= FAULT_RUNAWAY)
  {
    out(String("error chair stopped: ") + DRIVE_FAULT_TEXT[faultNow] + " (send STOP or V 0 0 to re-arm, or use D)");
  }

  bool changed = first || s.chair != last.chair || s.laptop != last.laptop || s.driving != last.driving ||
                 s.encoders != last.encoders || s.status.mode != last.status.mode || faultNow != faultBefore;
  if (!changed && millis() - lastReportMs < STATUS_REPORT_INTERVAL_MS)
  {
    return;
  }
  first = false;
  last = s;
  lastReportMs = millis();
  out(String("chair ") + (s.chair ? 1 : 0));
  out(String("laptop ") + (s.laptop ? 1 : 0));
  out(String("driving ") + (s.driving ? 1 : 0));
  out(String("enc ") + (s.encoders ? 1 : 0));
  if (s.chair)
  {
    out(String("mode ") + (s.status.mode == MODE_VELOCITY ? "velocity" : "power"));
    out(String("fault ") + faultNow);
  }
  out("temp " + String(chipTempC, 1));
}

void updateTemperature()
{
  static uint32_t lastReadMs = 0;
  if (lastReadMs != 0 && millis() - lastReadMs < 1000)
  {
    return;
  }
  lastReadMs = millis();
  chipTempC = temperatureRead();
}

// --- Display (160 x 80) -------------------------------------------------------

void drawRow(int y, const char *label, const String &value, uint16_t color)
{
  tft.fillRect(0, y, tft.width(), 18, TFT_BLACK);
  tft.setTextFont(2);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawString(label, 2, y);
  tft.setTextColor(color, TFT_BLACK);
  tft.drawString(value, 56, y);
}

void updateDisplay()
{
  static uint32_t lastDrawMs = 0;
  static String lastRows[4];
  static bool first = true;

  if (millis() - lastDrawMs < DISPLAY_INTERVAL_MS)
  {
    return;
  }
  lastDrawMs = millis();
  Snapshot s = snapshot();

  String rows[4];
  uint16_t colors[3];

  rows[0] = s.chair ? "connected" : "disconnected";
  colors[0] = s.chair ? TFT_GREEN : TFT_RED;

  rows[1] = s.laptop ? "live" : "no signal";
  colors[1] = s.laptop ? TFT_GREEN : TFT_RED;

  if (s.pairing)
  {
    rows[2] = "PAIRING...";
    colors[2] = TFT_CYAN;
  }
  else if (!s.paired)
  {
    rows[2] = "not paired";
    colors[2] = TFT_RED;
  }
  else if (s.chair && s.status.fault != FAULT_NONE)
  {
    rows[2] = "FAULT";
    colors[2] = TFT_RED;
  }
  else if (s.driving)
  {
    rows[2] = s.status.mode == MODE_VELOCITY ? "DRIVING (V)" : "DRIVING";
    colors[2] = TFT_GREEN;
  }
  else
  {
    rows[2] = "stopped";
    colors[2] = TFT_ORANGE;
  }

  if (s.pairing)
  {
    rows[3] = "power-cycle the chair";
  }
  else if (!s.paired)
  {
    rows[3] = "hold button 1s to pair";
  }
  else if (s.laptop)
  {
    char buf[32];
    snprintf(buf, sizeof(buf), "X %+.2f  Y %+.2f  %.0fC", s.steering, s.throttle, chipTempC);
    rows[3] = buf;
  }
  else
  {
    char buf[32];
    snprintf(buf, sizeof(buf), "X --    Y --    %.0fC", chipTempC);
    rows[3] = buf;
  }

  static const char *labels[3] = {"Chair", "Laptop", "Motors"};
  for (int i = 0; i < 3; i++)
  {
    if (first || rows[i] != lastRows[i])
    {
      drawRow(2 + i * 19, labels[i], rows[i], colors[i]);
      lastRows[i] = rows[i];
    }
  }
  if (first || rows[3] != lastRows[3])
  {
    tft.fillRect(0, 62, tft.width(), 18, TFT_BLACK);
    tft.setTextFont(1);
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawString(rows[3], 2, 66);
    lastRows[3] = rows[3];
  }
  first = false;
}

// ---------------------------------------------------------------------------

void setup()
{
  setCpuFrequencyMhz(CPU_FREQ_MHZ);

  Serial.setTxBufferSize(SERIAL_TX_BUFFER);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0); // never block when the laptop isn't reading

  textReplyQueue = xQueueCreate(TEXT_REPLY_MAX_LINES + 8, sizeof(TextReply));
  telemetryQueue = xQueueCreate(8, sizeof(TelemetryPacket));
  nextMsgId = esp_random(); // so a rebooted dongle doesn't reuse the chair's last msgId

  pinMode(PIN_BUTTON, INPUT_PULLUP);

  tft.init();
  tft.setRotation(DISPLAY_ROTATION);
  tft.fillScreen(TFT_BLACK);
  // Backlight is active low, so the PWM duty is inverted.
  ledcSetup(BACKLIGHT_PWM_CHANNEL, 5000, 8);
  ledcAttachPin(PIN_TFT_BACKLIGHT, BACKLIGHT_PWM_CHANNEL);
  ledcWrite(BACKLIGHT_PWM_CHANNEL, 255 - BACKLIGHT_BRIGHTNESS);

  setupEspNow();
  loadPairing();

  // Above loop() (priority 1) so the 50 Hz stream stays steady.
  xTaskCreatePinnedToCore(senderTask, "sender", 4096, nullptr, 2, nullptr, ARDUINO_RUNNING_CORE);

  printInfo();
}

void loop()
{
  readSerial();
  updateTemperature();
  checkPairButton();
  updatePairing();
  updateRelay();
  printTelemetry();
  reportStatus();
  updateDisplay();
  delay(1);
}
