#pragma once

// ---------------------------------------------------------------------------
// Shared radio protocol between the dongle (laptop side) and the receiver
// (wheelchair). SINGLE SOURCE OF TRUTH: both firmwares include this file, so
// any change here must be uploaded to BOTH boards. Bump PROTOCOL_VERSION when
// a packet layout changes; mismatched boards then ignore each other (= safe
// stop) instead of misreading fields.
//
// Transport-neutral on purpose: ControlPacket carries throttle/steering/
// "laptop live" which maps 1:1 onto e.g. CRSF channels if the transport ever
// changes to ExpressLRS.
// ---------------------------------------------------------------------------

#include <stdint.h>
#include <stddef.h>
#include <string.h>

static const uint8_t PROTOCOL_VERSION = 3;

// Changing this makes boards from another build refuse to pair with these.
static const uint32_t PAIR_KEY = 0x57484331; // "WHC1"

// Fixed WiFi channel for ESP-NOW. Both boards must use the same one. Pick a
// channel that is quiet in the venue if possible (1, 6, 11 are the usual).
static const uint8_t ESPNOW_CHANNEL = 1;

// --- Timing ----------------------------------------------------------------

// Dongle sends a ControlPacket this often (50 Hz).
static const uint32_t CONTROL_INTERVAL_MS = 20;

// Dongle: laptop counts as "live" if a valid serial command arrived within this
// window. Otherwise the dongle keeps sending, but with laptopLive = false.
static const uint32_t SERIAL_TIMEOUT_MS = 200;

// Receiver: motors stop if no valid ControlPacket arrived within this window.
static const uint32_t LINK_TIMEOUT_MS = 150;

// Receiver sends a StatusPacket back this often (it also carries odometry, so
// the laptop can react to the chair being pushed); the dongle shows the chair
// as disconnected if none arrived within DONGLE_STATUS_TIMEOUT_MS.
static const uint32_t STATUS_INTERVAL_MS = 50;
static const uint32_t DONGLE_STATUS_TIMEOUT_MS = 350;

// Receiver accepts pairing requests only during this window after power-on.
static const uint32_t PAIRING_WINDOW_MS = 30000;

// Dongle: how long it keeps broadcasting pairing requests.
static const uint32_t PAIRING_DURATION_MS = 15000;
static const uint32_t PAIRING_REQUEST_INTERVAL_MS = 200;

// --- Packets ---------------------------------------------------------------

enum PacketType : uint8_t
{
  PKT_CONTROL = 0xC1,      // dongle -> receiver, 50 Hz
  PKT_STATUS = 0x51,       // receiver -> dongle, 10 Hz
  PKT_PAIR_REQUEST = 0xA1, // dongle -> broadcast
  PKT_PAIR_ACK = 0xA2,     // receiver -> dongle
  PKT_SETUP_REQUEST = 0xA3, // dongle -> receiver: reboot into maintenance mode
  PKT_TEXT_REQUEST = 0xA4,  // dongle -> receiver: a serial line the dongle doesn't handle itself
  PKT_TEXT_REPLY = 0xA5,    // receiver -> dongle: reply lines, printed as-is
  PKT_TELEMETRY = 0x54,      // receiver -> dongle, only while telemetry is on
};

// ControlPacket.flags
static const uint8_t CTRL_FLAG_LAPTOP_LIVE = 0x01; // laptop heartbeat is fresh

// StatusPacket.flags
static const uint8_t STATUS_FLAG_DRIVING = 0x01;   // motors enabled right now
static const uint8_t STATUS_FLAG_ENC_LEFT = 0x02;  // left encoder healthy
static const uint8_t STATUS_FLAG_ENC_RIGHT = 0x04; // right encoder healthy

// StatusPacket.mode: what the chair's motors follow.
enum DriveMode : uint8_t
{
  MODE_POWER = 0,    // D: raw motor power, no encoders needed
  MODE_VELOCITY = 1, // V: closed-loop speed per wheel
};

// StatusPacket.fault: why velocity mode stopped the chair (latched until the next V / STOP / D).
enum DriveFault : uint8_t
{
  FAULT_NONE = 0,
  FAULT_ENCODER = 1,  // an encoder is unhealthy
  FAULT_TRACKING = 2, // a wheel can't keep up with its target (blocked, overloaded)
  FAULT_RUNAWAY = 3,  // a wheel moves against its target (wrong direction setting / wiring)
};
static const char *const DRIVE_FAULT_TEXT[] = {
    "none", "encoder fault", "wheel can't keep up (blocked?)", "wheel moving the wrong way"};

static const int16_t AXIS_MAX = 1000; // throttle/steering range -1000..1000

struct __attribute__((packed)) ControlPacket
{
  uint8_t type;     // PKT_CONTROL
  uint8_t version;  // PROTOCOL_VERSION
  uint16_t seq;     // increments every packet; stale/duplicate ones are dropped
  int16_t throttle; // -1000..1000
  int16_t steering; // -1000..1000
  uint8_t flags;    // CTRL_FLAG_*
  uint8_t beepId;   // receiver beeps when this changes (so a lost packet can't drop or repeat a beep)
  uint16_t beepMs;  // duration for the beep identified by beepId
  uint8_t driveId;  // increments on every D line: the chair switches to power mode when it changes
  uint16_t crc;     // CRC16 over all preceding bytes
};

struct __attribute__((packed)) StatusPacket
{
  uint8_t type;    // PKT_STATUS
  uint8_t version; // PROTOCOL_VERSION
  uint16_t lastSeq; // last accepted ControlPacket seq
  uint8_t flags;   // STATUS_FLAG_*
  // Odometry (since boot or the last ZERO). x = forward, y = right, as seen
  // from the chair's pose at zero; heading in degrees, clockwise positive.
  float x;          // m
  float y;          // m
  float heading;    // deg
  float v;          // m/s, forward speed (selected speed filter)
  float w;          // deg/s, turn rate, clockwise positive
  float speedLeft;  // m/s, wheel speed (selected speed filter)
  float speedRight; // m/s
  float distLeft;   // m since the last zero, forward = positive
  float distRight;  // m
  uint8_t mode;     // DriveMode
  uint8_t fault;    // DriveFault
  uint16_t crc;
};

struct __attribute__((packed)) PairPacket
{
  uint8_t type;    // PKT_PAIR_REQUEST, PKT_PAIR_ACK or PKT_SETUP_REQUEST
  uint8_t version; // PROTOCOL_VERSION
  uint32_t key;    // PAIR_KEY
  uint16_t crc;
};

// --- Settings and telemetry ------------------------------------------------

// Speed estimators on the chair, selectable with the "filter" setting. All of
// them are computed every sample; telemetry lets you compare them.
enum SpeedFilter : uint8_t
{
  FILTER_RAW = 0,    // count difference / dt
  FILTER_REF = 1,    // port of the adaptive notch + moving average in ref/Blink.ino
  FILTER_EMA = 2,    // first-order low-pass, time constant "ema_tau"
  FILTER_WINDOW = 3, // position difference over "window_s"
  FILTER_PLL = 4,    // tracking loop on position, bandwidth "pll_bw"
  FILTER_COUNT
};
static const char *const SPEED_FILTER_NAMES[FILTER_COUNT] = {"raw", "ref", "ema", "window", "pll"};

// --- Relayed text commands ---------------------------------------------------
//
// The dongle handles the safety-critical commands itself (D, H, B: the 50 Hz
// control stream and the laptop heartbeat) plus pairing. Any other serial line
// is relayed to the chair as text, so new chair commands need no dongle update.
//
// Reliable, exactly once: the dongle resends a request (same msgId) until all
// reply lines have arrived. The chair executes each msgId once; on a repeat it
// only resends the stored reply lines. Every command produces >= 1 reply line.
// Relayed lines never count as laptop heartbeat.

static const size_t TEXT_MAX = 100;          // incl. terminating zero
static const uint8_t TEXT_REPLY_MAX_LINES = 24;

struct __attribute__((packed)) TextRequest
{
  uint8_t type;    // PKT_TEXT_REQUEST
  uint8_t version; // PROTOCOL_VERSION
  uint16_t msgId;
  char text[TEXT_MAX];
  uint16_t crc;
};

struct __attribute__((packed)) TextReply
{
  uint8_t type;    // PKT_TEXT_REPLY
  uint8_t version; // PROTOCOL_VERSION
  uint16_t msgId;  // the request this answers
  uint8_t index;   // line `index` of `count`
  uint8_t count;
  char text[TEXT_MAX];
  uint16_t crc;
};

// One encoder sample. Counts are the raw encoder angle, unwrapped (4096 per
// encoder turn), not corrected for direction or gearing, so the analysis tool
// can recompute everything offline.
struct __attribute__((packed)) TelemetrySample
{
  uint32_t tUs;      // chair micros() when sampled
  int32_t countLeft;
  int32_t countRight;
  int16_t speedLeft;  // mm/s, selected filter, direction-corrected
  int16_t speedRight;
  int16_t outLeft;    // motor output applied right now, -1000..1000
  int16_t outRight;
  int16_t targetLeft; // mm/s, velocity mode wheel target (0 in power mode)
  int16_t targetRight;
  uint8_t flags;      // bit 0: left read OK, bit 1: right read OK
};

static const uint8_t TELEMETRY_SAMPLES_PER_PACKET = 9;

struct __attribute__((packed)) TelemetryPacket
{
  uint8_t type;    // PKT_TELEMETRY
  uint8_t version; // PROTOCOL_VERSION
  uint16_t seq;    // increments per packet, to detect lost packets
  uint8_t count;   // valid samples
  uint8_t filter;  // SpeedFilter used for speedLeft/speedRight
  TelemetrySample samples[TELEMETRY_SAMPLES_PER_PACKET];
  uint16_t crc;
};
static_assert(sizeof(TelemetryPacket) <= 250, "ESP-NOW payload limit");

// --- Helpers ---------------------------------------------------------------

// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
inline uint16_t crc16(const uint8_t *data, size_t len)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++)
  {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; b++)
    {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
  }
  return crc;
}

// Every packet struct ends in a uint16_t crc covering everything before it.
template <typename T>
inline void packetSeal(T &pkt)
{
  pkt.crc = crc16((const uint8_t *)&pkt, sizeof(T) - sizeof(pkt.crc));
}

// True if the raw bytes are a well-formed packet of type T with the given type
// byte, the current protocol version and a correct CRC. Copies it into out.
template <typename T>
inline bool packetParse(const uint8_t *data, int len, uint8_t type, T &out)
{
  if (len != (int)sizeof(T))
  {
    return false;
  }
  memcpy(&out, data, sizeof(T));
  return out.type == type && out.version == PROTOCOL_VERSION &&
         out.crc == crc16((const uint8_t *)&out, sizeof(T) - sizeof(out.crc));
}

// Wrap-safe "a is newer than b" for 16-bit sequence numbers.
inline bool seqIsNewer(uint16_t a, uint16_t b)
{
  return (int16_t)(a - b) > 0;
}
