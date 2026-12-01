#pragma once

// Chair settings, stored in flash (NVS). Change them from the laptop with
// "SET <key> <value>" (via the dongle) or on the maintenance web page.
// Defaults below apply until a value has been set once.

#include <Arduino.h>
#include <protocol.h>

enum ConfigResult : uint8_t
{
  CFG_OK = 0,
  CFG_UNKNOWN_KEY = 1,
  CFG_OUT_OF_RANGE = 2,
};

struct Config
{
  float wheelD;   // wheel diameter, m
  float encRatio; // encoder turns per wheel turn
  float track;    // distance between the two drive wheels' floor contact points, m
  float encDirL;  // +1 or -1: makes forward wheel motion count positive
  float encDirR;
  float filter;   // SpeedFilter used for wheel speeds, odometry speed and status
  float emaTau;   // "ema" filter time constant, s
  float windowS;  // "window" filter length, s
  float pllBw;    // "pll" filter bandwidth, Hz

  // Velocity mode (V): per wheel, output = feedforward + kv * speed error
  // + kx * position error + ki * integral of position error.
  float ffKvL;    // feedforward: power per m/s, left wheel
  float ffKvR;
  float ffKsL;    // feedforward: power to overcome friction, left wheel
  float ffKsR;
  float kv;       // power per m/s of speed error
  float kx;       // power per m of position error
  float ki;       // power per m*s of position error
  float maxErr;   // a wheel this far behind its target (m) for 1 s = fault
};

// Read by the encoder task, written by loop(). Single floats, so a reader sees
// either the old or the new value, never a torn one.
extern Config config;

void configBegin();      // load from flash
uint8_t configCount();   // number of settings
const char *configKey(uint8_t index);
float configValue(uint8_t index);
int configFind(const char *key); // index, or -1

// Validates, stores in RAM and flash. Returns CFG_OK, CFG_UNKNOWN_KEY or CFG_OUT_OF_RANGE.
ConfigResult configSet(const char *key, float value);

// Human-readable range, e.g. "0.05 .. 2" (for the maintenance page).
String configHelp(uint8_t index);
