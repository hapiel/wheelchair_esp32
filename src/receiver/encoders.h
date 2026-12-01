#pragma once

// Wheel encoders: 2x AS5600 magnetic angle sensors behind a TCA9548A I2C
// multiplexer, sampled at 200 Hz on their own task.
//
// Position comes straight from the raw angle, unwrapped (counting the
// 360 -> 0 wraps): exact, no filter, no drift. Only speed is filtered; all
// estimators in SpeedFilter run in parallel so they can be compared, and the
// "filter" setting picks the one used for odometry speed and status.

#include <Arduino.h>
#include <protocol.h>

struct WheelReading
{
  int32_t count;              // raw encoder counts, unwrapped (4096 per encoder turn)
  float distance;             // m since boot, direction-corrected (forward = positive)
  float speed[FILTER_COUNT];  // m/s per estimator, direction-corrected
  bool ok;                    // recent good reads and magnet detected
  uint8_t magnet;             // AS5600 STATUS: 0x20 detected, 0x10 too weak, 0x08 too strong
  uint32_t errors;            // failed or implausible reads since boot
};

struct Odometry
{
  float x;       // m, forward at the last zero
  float y;       // m, right at the last zero
  float heading; // deg, clockwise positive, not wrapped (10 turns = 3600)
  float v;       // m/s (selected filter)
  float w;       // deg/s, clockwise positive (selected filter)
  float distLeft;  // m per wheel since the last zero, forward = positive
  float distRight;
};

void encodersBegin(); // starts I2C and the sampling task
void encodersRead(WheelReading &left, WheelReading &right, Odometry &odom);
void encodersZeroOdometry();
uint32_t encodersSampleCount(); // increments after every sample (200 Hz)

// 0 = off, 1 = every 2nd sample (100 Hz), 2 = every sample (200 Hz).
void encodersSetTelemetry(uint8_t mode);
uint8_t encodersTelemetryMode();
size_t encodersTelemetryPending();
bool encodersPopTelemetry(TelemetrySample &sample);

String encodersDescribe(); // one-line state, for the boot log / maintenance page
