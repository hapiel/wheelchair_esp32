#pragma once

// Closed-loop control of one wheel (velocity mode). Pure maths, no hardware:
// drive.cpp feeds it the wheel's target speed and its measured position and
// speed, and applies the returned motor output.
//
// The wheel follows a *position* reference that advances at the target speed,
// so a moment of extra load or a bump is caught up afterwards instead of
// leaving a permanent heading error:
//
//   output = ff_kv * target + ff_ks * sign(target)      (feedforward)
//          + kv * (target - speed)                       (speed error)
//          + kx * (reference - position)                 (position error)
//          + ki * integral(reference - position)         (slow load correction)

#include <Arduino.h>

struct WheelGains
{
  float ffKv; // power per m/s
  float ffKs; // power to overcome friction
  float kv;   // power per m/s of speed error
  float kx;   // power per m of position error
  float ki;   // power per m*s of position error
  float maxErr; // m: the reference is never more than this ahead/behind
};

class WheelController
{
public:
  // Start following from the wheel's current position, with no stored correction.
  void reset(float position);

  // One control step. Returns the motor output, -1..1.
  float update(float target, float position, float speed, float dt, const WheelGains &g);

  float error() const { return reference - lastPosition; } // m, + = wheel behind
  bool atErrorLimit() const { return limited; }

private:
  float reference = 0;
  float integral = 0;
  float lastPosition = 0;
  bool limited = false;
};
