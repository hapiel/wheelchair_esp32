#include "wheel_ctrl.h"

// Below this target speed the friction feedforward fades out, so it doesn't
// flip back and forth around zero.
static const float FRICTION_FADE_SPEED = 0.05f; // m/s
// The integral may never supply more than this much output on its own.
static const float INTEGRAL_LIMIT = 0.5f;
// Position errors smaller than this don't feed the integral. Otherwise a wheel
// held by static friction a few mm off target slowly winds the integral up
// until it breaks loose with a jump (seen on the right wheel, 2026-12-01).
static const float INTEGRAL_DEADBAND = 0.003f; // m

void WheelController::reset(float position)
{
  reference = position;
  lastPosition = position;
  integral = 0;
  limited = false;
}

float WheelController::update(float target, float position, float speed, float dt, const WheelGains &g)
{
  lastPosition = position;
  reference += target * dt;

  // Never let the reference run away from the wheel (blocked wheel, big push):
  // that would store a huge catch-up move. drive.cpp treats sitting at this
  // limit for a while as a fault.
  float err = reference - position;
  limited = fabsf(err) >= g.maxErr;
  if (limited)
  {
    err = err > 0 ? g.maxErr : -g.maxErr;
    reference = position + err;
  }

  if (g.ki > 0)
  {
    float errI = fabsf(err) <= INTEGRAL_DEADBAND ? 0.0f : err - copysignf(INTEGRAL_DEADBAND, err);
    integral += g.ki * errI * dt;
    integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  }
  else
  {
    integral = 0;
  }

  float friction = g.ffKs * constrain(target / FRICTION_FADE_SPEED, -1.0f, 1.0f);
  float out = g.ffKv * target + friction + g.kv * (target - speed) + g.kx * err + integral;
  return constrain(out, -1.0f, 1.0f);
}
