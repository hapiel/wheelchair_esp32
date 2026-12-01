#pragma once

// Motor control, failsafe, soft start and buzzer. Knows nothing about the
// radio: a transport (ESP-NOW today, maybe CRSF later) calls driveFeed() for
// every valid command it receives, and loop() calls driveUpdate().
//
// Two modes, the last command wins:
//  - power (D): throttle/steering are motor power, no encoders needed.
//  - velocity (V): forward speed + turn rate, closed loop per wheel on the
//    encoders (wheel_ctrl.h).
// Both only drive while the heartbeat rules allow it (driveFeed + laptopLive).

#include <Arduino.h>
#include <protocol.h>

struct DriveCommand
{
  float throttle;  // -1..1
  float steering;  // -1..1
  bool laptopLive; // laptop heartbeat at the dongle is fresh
  bool newDLine;   // a new D line was sent: switch to power mode
};

void driveBegin();                       // call first thing in setup()
void driveFeed(const DriveCommand &cmd); // a valid, fresh command arrived
void driveUpdate();                      // call every loop()
void driveStop();                        // immediate stop, e.g. before OTA / reboot
bool driveIsActive();                    // motors enabled right now
void driveGetOutput(float &left, float &right); // motor output applied now, -1..1 (any task)

// Velocity mode: m/s forward, deg/s clockwise. Switches to velocity mode.
// After a fault only a standstill (0, 0) re-arms; anything else returns false
// and changes nothing. Call from loop() (e.g. the V / STOP commands).
// If a wheel runs out of power, both wheel targets are scaled down together.
bool driveSetVelocity(float v, float wDeg);
DriveMode driveMode();
DriveFault driveFault();
void driveGetTargets(float &left, float &right); // wheel target speeds m/s, 0 in power mode (any task)

void beep(uint32_t durationMs); // 0 silences
