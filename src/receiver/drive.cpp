#include "drive.h"

#include "config.h"
#include "encoders.h"
#include "wheel_ctrl.h"

// ---------------------------------------------------------------------------
// Configuration - adjust to match the actual wiring.
// ---------------------------------------------------------------------------

// Soft start: whenever driving (re)starts after a dropout (or at boot), motor
// output is scaled from 0 up to 100% over a ramp, so a controller that is
// already commanding full speed can't jerk the chair. The ramp depends on how
// long the chair went without a valid "drive" packet: a short glitch recovers
// almost instantly, a long outage (or the first start after boot) ramps slowly.
static const uint32_t SHORT_LOSS_MS = 500;    // lost for less than this ...
static const uint32_t SHORT_LOSS_RAMP_MS = 100;
static const uint32_t MEDIUM_LOSS_MS = 1000;  // ... or less than this ...
static const uint32_t MEDIUM_LOSS_RAMP_MS = 300;
static const uint32_t LONG_LOSS_RAMP_MS = 3000; // ... or longer / first start

// Active buzzer (HIGH = sounding). One long beep when driving stops because
// the radio (ESP-NOW) link was lost. A lost laptop heartbeat is silent on
// the chair; the dongle reports it to the laptop as an "error" line instead.
static const uint8_t BUZZER_PIN = 15;
static const uint32_t RADIO_LOST_BEEP_MS = 100;

// Motor controller (2x BTS7960)
static const uint8_t PIN_LEFT_RPWM = 33;
static const uint8_t PIN_LEFT_LPWM = 32;
static const uint8_t PIN_RIGHT_RPWM = 26;
static const uint8_t PIN_RIGHT_LPWM = 25;

// Set when a motor is wired so that positive output drives its wheel
// backwards. Fixed in firmware on purpose (not a remote setting), so a
// command can never make the chair drive the wrong way. Checked 2026-12-01
// (wheels off the ground, encoders): the right motor runs backwards on
// positive output.
static const bool LEFT_MOTOR_REVERSED = false;
static const bool RIGHT_MOTOR_REVERSED = true;

static const uint8_t PWM_CHANNEL_LEFT_RPWM = 0;
static const uint8_t PWM_CHANNEL_LEFT_LPWM = 1;
static const uint8_t PWM_CHANNEL_RIGHT_RPWM = 2;
static const uint8_t PWM_CHANNEL_RIGHT_LPWM = 3;
static const uint32_t PWM_FREQ_HZ = 20000;
static const uint8_t PWM_RESOLUTION_BITS = 10; // duty range 0-1023
static const uint32_t PWM_MAX_DUTY = (1 << PWM_RESOLUTION_BITS) - 1;

// Velocity mode fault detection.
static const uint32_t TRACKING_FAULT_MS = 1000; // a wheel at max_err this long
static const uint32_t RUNAWAY_FAULT_MS = 200;   // a wheel moving against its target this long
static const float RUNAWAY_MIN_TARGET = 0.05f;  // m/s
static const float RUNAWAY_MIN_SPEED = 0.10f;   // m/s
// At V 0 0 the motors are released once both wheels are slower than this,
// so the chair doesn't fight someone pushing it while it stands still.
static const float RELEASE_SPEED = 0.02f; // m/s
// When a wheel runs out of power and falls behind, both wheel targets are
// scaled down together (the path keeps its shape, e.g. a turn on the spot
// stays on the spot) and recover once it catches up.
static const float SATURATED_OUTPUT = 0.98f;  // |output| at or above this = out of power
static const float SATURATED_MIN_ERR = 0.01f; // ... and at least this far behind (m)
static const float SCALE_DOWN_PER_S = 2.0f;   // how fast the speed scale drops
static const float SCALE_UP_PER_S = 0.5f;     // ... and recovers
static const float SCALE_MIN = 0.1f;

// ---------------------------------------------------------------------------

static DriveCommand lastCmd = {0.0f, 0.0f, false, false};
static uint32_t lastFeedMs = 0;
static bool everFed = false;
static bool active = false; // motors stay stopped until the first valid command
static uint32_t softStartBeginMs = 0;
static uint32_t softStartRampMs = LONG_LOSS_RAMP_MS;
static uint32_t lastGoodFeedMs = 0; // last command with both heartbeats OK
static uint32_t lossStartMs = 0;    // lastGoodFeedMs at the moment driving stopped
static bool everDriven = false;

// Motor output as applied right now, -1..1 (for telemetry; read by the encoder task).
static volatile float outputLeft = 0.0f;
static volatile float outputRight = 0.0f;

// Velocity mode (loop() only, except the volatile telemetry values).
static DriveMode mode = MODE_POWER;
static DriveFault fault = FAULT_NONE;
static float velTargetV = 0;   // m/s, as commanded
static float velTargetW = 0;   // deg/s
static bool velNeedReset = true; // re-seed controllers from the current state
static WheelController ctrlLeft, ctrlRight;
static uint32_t lastSampleCount = 0;
static uint32_t lastControlUs = 0;
static uint32_t trackingSinceMs = 0;
static uint32_t runawaySinceMs = 0;
static float powerScale = 1.0f; // < 1 while a wheel is out of power
static volatile float targetLeft = 0.0f; // wheel targets m/s, for telemetry
static volatile float targetRight = 0.0f;

// Buzzer pattern: beepsLeft beeps of buzzerOnMs, separated by buzzerGapMs.
static bool buzzerOn = false;
static uint8_t beepsLeft = 0; // including the one sounding now
static uint32_t buzzerPhaseStartMs = 0;
static uint32_t buzzerOnMs = 0;
static uint32_t buzzerGapMs = 0;

static void setMotor(uint8_t channelIn1, uint8_t channelIn2, float speed)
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

static void stopMotors()
{
  setMotor(PWM_CHANNEL_LEFT_RPWM, PWM_CHANNEL_LEFT_LPWM, 0.0f);
  setMotor(PWM_CHANNEL_RIGHT_RPWM, PWM_CHANNEL_RIGHT_LPWM, 0.0f);
  outputLeft = 0.0f;
  outputRight = 0.0f;
}

// left / right: -1..1, positive = that wheel forward.
static void applyWheels(float left, float right)
{
  setMotor(PWM_CHANNEL_LEFT_RPWM, PWM_CHANNEL_LEFT_LPWM, LEFT_MOTOR_REVERSED ? -left : left);
  setMotor(PWM_CHANNEL_RIGHT_RPWM, PWM_CHANNEL_RIGHT_LPWM, RIGHT_MOTOR_REVERSED ? -right : right);
  // Reported as commanded (positive = forward), independent of the wiring.
  outputLeft = left;
  outputRight = right;
}

static void applyDrive(float throttle, float steering)
{
  applyWheels(constrain(throttle + steering, -1.0f, 1.0f), constrain(throttle - steering, -1.0f, 1.0f));
}

// Starts a pattern of `count` beeps, replacing whatever was sounding.
static void beepPattern(uint8_t count, uint32_t onMs, uint32_t gapMs)
{
  beepsLeft = onMs > 0 ? count : 0;
  buzzerOnMs = onMs;
  buzzerGapMs = gapMs;
  buzzerPhaseStartMs = millis();
  buzzerOn = beepsLeft > 0;
  digitalWrite(BUZZER_PIN, buzzerOn ? HIGH : LOW);
}

void beep(uint32_t durationMs)
{
  beepPattern(1, durationMs, 0);
}

static void updateBuzzer()
{
  if (beepsLeft == 0)
  {
    return;
  }
  uint32_t elapsed = millis() - buzzerPhaseStartMs;

  if (buzzerOn && elapsed >= buzzerOnMs)
  {
    // Beep finished: silence, then either done or wait out the gap.
    buzzerOn = false;
    digitalWrite(BUZZER_PIN, LOW);
    beepsLeft--;
    buzzerPhaseStartMs = millis();
  }
  else if (!buzzerOn && elapsed >= buzzerGapMs)
  {
    buzzerOn = true;
    digitalWrite(BUZZER_PIN, HIGH);
    buzzerPhaseStartMs = millis();
  }
}

void driveBegin()
{
  // Drive the motor pins low first thing: until then they float, which can
  // make the motor driver twitch during boot.
  ledcSetup(PWM_CHANNEL_LEFT_RPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_LEFT_RPWM, PWM_CHANNEL_LEFT_RPWM);
  ledcSetup(PWM_CHANNEL_LEFT_LPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_LEFT_LPWM, PWM_CHANNEL_LEFT_LPWM);
  ledcSetup(PWM_CHANNEL_RIGHT_RPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_RIGHT_RPWM, PWM_CHANNEL_RIGHT_RPWM);
  ledcSetup(PWM_CHANNEL_RIGHT_LPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_RIGHT_LPWM, PWM_CHANNEL_RIGHT_LPWM);
  stopMotors();

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
}

void driveFeed(const DriveCommand &cmd)
{
  if (cmd.newDLine && mode != MODE_POWER)
  {
    mode = MODE_POWER;
    fault = FAULT_NONE;
    targetLeft = targetRight = 0;
    Serial.println("D received - power mode.");
  }
  lastCmd = cmd;
  lastFeedMs = millis();
  everFed = true;
  if (cmd.laptopLive)
  {
    lastGoodFeedMs = lastFeedMs;
  }
}

void driveStop()
{
  active = false;
  lastCmd = {0.0f, 0.0f, false, false};
  velNeedReset = true;
  targetLeft = targetRight = 0;
  stopMotors();
}

bool driveSetVelocity(float v, float wDeg)
{
  // After a fault only a standstill command re-arms, so a stream of V lines
  // can't restart the chair over and over.
  bool standstill = v == 0 && wDeg == 0;
  if (mode == MODE_VELOCITY && fault != FAULT_NONE && !standstill)
  {
    return false;
  }
  if (mode != MODE_VELOCITY || fault != FAULT_NONE)
  {
    velNeedReset = true;
  }
  mode = MODE_VELOCITY;
  fault = FAULT_NONE;
  velTargetV = v;
  velTargetW = wDeg;
  return true;
}

DriveMode driveMode()
{
  return mode;
}

DriveFault driveFault()
{
  return fault;
}

void driveGetTargets(float &left, float &right)
{
  left = targetLeft;
  right = targetRight;
}

static void setFault(DriveFault f)
{
  fault = f;
  stopMotors();
  targetLeft = targetRight = 0;
  Serial.printf("Velocity mode stopped: %s.\n", DRIVE_FAULT_TEXT[f]);
}

// One closed-loop step per new encoder sample (200 Hz). `scale` is the soft
// start ramp, applied to the targets.
static void velocityUpdate(float scale)
{
  uint32_t samples = encodersSampleCount();
  if (samples == lastSampleCount && !velNeedReset)
  {
    return; // no new measurement: keep the current output
  }
  lastSampleCount = samples;
  if (fault != FAULT_NONE)
  {
    stopMotors();
    return;
  }

  WheelReading left, right;
  Odometry odom;
  encodersRead(left, right, odom);
  if (!left.ok || !right.ok)
  {
    setFault(FAULT_ENCODER);
    return;
  }
  uint8_t f = (uint8_t)config.filter < FILTER_COUNT ? (uint8_t)config.filter : FILTER_PLL;
  float speedL = left.speed[f];
  float speedR = right.speed[f];

  uint32_t nowUs = micros();
  if (velNeedReset)
  {
    // Follow from where the wheels are now (no stored catch-up from before).
    velNeedReset = false;
    ctrlLeft.reset(left.distance);
    ctrlRight.reset(right.distance);
    powerScale = 1.0f;
    lastControlUs = nowUs;
    trackingSinceMs = runawaySinceMs = 0;
    return;
  }
  float dt = constrain((nowUs - lastControlUs) * 1e-6f, 0.0f, 0.05f);
  lastControlUs = nowUs;

  // No acceleration limits: V is followed as given (the sender shapes it).
  // Only the soft start after a dropout / at power-on scales it (`scale`).
  float tv = velTargetV * scale;
  float tw = velTargetW * scale;

  // Standing still on V 0 0: release the motors once the wheels have stopped.
  if (tv == 0 && tw == 0)
  {
    if (fabsf(speedL) < RELEASE_SPEED && fabsf(speedR) < RELEASE_SPEED)
    {
      stopMotors();
      targetLeft = targetRight = 0;
      ctrlLeft.reset(left.distance);
      ctrlRight.reset(right.distance);
      trackingSinceMs = runawaySinceMs = 0;
      return;
    }
  }

  // Body -> wheels (clockwise positive: the left wheel goes faster).
  float half = tw * DEG_TO_RAD * config.track / 2.0f;
  float tL = (tv + half) * powerScale;
  float tR = (tv - half) * powerScale;

  WheelGains gL = {config.ffKvL, config.ffKsL, config.kv, config.kx, config.ki, config.maxErr};
  WheelGains gR = {config.ffKvR, config.ffKsR, config.kv, config.kx, config.ki, config.maxErr};
  float uL = ctrlLeft.update(tL, left.distance, speedL, dt, gL);
  float uR = ctrlRight.update(tR, right.distance, speedR, dt, gR);

  // Out of power: a wheel at full output that is falling behind its target.
  bool saturated = (fabsf(uL) >= SATURATED_OUTPUT && ctrlLeft.error() * tL > 0 &&
                    fabsf(ctrlLeft.error()) >= SATURATED_MIN_ERR) ||
                   (fabsf(uR) >= SATURATED_OUTPUT && ctrlRight.error() * tR > 0 &&
                    fabsf(ctrlRight.error()) >= SATURATED_MIN_ERR);
  if (saturated)
  {
    powerScale = fmaxf(SCALE_MIN, powerScale - SCALE_DOWN_PER_S * dt);
  }
  else
  {
    powerScale = fminf(1.0f, powerScale + SCALE_UP_PER_S * dt);
  }

  // Faults: a wheel that can't keep up, or one moving against its target
  // (e.g. a wrong encoder direction would otherwise push it ever faster).
  uint32_t nowMs = millis();
  if (ctrlLeft.atErrorLimit() || ctrlRight.atErrorLimit())
  {
    trackingSinceMs = trackingSinceMs ? trackingSinceMs : nowMs;
    if (nowMs - trackingSinceMs >= TRACKING_FAULT_MS)
    {
      setFault(FAULT_TRACKING);
      return;
    }
  }
  else
  {
    trackingSinceMs = 0;
  }
  bool runaway = (fabsf(tL) > RUNAWAY_MIN_TARGET && speedL * tL < 0 && fabsf(speedL) > RUNAWAY_MIN_SPEED) ||
                 (fabsf(tR) > RUNAWAY_MIN_TARGET && speedR * tR < 0 && fabsf(speedR) > RUNAWAY_MIN_SPEED);
  if (runaway)
  {
    runawaySinceMs = runawaySinceMs ? runawaySinceMs : nowMs;
    if (nowMs - runawaySinceMs >= RUNAWAY_FAULT_MS)
    {
      setFault(FAULT_RUNAWAY);
      return;
    }
  }
  else
  {
    runawaySinceMs = 0;
  }

  targetLeft = tL;
  targetRight = tR;
  applyWheels(uL, uR);
}

bool driveIsActive()
{
  return active;
}

void driveGetOutput(float &left, float &right)
{
  left = outputLeft;
  right = outputRight;
}

void driveUpdate()
{
  uint32_t now = millis();
  bool linkFresh = everFed && now - lastFeedMs <= LINK_TIMEOUT_MS;
  bool allowed = linkFresh && lastCmd.laptopLive;

  if (!allowed)
  {
    if (active)
    {
      lossStartMs = lastGoodFeedMs;
      driveStop();
      if (linkFresh)
      {
        Serial.println("Laptop heartbeat lost - motors stopped.");
      }
      else
      {
        beepPattern(1, RADIO_LOST_BEEP_MS, 0);
        Serial.println("Radio link lost - motors stopped.");
      }
    }
    updateBuzzer();
    return;
  }

  if (!active)
  {
    active = true;
    softStartBeginMs = now;

    uint32_t lostMs = now - lossStartMs;
    if (!everDriven)
    {
      softStartRampMs = LONG_LOSS_RAMP_MS;
    }
    else if (lostMs < SHORT_LOSS_MS)
    {
      softStartRampMs = SHORT_LOSS_RAMP_MS;
    }
    else if (lostMs < MEDIUM_LOSS_MS)
    {
      softStartRampMs = MEDIUM_LOSS_RAMP_MS;
    }
    else
    {
      softStartRampMs = LONG_LOSS_RAMP_MS;
    }
    Serial.printf("Both heartbeats OK - driving enabled, %u ms ramp", softStartRampMs);
    if (everDriven)
    {
      Serial.printf(" (lost for %u ms)", lostMs);
    }
    Serial.println(".");
    everDriven = true;
  }

  uint32_t elapsed = now - softStartBeginMs;
  float scale = elapsed >= softStartRampMs ? 1.0f : (float)elapsed / softStartRampMs;
  if (mode == MODE_VELOCITY)
  {
    velocityUpdate(scale);
  }
  else
  {
    applyDrive(lastCmd.throttle * scale, lastCmd.steering * scale);
  }
  updateBuzzer();
}
