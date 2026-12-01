#include "encoders.h"

#include <Wire.h>

#include "config.h"
#include "drive.h"

// ---------------------------------------------------------------------------
// Configuration - adjust to match the actual wiring.
// ---------------------------------------------------------------------------

static const uint8_t PIN_I2C_SDA = 21;
static const uint8_t PIN_I2C_SCL = 22;
// 100 kHz (the Wire default, as used in ref/Blink.ino) reads both sensors in
// about 1.5 ms. 400 kHz also works with short wires.
static const uint32_t I2C_FREQ_HZ = 100000;
static const uint16_t I2C_TIMEOUT_MS = 5;

static const uint8_t MUX_ADDR = 0x70;    // TCA9548A
static const uint8_t AS5600_ADDR = 0x36;
static const uint8_t AS5600_REG_STATUS = 0x0B;
static const uint8_t AS5600_REG_RAW_ANGLE = 0x0C;
static const uint8_t MAGNET_DETECTED = 0x20;

static const uint8_t MUX_CHANNEL_LEFT = 0;
static const uint8_t MUX_CHANNEL_RIGHT = 1;

static const int32_t COUNTS_PER_TURN = 4096;
static const uint32_t SAMPLE_PERIOD_MS = 5;          // 200 Hz
static const uint32_t STATUS_READ_EVERY = 20;        // magnet status every 100 ms
static const uint32_t HEALTHY_WITHIN_MS = 50;        // last good read at most this old

// An angle step larger than this between two samples is a corrupted read: a
// quarter encoder turn in 5 ms would be ~25 m/s at the wheel. After
// MAX_REJECTS in a row the new angle is accepted (re-synced) anyway.
static const int32_t MAX_JUMP_COUNTS = 1024;
static const uint8_t MAX_REJECTS = 5;

// "ref" filter (port of ref/Blink.ino). The original ran at ~100 Hz with a
// 10-sample moving average and speed smoothing 0.1; at 200 Hz the same time
// constants need twice the samples and half the smoothing factor.
static const float REF_NOTCH_Q = 5.0f;
static const float REF_MIN_FREQ = 0.1f;
static const float REF_SPEED_ALPHA = 0.05f;
static const uint8_t REF_MA_SAMPLES = 20;

static const uint8_t WINDOW_HISTORY = 64; // >= window_s max / sample period

static const size_t TELEMETRY_QUEUE_LEN = 64;

// ---------------------------------------------------------------------------

namespace
{
  // Adaptive notch from ref/Blink.ino, unchanged.
  struct Notch
  {
    float x1 = 0, x2 = 0, y1 = 0, y2 = 0;

    float process(float input, float frequency, float fs)
    {
      if (frequency < REF_MIN_FREQ || frequency >= 0.45f * fs)
      {
        x1 = x2 = input;
        y1 = y2 = input;
        return input;
      }
      float omega = 2.0f * PI * frequency / fs;
      float cosOmega = cosf(omega);
      float r = expf(-PI * frequency / (REF_NOTCH_Q * fs));
      float a1 = -2.0f * r * cosOmega;
      float a2 = r * r;
      float gain = (1.0f + a1 + a2) / (2.0f - 2.0f * cosOmega);
      float b0 = gain;
      float b1 = -2.0f * cosOmega * gain;
      float b2 = gain;
      float output = b0 * input + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
      x2 = x1;
      x1 = input;
      y2 = y1;
      y1 = output;
      return output;
    }
  };

  // All speed estimators for one wheel, in encoder counts per second.
  // tools/encoder_eval.py contains an exact copy; keep the two in sync.
  struct Estimators
  {
    bool started = false;
    int32_t prevCount = 0;
    uint32_t prevUs = 0;
    float out[FILTER_COUNT] = {};

    float ema = 0;

    int32_t histCount[WINDOW_HISTORY];
    uint32_t histUs[WINDOW_HISTORY];
    uint8_t histIdx = 0; // next slot to write
    uint8_t histLen = 0;

    double pllPos = 0;
    float pllVel = 0;

    float refAbs = 0;
    Notch notch;
    float ma[REF_MA_SAMPLES] = {};
    uint8_t maIdx = 0;
    uint8_t maLen = 0;

    void push(int32_t count, uint32_t tUs)
    {
      histCount[histIdx] = count;
      histUs[histIdx] = tUs;
      histIdx = (histIdx + 1) % WINDOW_HISTORY;
      if (histLen < WINDOW_HISTORY)
      {
        histLen++;
      }
    }

    void update(int32_t count, uint32_t tUs)
    {
      if (!started)
      {
        started = true;
        prevCount = count;
        prevUs = tUs;
        pllPos = count;
        push(count, tUs);
        return;
      }
      float dt = (tUs - prevUs) * 1e-6f;
      if (dt <= 0)
      {
        return;
      }
      float raw = (count - prevCount) / dt;
      prevCount = count;
      prevUs = tUs;
      push(count, tUs);

      out[FILTER_RAW] = raw;

      // ema
      ema += (1.0f - expf(-dt / config.emaTau)) * (raw - ema);
      out[FILTER_EMA] = ema;

      // window: compare with the sample window_s ago (or the oldest we have)
      uint8_t back = (uint8_t)constrain(lroundf(config.windowS * 1000.0f / SAMPLE_PERIOD_MS), 1, histLen - 1);
      uint8_t oldIdx = (histIdx + WINDOW_HISTORY - 1 - back) % WINDOW_HISTORY;
      float span = (tUs - histUs[oldIdx]) * 1e-6f;
      out[FILTER_WINDOW] = span > 0 ? (count - histCount[oldIdx]) / span : raw;

      // pll: critically damped 2nd-order tracking loop on position
      float omega = 2.0f * PI * config.pllBw;
      pllPos += pllVel * dt;
      float err = (float)(count - pllPos);
      pllPos += 2.0f * omega * err * dt;
      pllVel += omega * omega * err * dt;
      out[FILTER_PLL] = pllVel;

      // ref: adaptive notch at the wheel rotation frequency + moving average
      refAbs += REF_SPEED_ALPHA * (fabsf(raw) - refAbs);
      float freq = (refAbs / COUNTS_PER_TURN) / config.encRatio;
      float notched = notch.process(raw, freq, 1.0f / dt);
      ma[maIdx] = notched;
      maIdx = (maIdx + 1) % REF_MA_SAMPLES;
      if (maLen < REF_MA_SAMPLES)
      {
        maLen++;
      }
      float sum = 0;
      for (uint8_t i = 0; i < maLen; i++)
      {
        sum += ma[i];
      }
      out[FILTER_REF] = sum / maLen;
    }
  };

  struct Wheel
  {
    uint8_t channel;
    bool started = false;
    uint16_t prevRaw = 0;
    int32_t count = 0;
    uint8_t rejects = 0;
    uint32_t lastGoodMs = 0;
    uint32_t errors = 0;
    uint8_t magnet = 0;
    bool readOk = false; // this sample
    Estimators est;
  };

  Wheel wheels[2];
  bool muxFound = false;

  // Odometry (sampling task only, published via the snapshot).
  int32_t odomPrevCount[2] = {0, 0};
  bool odomStarted = false;
  double odomX = 0, odomY = 0, odomHeading = 0; // heading in rad
  double odomDistL = 0, odomDistR = 0;
  volatile bool zeroRequested = false;

  // Snapshot for other tasks.
  portMUX_TYPE snapMux = portMUX_INITIALIZER_UNLOCKED;
  WheelReading snapWheel[2];
  Odometry snapOdom = {};

  QueueHandle_t telemetryQueue = nullptr;
  volatile uint32_t sampleCount = 0;
  volatile uint8_t telemetryMode = 0;

  bool muxSelect(uint8_t channel)
  {
    Wire.beginTransmission(MUX_ADDR);
    Wire.write(1 << channel);
    return Wire.endTransmission() == 0;
  }

  bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len)
  {
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0)
    {
      return false;
    }
    if (Wire.requestFrom(AS5600_ADDR, len) != len)
    {
      return false;
    }
    for (uint8_t i = 0; i < len; i++)
    {
      buf[i] = Wire.read();
    }
    return true;
  }

  void readWheel(Wheel &w, bool readStatus, uint32_t nowMs)
  {
    w.readOk = false;
    uint8_t buf[2];
    if (!muxSelect(w.channel))
    {
      w.errors++;
      return;
    }
    if (readStatus && readRegs(AS5600_REG_STATUS, buf, 1))
    {
      w.magnet = buf[0] & 0x38;
    }
    if (!readRegs(AS5600_REG_RAW_ANGLE, buf, 2))
    {
      w.errors++;
      return;
    }
    uint16_t raw = ((buf[0] << 8) | buf[1]) & 0x0FFF;

    if (!w.started)
    {
      w.started = true;
      w.prevRaw = raw;
      w.count = raw;
    }
    else
    {
      int32_t delta = (int32_t)raw - w.prevRaw;
      if (delta > COUNTS_PER_TURN / 2)
      {
        delta -= COUNTS_PER_TURN;
      }
      else if (delta < -COUNTS_PER_TURN / 2)
      {
        delta += COUNTS_PER_TURN;
      }
      if (abs(delta) > MAX_JUMP_COUNTS)
      {
        w.errors++;
        if (++w.rejects < MAX_REJECTS)
        {
          return;
        }
        delta = 0; // persistent: re-sync to the new angle, don't count the jump
      }
      w.rejects = 0;
      w.prevRaw = raw;
      w.count += delta;
    }
    w.readOk = true;
    w.lastGoodMs = nowMs;
  }

  void updateOdometry(float mpcL, float mpcR, float speedL, float speedR, Odometry &o)
  {
    if (!odomStarted)
    {
      odomStarted = true;
      odomPrevCount[0] = wheels[0].count;
      odomPrevCount[1] = wheels[1].count;
    }
    if (zeroRequested)
    {
      zeroRequested = false;
      odomX = odomY = odomHeading = 0;
      odomDistL = odomDistR = 0;
    }
    float dL = (wheels[0].count - odomPrevCount[0]) * mpcL;
    float dR = (wheels[1].count - odomPrevCount[1]) * mpcR;
    odomPrevCount[0] = wheels[0].count;
    odomPrevCount[1] = wheels[1].count;

    double ds = (dL + dR) / 2.0;
    double dTheta = (dL - dR) / config.track; // clockwise positive
    double mid = odomHeading + dTheta / 2.0;
    odomX += ds * cos(mid);
    odomY += ds * sin(mid);
    odomHeading += dTheta;
    odomDistL += dL;
    odomDistR += dR;

    o.x = odomX;
    o.y = odomY;
    o.heading = odomHeading * RAD_TO_DEG;
    o.v = (speedL + speedR) / 2.0f;
    o.w = (speedL - speedR) / config.track * RAD_TO_DEG;
    o.distLeft = odomDistL;
    o.distRight = odomDistR;
  }

  void sampleTask(void *)
  {
    TickType_t lastWake = xTaskGetTickCount();
    uint32_t sampleNo = 0;
    for (;;)
    {
      vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
      uint32_t nowMs = millis();
      bool readStatus = sampleNo % STATUS_READ_EVERY == 0;
      uint32_t tUs = micros();
      readWheel(wheels[0], readStatus, nowMs);
      readWheel(wheels[1], readStatus, nowMs);

      // meters per raw count, signed so that forward is positive
      float mpc = PI * config.wheelD / (COUNTS_PER_TURN * config.encRatio);
      float mpcL = mpc * config.encDirL;
      float mpcR = mpc * config.encDirR;
      uint8_t filter = (uint8_t)config.filter < FILTER_COUNT ? (uint8_t)config.filter : FILTER_PLL;

      WheelReading readings[2];
      for (int i = 0; i < 2; i++)
      {
        Wheel &w = wheels[i];
        float m = i == 0 ? mpcL : mpcR;
        if (w.readOk)
        {
          w.est.update(w.count, tUs);
        }
        WheelReading &r = readings[i];
        r.count = w.count;
        r.distance = w.count * m; // relative to the angle at boot
        for (int f = 0; f < FILTER_COUNT; f++)
        {
          r.speed[f] = w.est.out[f] * m;
        }
        r.ok = w.started && nowMs - w.lastGoodMs <= HEALTHY_WITHIN_MS && (w.magnet & MAGNET_DETECTED);
        r.magnet = w.magnet;
        r.errors = w.errors;
      }

      Odometry odom;
      updateOdometry(mpcL, mpcR, readings[0].speed[filter], readings[1].speed[filter], odom);

      portENTER_CRITICAL(&snapMux);
      snapWheel[0] = readings[0];
      snapWheel[1] = readings[1];
      snapOdom = odom;
      portEXIT_CRITICAL(&snapMux);
      sampleCount++;

      uint8_t mode = telemetryMode;
      if (mode == 2 || (mode == 1 && sampleNo % 2 == 0))
      {
        float outL, outR;
        driveGetOutput(outL, outR);
        float targetL, targetR;
        driveGetTargets(targetL, targetR);
        TelemetrySample s;
        s.tUs = tUs;
        s.countLeft = wheels[0].count;
        s.countRight = wheels[1].count;
        s.speedLeft = (int16_t)constrain(lroundf(readings[0].speed[filter] * 1000.0f), -32767L, 32767L);
        s.speedRight = (int16_t)constrain(lroundf(readings[1].speed[filter] * 1000.0f), -32767L, 32767L);
        s.outLeft = (int16_t)lroundf(outL * 1000.0f);
        s.outRight = (int16_t)lroundf(outR * 1000.0f);
        s.targetLeft = (int16_t)constrain(lroundf(targetL * 1000.0f), -32767L, 32767L);
        s.targetRight = (int16_t)constrain(lroundf(targetR * 1000.0f), -32767L, 32767L);
        s.flags = (wheels[0].readOk ? 0x01 : 0) | (wheels[1].readOk ? 0x02 : 0);
        xQueueSend(telemetryQueue, &s, 0); // dropped if full; the tool sees the gap
      }
      sampleNo++;
    }
  }
}

void encodersBegin()
{
  wheels[0].channel = MUX_CHANNEL_LEFT;
  wheels[1].channel = MUX_CHANNEL_RIGHT;

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  muxFound = muxSelect(MUX_CHANNEL_LEFT);

  // One synchronous read so the boot log can report the sensors.
  readWheel(wheels[0], true, millis());
  readWheel(wheels[1], true, millis());

  telemetryQueue = xQueueCreate(TELEMETRY_QUEUE_LEN, sizeof(TelemetrySample));
  // Same core as loop() but higher priority, so sampling stays on time.
  xTaskCreatePinnedToCore(sampleTask, "encoders", 4096, nullptr, 3, nullptr, ARDUINO_RUNNING_CORE);
}

void encodersRead(WheelReading &left, WheelReading &right, Odometry &odom)
{
  portENTER_CRITICAL(&snapMux);
  left = snapWheel[0];
  right = snapWheel[1];
  odom = snapOdom;
  portEXIT_CRITICAL(&snapMux);
}

uint32_t encodersSampleCount()
{
  return sampleCount;
}

void encodersZeroOdometry()
{
  zeroRequested = true;
}

void encodersSetTelemetry(uint8_t mode)
{
  telemetryMode = mode > 2 ? 2 : mode;
  if (telemetryMode == 0)
  {
    xQueueReset(telemetryQueue);
  }
}

uint8_t encodersTelemetryMode()
{
  return telemetryMode;
}

size_t encodersTelemetryPending()
{
  return uxQueueMessagesWaiting(telemetryQueue);
}

bool encodersPopTelemetry(TelemetrySample &sample)
{
  return xQueueReceive(telemetryQueue, &sample, 0) == pdTRUE;
}

static String magnetText(uint8_t magnet)
{
  if (!(magnet & MAGNET_DETECTED))
  {
    return "NO MAGNET";
  }
  if (magnet & 0x10)
  {
    return "magnet too weak";
  }
  if (magnet & 0x08)
  {
    return "magnet too strong";
  }
  return "magnet OK";
}

String encodersDescribe()
{
  if (!muxFound)
  {
    return "I2C multiplexer not found (SDA " + String(PIN_I2C_SDA) + ", SCL " + String(PIN_I2C_SCL) + ")";
  }
  String s;
  for (int i = 0; i < 2; i++)
  {
    const Wheel &w = wheels[i];
    s += i == 0 ? "left: " : ", right: ";
    if (!w.started)
    {
      s += "no sensor (mux channel " + String(w.channel) + ")";
    }
    else
    {
      s += magnetText(w.magnet) + ", count " + String(w.count) + ", " + String(w.errors) + " errors";
    }
  }
  return s;
}
