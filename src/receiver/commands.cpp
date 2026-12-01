#include "commands.h"

#include <protocol.h>

#include "config.h"
#include "drive.h"
#include "encoders.h"

namespace
{
  const int MAX_TOKENS = 8;

  // Sanity limits for V (not a speed cap: the chair tops out near 1.7 m/s).
  const float MAX_V = 3.0f;   // m/s
  const float MAX_W = 720.0f; // deg/s

  String configLine(uint8_t index)
  {
    const char *key = configKey(index);
    float value = configValue(index);
    String line = String("config ") + key + " ";
    if (strcmp(key, "filter") == 0 && value >= 0 && value < FILTER_COUNT)
    {
      return line + String((int)value) + " " + SPEED_FILTER_NAMES[(int)value];
    }
    return line + String(value, 4);
  }

  bool parseFloat(const char *text, float &value)
  {
    char *end;
    value = strtof(text, &end);
    return end != text && *end == '\0' && isfinite(value);
  }

  void cmdSet(char **tok, int count, const ReplyFn &reply)
  {
    if (count != 3)
    {
      reply("error usage: SET <key> <value>");
      return;
    }
    float value;
    bool ok = parseFloat(tok[2], value);
    if (!ok && strcasecmp(tok[1], "filter") == 0)
    {
      // filter by name, e.g. "SET filter pll"
      for (int i = 0; i < FILTER_COUNT; i++)
      {
        if (strcasecmp(tok[2], SPEED_FILTER_NAMES[i]) == 0)
        {
          value = i;
          ok = true;
        }
      }
    }
    if (!ok)
    {
      reply(String("error SET ") + tok[1] + ": not a number: " + tok[2]);
      return;
    }
    switch (configSet(tok[1], value))
    {
    case CFG_OK:
      Serial.printf("Setting %s = %g saved.\n", tok[1], value);
      reply(configLine(configFind(tok[1])));
      break;
    case CFG_UNKNOWN_KEY:
      reply(String("error SET ") + tok[1] + ": unknown setting (GET lists them)");
      break;
    default:
      reply(String("error SET ") + tok[1] + ": value out of range");
    }
  }

  void cmdGet(char **tok, int count, const ReplyFn &reply)
  {
    if (count == 1)
    {
      for (uint8_t i = 0; i < configCount(); i++)
      {
        reply(configLine(i));
      }
      return;
    }
    int i = configFind(tok[1]);
    if (count != 2 || i < 0)
    {
      reply(String("error GET ") + (count == 2 ? tok[1] : "") + ": unknown setting (GET lists them)");
      return;
    }
    reply(configLine(i));
  }

  void cmdTelem(char **tok, int count, const ReplyFn &reply)
  {
    static const char *names[] = {"off", "on", "fast"};
    static const char *descr[] = {"off", "on (100 Hz)", "fast (200 Hz)"};
    if (count == 2)
    {
      for (uint8_t m = 0; m < 3; m++)
      {
        if (strcasecmp(tok[1], names[m]) == 0)
        {
          encodersSetTelemetry(m);
          reply(String("info telemetry ") + descr[m]);
          return;
        }
      }
    }
    reply("error usage: TELEM off|on|fast");
  }
}

void commandExecute(const char *line, const ReplyFn &reply)
{
  char buf[TEXT_MAX];
  strlcpy(buf, line, sizeof(buf));

  char *tok[MAX_TOKENS];
  int count = 0;
  for (char *t = strtok(buf, " ,\t\r\n"); t != nullptr; t = strtok(nullptr, " ,\t\r\n"))
  {
    if (count < MAX_TOKENS)
    {
      tok[count] = t;
    }
    count++;
  }
  if (count == 0)
  {
    reply("error empty command");
    return;
  }
  if (count > MAX_TOKENS)
  {
    reply(String("error too many fields: ") + line);
    return;
  }

  const char *cmd = tok[0];
  if (strcasecmp(cmd, "SET") == 0)
  {
    cmdSet(tok, count, reply);
  }
  else if (strcasecmp(cmd, "GET") == 0)
  {
    cmdGet(tok, count, reply);
  }
  else if (strcasecmp(cmd, "ZERO") == 0 && count == 1)
  {
    encodersZeroOdometry();
    reply("info odometry zeroed");
  }
  else if (strcasecmp(cmd, "TELEM") == 0)
  {
    cmdTelem(tok, count, reply);
  }
  else if (strcasecmp(cmd, "V") == 0)
  {
    // V <m/s> <deg/s>: forward speed and turn rate (clockwise positive).
    // Still needs the D/H heartbeat at 50 Hz, like D.
    float v, w;
    if (count != 3 || !parseFloat(tok[1], v) || !parseFloat(tok[2], w))
    {
      reply("error usage: V <m/s> <deg/s>");
    }
    else if (fabsf(v) > MAX_V || fabsf(w) > MAX_W)
    {
      reply(String("error V: out of range (|m/s| <= ") + String(MAX_V, 1) + ", |deg/s| <= " + String(MAX_W, 0) + ")");
    }
    else if (!driveSetVelocity(v, w))
    {
      reply(String("error V: chair stopped (") + DRIVE_FAULT_TEXT[driveFault()] + "), send STOP or V 0 0 first");
    }
    else
    {
      reply("ok V " + String(v, 3) + " " + String(w, 1));
    }
  }
  else if (strcasecmp(cmd, "STOP") == 0 && count == 1)
  {
    // Stop at once (velocity mode, V 0 0; no ramp: the wheels brake actively
    // to standstill, then the motors are released).
    driveSetVelocity(0, 0);
    reply("ok STOP");
  }
  else if (strcasecmp(cmd, "ENC") == 0 && count == 1)
  {
    reply("info encoders " + encodersDescribe());
  }
  else if (strcasecmp(cmd, "HELP") == 0 && count == 1)
  {
    // (One relayed line holds at most TEXT_MAX - 1 characters.)
    reply("info chair commands: V <m/s> <deg/s>, STOP, ZERO, ENC, HELP,");
    reply("info SET <key> <value>, GET [key], TELEM off|on|fast");
  }
  else
  {
    reply(String("error unknown command: ") + line);
  }
}
