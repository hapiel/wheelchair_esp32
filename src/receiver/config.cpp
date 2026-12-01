#include "config.h"

#include <Preferences.h>

Config config;

namespace
{
  enum Kind : uint8_t
  {
    KIND_FLOAT,
    KIND_INT,
    KIND_SIGN, // -1 or +1
  };

  struct Entry
  {
    const char *key; // also the NVS key (max 15 chars) and the SET name (max 11)
    float *value;
    float def;
    float min;
    float max;
    Kind kind;
    const char *help;
  };

  const Entry ENTRIES[] = {
      {"wheel_d", &config.wheelD, 0.285f, 0.05f, 2.0f, KIND_FLOAT, "wheel diameter, m"},
      {"enc_ratio", &config.encRatio, 2.0f, 0.1f, 20.0f, KIND_FLOAT, "encoder turns per wheel turn"},
      {"track", &config.track, 0.5397f, 0.1f, 2.0f, KIND_FLOAT,
       "effective distance between the drive wheels, m (measured 0.537, calibrated with 10 turns)"},
      {"enc_dir_l", &config.encDirL, 1.0f, -1.0f, 1.0f, KIND_SIGN, "+1 / -1: left encoder direction"},
      {"enc_dir_r", &config.encDirR, -1.0f, -1.0f, 1.0f, KIND_SIGN, "+1 / -1: right encoder direction"},
      {"filter", &config.filter, (float)FILTER_PLL, 0.0f, (float)(FILTER_COUNT - 1), KIND_INT,
       "speed filter: 0 raw, 1 ref, 2 ema, 3 window, 4 pll"},
      {"ema_tau", &config.emaTau, 0.05f, 0.001f, 1.0f, KIND_FLOAT, "ema filter time constant, s"},
      {"window_s", &config.windowS, 0.05f, 0.005f, 0.3f, KIND_FLOAT, "window filter length, s"},
      {"pll_bw", &config.pllBw, 15.0f, 0.5f, 20.0f, KIND_FLOAT, "pll filter bandwidth, Hz"},
      // Feedforward defaults from the step test with the wheels off the ground
      // (2026-12-01); the position loop makes up for load.
      {"ff_kv_l", &config.ffKvL, 0.34f, 0.0f, 2.0f, KIND_FLOAT, "V: left feedforward, power per m/s"},
      {"ff_kv_r", &config.ffKvR, 0.35f, 0.0f, 2.0f, KIND_FLOAT, "V: right feedforward, power per m/s"},
      {"ff_ks_l", &config.ffKsL, 0.10f, 0.0f, 0.5f, KIND_FLOAT, "V: left friction feedforward, power"},
      {"ff_ks_r", &config.ffKsR, 0.14f, 0.0f, 0.5f, KIND_FLOAT, "V: right friction feedforward, power"},
      {"kv", &config.kv, 0.5f, 0.0f, 5.0f, KIND_FLOAT, "V: power per m/s of speed error"},
      {"kx", &config.kx, 4.0f, 0.0f, 50.0f, KIND_FLOAT, "V: power per m of position error"},
      {"ki", &config.ki, 4.0f, 0.0f, 50.0f, KIND_FLOAT, "V: power per m*s of position error"},
      {"max_err", &config.maxErr, 0.15f, 0.02f, 1.0f, KIND_FLOAT,
       "V: position error (m) that counts as 'can't keep up' after 1 s"},
  };
  const uint8_t ENTRY_COUNT = sizeof(ENTRIES) / sizeof(ENTRIES[0]);

  const char *NVS_NAMESPACE = "config";

  bool valid(const Entry &e, float value)
  {
    if (!isfinite(value) || value < e.min || value > e.max)
    {
      return false;
    }
    if (e.kind == KIND_INT && value != floorf(value))
    {
      return false;
    }
    if (e.kind == KIND_SIGN && value != 1.0f && value != -1.0f)
    {
      return false;
    }
    return true;
  }
}

void configBegin()
{
  Preferences prefs;
  prefs.begin(NVS_NAMESPACE, true);
  for (const Entry &e : ENTRIES)
  {
    float v = prefs.getFloat(e.key, e.def);
    *e.value = valid(e, v) ? v : e.def;
  }
  prefs.end();
}

uint8_t configCount()
{
  return ENTRY_COUNT;
}

const char *configKey(uint8_t index)
{
  return index < ENTRY_COUNT ? ENTRIES[index].key : "";
}

float configValue(uint8_t index)
{
  return index < ENTRY_COUNT ? *ENTRIES[index].value : NAN;
}

int configFind(const char *key)
{
  for (uint8_t i = 0; i < ENTRY_COUNT; i++)
  {
    if (strcasecmp(key, ENTRIES[i].key) == 0)
    {
      return i;
    }
  }
  return -1;
}

ConfigResult configSet(const char *key, float value)
{
  int i = configFind(key);
  if (i < 0)
  {
    return CFG_UNKNOWN_KEY;
  }
  const Entry &e = ENTRIES[i];
  if (!valid(e, value))
  {
    return CFG_OUT_OF_RANGE;
  }
  *e.value = value;
  Preferences prefs;
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putFloat(e.key, value);
  prefs.end();
  return CFG_OK;
}

String configHelp(uint8_t index)
{
  if (index >= ENTRY_COUNT)
  {
    return "";
  }
  const Entry &e = ENTRIES[index];
  return String(e.help) + " (" + String(e.min, 3) + " .. " + String(e.max, 3) +
         ", default " + String(e.def, 3) + ")";
}
