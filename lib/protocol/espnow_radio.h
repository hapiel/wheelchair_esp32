#pragma once

// Radio setup for the ESP-NOW link, shared by both firmwares so the two ends
// can never be configured differently. Like protocol.h: after changing this,
// upload BOTH boards (a long-range radio and a normal one can't hear each other).

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include "protocol.h"

// 80 = 20 dBm (unit is 0.25 dBm): the chip's maximum and the EU 2.4 GHz limit.
static const int8_t ESPNOW_TX_POWER_QDBM = 80;

// Brings up the radio in station mode without joining any network, on the
// fixed channel, in Espressif long-range (LR) mode, and starts ESP-NOW.
// Returns false if anything failed; the caller should not drive then.
inline bool espnowRadioBegin()
{
  // Keep these settings in RAM only, so maintenance mode's normal WiFi AP is
  // never affected by the long-range setting.
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // Modem sleep delays incoming packets by up to a few hundred ms, which
  // would trip the link timeout.
  bool ok = esp_wifi_set_ps(WIFI_PS_NONE) == ESP_OK;

  // Long-range mode: much lower data rate, much better receiver sensitivity.
  // Control packets are tiny, so the low rate costs nothing.
  ok &= esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR) == ESP_OK;
  ok &= esp_wifi_set_max_tx_power(ESPNOW_TX_POWER_QDBM) == ESP_OK;

  esp_wifi_set_promiscuous(true);
  ok &= esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) == ESP_OK;
  esp_wifi_set_promiscuous(false);

  // Send ESP-NOW frames at the most robust long-range rate (default is 1 Mbps).
  ok &= esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_LORA_250K) == ESP_OK;

  return ok && esp_now_init() == ESP_OK;
}
