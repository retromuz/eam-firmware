#include "twai_port.h"

bool TwaiPort::begin(uint8_t controllerId, int txPin, int rxPin, int stbPin, uint32_t bitrate,
                     bool listenOnly, const char *tag) {
  _tag = tag;

  // TCAN1044 STB is pulled high (standby) on the board; drive it low for normal
  // transceiver operation.
  pinMode(stbPin, OUTPUT);
  digitalWrite(stbPin, LOW);
  delay(2);

  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT_V2(
      controllerId, static_cast<gpio_num_t>(txPin), static_cast<gpio_num_t>(rxPin),
      listenOnly ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  // The main loop can be away from this queue for a while (a DS2 exchange, a screen
  // redraw); the driver default of 5 frames overflows almost immediately on a busy bus.
  g_config.rx_queue_len = 64;
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  switch (bitrate) {
    case 125000: { twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS(); t_config = t; break; }
    case 250000: { twai_timing_config_t t = TWAI_TIMING_CONFIG_250KBITS(); t_config = t; break; }
    case 500000: break;
    case 1000000: { twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS(); t_config = t; break; }
    default:
      Serial.printf("%s: unsupported bitrate %lu, using 500 kbit/s\n", _tag,
                    static_cast<unsigned long>(bitrate));
      bitrate = 500000;
      break;
  }

  twai_handle_t handle = nullptr;
  if (twai_driver_install_v2(&g_config, &t_config, &f_config, &handle) != ESP_OK) {
    Serial.printf("%s: TWAI driver install failed\n", _tag);
    return false;
  }
  if (twai_start_v2(handle) != ESP_OK) {
    Serial.printf("%s: TWAI driver start failed\n", _tag);
    twai_driver_uninstall_v2(handle);
    return false;
  }

  _handle = handle;
  Serial.printf("%s: TWAI controller %u started (%s, %lu bit/s)\n", _tag, controllerId,
                listenOnly ? "listen-only" : "acknowledging", static_cast<unsigned long>(bitrate));
  return true;
}

bool TwaiPort::receive(twai_message_t &message) {
  if (_handle == nullptr) return false;
  return twai_receive_v2(_handle, &message, 0) == ESP_OK;
}

void TwaiPort::logForSniffing(const twai_message_t &message) {
  if (message.rtr) return;

  uint32_t now = millis();
  int slot = -1;
  for (uint8_t i = 0; i < _trackedCount; i++) {
    if (_trackedIds[i] == message.identifier) {
      slot = i;
      break;
    }
  }

  bool isNew = (slot < 0);
  if (isNew) {
    if (_trackedCount >= MAX_TRACKED_IDS) return;  // tracking table full, drop silently
    slot = _trackedCount++;
    _trackedIds[slot] = message.identifier;
    _trackedLastLogMs[slot] = 0;
  }
  if (!isNew && now - _trackedLastLogMs[slot] < 1000) return;
  _trackedLastLogMs[slot] = now;

  // Sized for the longest line: tag + 29-bit ID + all 8 data bytes.
  char buf[96];
  int n = snprintf(buf, sizeof(buf), "%s id=0x%03lX len=%d data=", _tag,
                   static_cast<unsigned long>(message.identifier), message.data_length_code);
  uint8_t len = message.data_length_code > 8 ? 8 : message.data_length_code;
  for (uint8_t i = 0; i < len && n < static_cast<int>(sizeof(buf)) - 4; i++) {
    n += snprintf(buf + n, sizeof(buf) - n, "%02X ", message.data[i]);
  }
  Serial.println(buf);
}
