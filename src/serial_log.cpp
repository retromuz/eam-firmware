#include "serial_log.h"

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>

#include <algorithm>

#include "esp_log.h"

namespace {
int usbLogVprintf(const char *format, va_list args) {
  char line[256];
  int length = vsnprintf(line, sizeof(line), format, args);
  if (length > 0) {
    size_t n = std::min(static_cast<size_t>(length), sizeof(line) - 1);
    Serial.write(reinterpret_cast<const uint8_t *>(line), n);
  }
  return length;
}
}  // namespace

void routeLogsToSerial() {
  static bool enabled = false;
  if (enabled) return;
  enabled = true;
  Serial.setDebugOutput(true);              // Arduino core log_x()/ets_printf() -> USB
  esp_log_set_vprintf(usbLogVprintf);       // ESP-IDF ESP_LOGx() -> USB
  esp_log_level_set("*", ESP_LOG_VERBOSE);  // capped at the libraries' built-in level
  Serial.println("Debug: ESP-IDF and core error logs now go to this console.");
}
