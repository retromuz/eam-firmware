#include "io_power.h"

#include <Arduino.h>

#include "board_config.h"
#include "esp_ldo_regulator.h"

bool setIoSupplyVoltage() {
  esp_ldo_channel_config_t config = {};
  config.chan_id = IO_LDO_CHANNEL;
  config.voltage_mv = IO_LDO_VOLTAGE_MV;

  // The handle is kept for the life of the firmware: releasing it would let the
  // regulator drop back to its default.
  static esp_ldo_channel_handle_t channel = nullptr;
  esp_err_t err = esp_ldo_acquire_channel(&config, &channel);
  if (err != ESP_OK) {
    Serial.printf("IO supply: could not set LDO channel %d to %d mV (error %d) - GPIO39-48 "
                  "stay at the 1.8 V default\n",
                  IO_LDO_CHANNEL, IO_LDO_VOLTAGE_MV, static_cast<int>(err));
    return false;
  }
  return true;
}
