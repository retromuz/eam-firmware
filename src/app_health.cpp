#include "app_health.h"

#include "board_config.h"
#include "esp_heap_caps.h"
#include "esp_ota_ops.h"

// Tells the Arduino core not to confirm a new firmware at boot (esp32-hal-misc.c):
// appHealthUpdate() does it once the firmware has proved itself.
extern "C" bool verifyRollbackLater() { return true; }

namespace {
bool onTrial = false;
}  // namespace

void appHealthBegin() {
  const esp_partition_t *running = esp_ota_get_running_partition();
  esp_ota_img_states_t state;
  onTrial = running != nullptr && esp_ota_get_state_partition(running, &state) == ESP_OK &&
            state == ESP_OTA_IMG_PENDING_VERIFY;
  if (onTrial) {
    Serial.printf("Boot: new firmware on trial - confirmed after %lu s of normal running; a "
                  "restart before then goes back to the previous version.\n",
                  static_cast<unsigned long>(APP_CONFIRM_AFTER_MS / 1000));
  }
  const esp_partition_t *bad = esp_ota_get_last_invalid_partition();
  if (bad != nullptr) {
    Serial.printf("Boot: the firmware last installed in %s didn't run properly and was rolled "
                  "back.\n", bad->label);
  }
}

namespace {
void confirm(const char *why) {
  onTrial = false;
  esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
  if (err == ESP_OK) {
    Serial.printf("Boot: new firmware %s - confirmed.\n", why);
  } else {
    Serial.printf("Boot: couldn't confirm the new firmware (%s).\n", esp_err_to_name(err));
  }
}
}  // namespace

void appHealthUpdate(uint32_t nowMs) {
  if (!onTrial || nowMs < APP_CONFIRM_AFTER_MS) return;
  confirm("running normally");
}

void appHealthConfirmNow(const char *why) {
  if (onTrial) confirm(why);
}

void logInternalRam(const char *when) {
  size_t freeBytes = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
  size_t lowest = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
  Serial.printf("RAM: %s - internal %u KB free (largest block %u KB, lowest so far %u KB), "
                "PSRAM %u KB free.\n",
                when, static_cast<unsigned>(freeBytes / 1024), static_cast<unsigned>(largest / 1024),
                static_cast<unsigned>(lowest / 1024),
                static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
  if (freeBytes < INTERNAL_RAM_WARN_BYTES) {
    Serial.printf("RAM: WARNING - internal RAM below %u KB: video and Bluetooth may fail.\n",
                  static_cast<unsigned>(INTERNAL_RAM_WARN_BYTES / 1024));
  }
}
