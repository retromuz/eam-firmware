#include "upload_reset.h"

#include <Arduino.h>

#include "esp_system.h"
#include "soc/lp_system_reg.h"
#include "soc/soc.h"

#if ARDUINO_USB_MODE == 0 && ARDUINO_USB_CDC_ON_BOOT
#define UPLOAD_RESET_USB_CDC 1
#endif

namespace {
volatile bool downloadRequested = false;

#ifdef UPLOAD_RESET_USB_CDC
// Runs in the USB event task: only sets a flag, loop() does the rest.
void onCdcEvent(void *, esp_event_base_t, int32_t eventId, void *eventData) {
  if (eventId != ARDUINO_USB_CDC_LINE_CODING_EVENT || eventData == nullptr) return;
  const auto *event = static_cast<const arduino_usb_cdc_event_data_t *>(eventData);
  if (event->line_coding.bit_rate == 1200) downloadRequested = true;
}
#endif
}  // namespace

void uploadResetBegin() {
  // Normally the ROM clears this itself; clearing it here as well is harmless.
  REG_CLR_BIT(LP_SYSTEM_REG_SYS_CTRL_REG, LP_SYSTEM_REG_FORCE_DOWNLOAD_BOOT);
#ifdef UPLOAD_RESET_USB_CDC
  // The core's own 1200-baud handling does nothing on the P4 and, while enabled, also
  // swallows the line-coding event. Turn it off so the event reaches onCdcEvent().
  Serial.enableReboot(false);
  Serial.onEvent(ARDUINO_USB_CDC_LINE_CODING_EVENT, onCdcEvent);
#endif
}

void uploadResetService(void (*beforeRestart)()) {
  if (!downloadRequested) return;
  Serial.println("USB: upload requested - restarting into the ROM download mode.");
  if (beforeRestart != nullptr) beforeRestart();
  delay(20);
  REG_SET_BIT(LP_SYSTEM_REG_SYS_CTRL_REG, LP_SYSTEM_REG_FORCE_DOWNLOAD_BOOT);
  esp_restart();
}
