// Firmware that doesn't run properly goes back to the previous version by itself.
//
// After an update (from the SD card or the phone) the bootloader starts the new firmware
// "on trial" (ESP-IDF app rollback, CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE). The Arduino
// core would confirm it at once; here verifyRollbackLater() defers that, and
// appHealthUpdate() confirms it only after APP_CONFIRM_AFTER_MS of normal running (loop()
// going round, pages drawing). If it crashes or hangs (the watchdog restarts it) before
// then, the bootloader marks it bad and starts the previous firmware again, so a broken
// release can't leave a unit stuck. A restart for any other reason in that window (the
// ignition switched off) also goes back; the update then simply shows as available again.
// Firmware put on with `make upload` isn't on trial: the tool resets the boot choice.
#pragma once

#include <Arduino.h>

// setup(): logs whether this firmware is on trial, and an update that was rolled back.
void appHealthBegin();
// loop(): confirms the firmware once it has run normally for APP_CONFIRM_AFTER_MS.
void appHealthUpdate(uint32_t nowMs);
// Confirms a firmware on trial at once (nothing if it isn't on trial), before a restart the
// firmware asks for itself - display setup's - which would otherwise roll it back.
void appHealthConfirmNow(const char *why);
// Logs free internal RAM (the scarce kind: the H.264 decoder, DMA and task stacks need it)
// with `when`, and warns when it's below INTERNAL_RAM_WARN_BYTES.
void logInternalRam(const char *when);
