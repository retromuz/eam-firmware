// Lets `make upload` (PlatformIO) restart the running board into the ESP32-P4 ROM's USB
// download mode, so the BOOT button is only needed for the very first flash or after a
// crash.
//
// How: PlatformIO opens the USB serial port at 1200 baud and closes it again
// (board_upload.use_1200bps_touch in platformio.ini), then waits for the ROM's port to
// appear (board_upload.wait_for_upload_port). The Arduino core is meant to do the
// restart itself when it sees 1200 baud, but in core 3.3.x usb_persist_restart() only
// does anything on the ESP32-S2/S3. On the P4 it is a no-op, which is why the port
// stopped answering uploads. So this module watches for the 1200-baud request, sets the
// P4's "force download boot" bit (LP_SYSTEM_REG_FORCE_DOWNLOAD_BOOT, kept across a
// software reset) and restarts. The ROM then enters download mode as if BOOT were held.
#pragma once

// Call once in setup(), right after Serial.begin().
void uploadResetBegin();

// Call from loop() and the DS2 idle hook. If a host has asked for download mode, runs
// `beforeRestart` (close files etc.) and restarts into the ROM bootloader; it does not
// return in that case. Otherwise returns immediately.
void uploadResetService(void (*beforeRestart)());
