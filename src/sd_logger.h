// SD card CSV data logger, using the carrier board's card slot (4-bit SDMMC, slot 0 - see
// sd_card.h and the SD section of board_config.h). Deliberately generic: this class only
// knows how to mount the card, pick a fresh numbered file, and stream comma-separated
// fields/rows to it. It has no idea what a "DME signal" or "I-Bus frame" is - main.cpp
// owns the actual CSV schema (column names/order), keeping this module reusable and the
// bus-specific code in one place.
//
// Logging always starts OFF. begin() only mounts the card and reports whether one is
// present; nothing is ever auto-started based on persisted state, so a reset or power
// cycle can never silently resume a previous session - the user must use the button
// (long press, then "SD logging" in the settings overlay) every time they want to log.
#pragma once

#include <Arduino.h>

#include <FS.h>

#include "board_config.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

class SdLogger {
 public:
  // Mounts the card (4-bit SDMMC, slot 0) if one answers and starts the probe task that
  // notices a card going in or out (the socket's detect switch is not used - it proved
  // unreliable). Returns true if a card is mounted; logging is NOT started either way.
  bool begin();

  // Call from loop(). Acts on what the probe task found (SD_PROBE_INTERVAL_MS): a card
  // that has mounted, or one that stopped answering (taken out) - logging stops and it is
  // unmounted. Returns true when cardPresent() or isLogging() changed, so the caller can
  // redraw (and reload what the card remembers).
  bool pollCard();

  // The mounted card's file system, for other modules that read it (wifi_portal.*).
  fs::FS &cardFs();

  // "Who may use the card" gate, in two kinds:
  //   - lockCard(): exclusive - the USB drive (which hands the raw card to a computer),
  //     unmounting/remounting, the card markers. Waits (up to timeoutMs) for shared users
  //     to finish and keeps new ones out. The task that locked must be the one that
  //     unlocks.
  //   - lockCardShared(): any number at once - the video player, the photo slideshow and
  //     the Wi-Fi page read the card side by side (FatFs is safe across tasks); only an
  //     exclusive user is kept out. Any task may unlockCardShared().
  // Logging takes neither: logging and USB sharing already exclude each other. Both
  // return false if the card could not be had within timeoutMs.
  bool lockCard(uint32_t timeoutMs);
  void unlockCard();
  bool lockCardShared(uint32_t timeoutMs);
  void unlockCardShared();

  // Name (without the leading '/') of the file being written, e.g. "log_0007.csv" or
  // "log_0007_2026-11-21_1749.csv", or "" when not logging.
  String activeLogName() const;

  bool cardPresent() const { return _cardPresent; }
  bool isLogging() const { return _logging; }
  uint16_t fileIndex() const { return _fileIndex; }

  // Unmounts and remounts the card. Used after the card has been shared over USB, so
  // cached file-system data the host may have changed is dropped. Does nothing while
  // logging. Returns cardPresent() (false if the socket is now empty).
  bool remount();

  // No card mounted: try to mount one now rather than waiting for the probe task (the
  // video and photo pages, "SD logging" and a computer plugged in over USB call it). At
  // most once per SD_TRY_MOUNT_INTERVAL_MS (*attempted = false when it didn't try for that
  // reason); does nothing while shared over USB. Returns cardPresent().
  bool tryMount(bool *attempted = nullptr);

  // Bus clock the card was mounted with, in kHz (0 when not mounted).
  uint32_t busKhz() const { return _busKhz; }

  // Drops the card to the next slower clock (SD_BUS_MID_KHZ, then SD_BUS_SLOW_KHZ) and
  // remounts it there, e.g. after write errors the mount-time read test can't catch. The
  // lower clock is kept for later remounts until the card is removed. Returns false if
  // already at the slowest clock or the card won't mount. Caller must have exclusive use
  // of the card (UsbDrive calls it with its card mutex held).
  bool slowDown();

  // Set by UsbDrive while the card is handed to a USB host; start() refuses to log then.
  void setUsbShared(bool shared) { _usbShared = shared; }
  bool usbShared() const { return _usbShared; }
  // Set by UsbDrive while a USB host is connected and waiting for the card: the video
  // page, which otherwise holds the card gate for as long as it plays, pauses and lets go.
  void setUsbWaiting(bool waiting) { _usbWaiting = waiting; }
  bool usbWaiting() const { return _usbWaiting; }

  // Starts logging to a new file if a card is present and logging isn't already running.
  // Files are numbered one higher than the highest log_NNNN* already on the card
  // (log_0001.csv, log_0002.csv, ...). `stamp`, if given (e.g. "2026-11-21_1749" from
  // car_clock.*), is added to the name: log_0007_2026-11-21_1749.csv. Returns false
  // (no-op) if there's no card or the file couldn't be opened. Caller still needs to
  // write the header row itself.
  bool start(const char *stamp = nullptr);

  // Flushes and closes the current log file. Safe to call even if not logging.
  void stop();

  // Toggle helper: stops if logging, otherwise attempts to start.
  // Returns the resulting isLogging() state.
  bool toggle();

  // Row-building API: call beginRow(), then one field() per column (in a fixed order
  // matching the header row main.cpp wrote at start()), then endRow(). No-ops if not
  // currently logging, so callers don't need to guard every call with isLogging().
  void beginRow();
  void field(const char *value);
  void field(float value, uint8_t decimals = 2);
  void field(int32_t value);
  void field(uint32_t value);
  void field(bool value);
  void emptyField();  // blank column, e.g. a signal that's currently unavailable
  void endRow();

 private:
  void writeSeparatorIfNeeded();

  fs::File _file;
  volatile bool _cardPresent = false;
  bool _logging = false;
  bool _usbShared = false;
  volatile bool _usbWaiting = false;
  bool mount(bool quiet = false);  // quiet: no line per failed clock (retries)
  static void probeTaskEntry(void *arg);
  void probeLoop();
  bool mountCard(uint32_t khz);
  uint32_t _lastTryMountMs = 0;  // last tryMount() attempt
  bool cardReadsOk();  // read test after mounting at a new clock
  uint32_t _busKhz = 0;  // clock the card is mounted at
  uint32_t _busCapKhz = SD_BUS_KHZ;  // highest clock to try; lowered by slowDown()

  volatile bool _pendingUnmount = false;
  TaskHandle_t _probeTask = nullptr;
  volatile bool _probeFound = false;  // the probe mounted a card (pollCard() reports it)
  volatile bool _probeLost = false;   // the probe found the card gone (pollCard() unmounts)
  SemaphoreHandle_t _gate = nullptr;  // held by exclusive users, briefly by shared ones
  volatile int32_t _sharedUsers = 0;  // lockCardShared() holders (changed under _gate / atomically)
  uint16_t _fileIndex = 0;
  char _activeName[48] = "";
  bool _fieldWrittenThisRow = false;
};
