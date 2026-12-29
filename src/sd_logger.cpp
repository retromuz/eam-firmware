#include "sd_logger.h"

#include <string.h>

#include "board_config.h"
#include "sd_card.h"
#include "serial_log.h"

// The card runs 4-bit on the ESP32-P4's SDMMC host, slot 0 (sd_card.*). Board V2.4 and
// earlier ran it in SPI mode at ~2 MB/s; see git history for that driver.

bool SdLogger::begin() {
  if (_gate == nullptr) _gate = xSemaphoreCreateMutex();
  if (SD_DEBUG_LOG) routeLogsToSerial();  // SD driver errors -> USB console

  // The socket's card-detect switch (GPIO29) is not used: it proved unreliable. Whether a
  // card is there is decided only by talking to it - here, and then by the probe task.
  bool ok = mount();
  if (!ok) Serial.println("SD: no card (logging unavailable until one is inserted).");
  if (_probeTask == nullptr) {
    xTaskCreatePinnedToCore(probeTaskEntry, "sdProbe", 4096, this, 1, &_probeTask, 0);
  }
  return ok;
}

bool SdLogger::mount(bool quiet) {
  _cardPresent = false;
  // format_if_empty = false - this is the user's card, never auto-format it.
  // Fastest clock first; a speed is only kept if the card mounts and passes the read test.
  const uint32_t speeds[] = {SD_BUS_KHZ, SD_BUS_MID_KHZ, SD_BUS_SLOW_KHZ};
  _busKhz = 0;
  for (uint32_t khz : speeds) {
    if (khz > _busCapKhz) continue;  // lowered by slowDown() after errors with this card
    if (BOARD_LEGACY && khz > SD_SPI_MAX_KHZ) continue;  // SPI mode: 20 MHz at most
    if (!mountCard(khz)) {
      if (!quiet) Serial.printf("SD: card did not mount at %lu MHz%s\n", static_cast<unsigned long>(khz / 1000),
                    khz == SD_BUS_SLOW_KHZ ? "." : ", trying slower.");
      continue;
    }
    if (khz == SD_BUS_SLOW_KHZ || cardReadsOk()) {
      _busKhz = khz;
      break;
    }
    Serial.printf("SD: read test failed at %lu MHz, trying slower.\n",
                  static_cast<unsigned long>(khz / 1000));
    SDCARD.end();
  }
  if (_busKhz == 0) {
    if (!quiet) Serial.println("SD: card answers but could not be mounted (not FAT32 or exFAT?).");
    return false;
  }
  Serial.printf("SD: card present, %s, %llu MB, %s at %.1f MHz.\n", SDCARD.typeName(),
                SDCARD.cardSize() / (1024 * 1024), SDCARD.busName(), SDCARD.busKhz() / 1000.0f);
  if (_busKhz < (BOARD_LEGACY ? SD_SPI_MAX_KHZ : SD_BUS_KHZ)) {
    Serial.printf("SD: slowed down - running at %lu MHz instead of %lu MHz%s.\n",
                  static_cast<unsigned long>(_busKhz / 1000),
                  static_cast<unsigned long>((BOARD_LEGACY ? SD_SPI_MAX_KHZ : SD_BUS_KHZ) / 1000),
                  _busCapKhz < SD_BUS_KHZ ? " (after errors with this card)" : "");
  }
  _cardPresent = true;
  return true;
}

bool SdLogger::tryMount(bool *attempted) {
  if (attempted != nullptr) *attempted = false;
  if (_cardPresent || _usbShared) return _cardPresent;
  uint32_t now = millis();
  if (_lastTryMountMs != 0 && now - _lastTryMountMs < SD_TRY_MOUNT_INTERVAL_MS) return false;
  if (attempted != nullptr) *attempted = true;
  _lastTryMountMs = now;
  if (!lockCard(200)) return false;  // the probe, a remount or the USB drive has the card
  SDCARD.end();
  bool ok = mount(/*quiet=*/true);
  unlockCard();
  if (!ok) Serial.println("SD: no card answered.");
  return ok;
}

// Background task (core 0, low priority), so the screen never waits on it. Every
// SD_PROBE_INTERVAL_MS:
//   - no card mounted: try to mount one (a card was inserted);
//   - card mounted: read sector 0; if that fails twice running, the card is gone
//     (taken out) and pollCard() unmounts it on the main loop.
// Not while the card is shared over USB (the host has it; when it lets go the remount
// finds out). Mounting takes the card gate exclusively; the read check takes it shared,
// so it runs alongside a playing video, the Wi-Fi page or logging.
void SdLogger::probeTaskEntry(void *arg) { static_cast<SdLogger *>(arg)->probeLoop(); }

void SdLogger::probeLoop() {
  alignas(64) static uint8_t sector[512];  // DMA read: whole cache lines
  uint8_t failsInRow = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(SD_PROBE_INTERVAL_MS));
    if (_usbShared || _pendingUnmount) {
      failsInRow = 0;
      continue;
    }
    if (!_cardPresent) {
      failsInRow = 0;
      if (!lockCard(0)) continue;
      SDCARD.end();
      bool ok = mount(/*quiet=*/true);
      unlockCard();
      if (ok) {
        Serial.println("SD: card inserted.");
        _probeFound = true;
      }
      continue;
    }
    if (!lockCardShared(0)) continue;
    bool ok = SDCARD.readRAW(sector, 0);
    unlockCardShared();
    if (ok) {
      failsInRow = 0;
    } else if (++failsInRow >= 2) {
      failsInRow = 0;
      Serial.println("SD: card not answering - taken out?");
      _probeLost = true;
    }
  }
}

bool SdLogger::pollCard() {
  bool changed = false;
  if (_probeFound) {
    _probeFound = false;
    changed = true;
  }
  if (_probeLost) {
    _probeLost = false;
    _pendingUnmount = true;
    _busCapKhz = SD_BUS_KHZ;  // a new card gets the full speed ladder again
  }

  if (_pendingUnmount) {
    // The card is already gone: stop using it straight away. Rows written since it was
    // pulled out are lost; the file on the card ends at the last row that reached it.
    if (_logging) {
      _file.close();
      _logging = false;
      Serial.printf("SD: logging stopped, card removed (log_%04u.csv).\n", _fileIndex);
      changed = true;
    }
    if (_cardPresent) {
      _cardPresent = false;
      changed = true;
    }
    if (_usbShared) {
      // UsbDrive sees cardPresent() go false, stops sharing and remounts, which finds
      // no card. Nothing more to do here.
      _pendingUnmount = false;
    } else if (lockCard(0)) {  // waits for a Wi-Fi request in progress to give up
      SDCARD.end();
      unlockCard();
      _pendingUnmount = false;
    }
  }
  return changed;
}

bool SdLogger::mountCard(uint32_t khz) {
  // Open at once at most: the log, a video or photo, a Wi-Fi download, settings markers.
  return SDCARD.begin(khz, /*maxOpenFiles=*/8);
}

// Reads SD_SPEED_TEST_SECTORS sectors spread evenly over the card, each twice. Every
// read must succeed (the SD library checks each block's CRC) and both copies must match.
// Catches a clock the card or the board's wiring can't keep up with before it is used for
// logging or the USB drive.
bool SdLogger::cardReadsOk() {
  // DMA reads: whole cache lines, so the driver needn't bounce them.
  alignas(64) static uint8_t first[512];
  alignas(64) static uint8_t second[512];
  if (SDCARD.sectorSize() != sizeof(first)) return true;  // unusual card: nothing to compare
  uint32_t sectors = SDCARD.numSectors();
  if (sectors == 0) return false;
  uint32_t step = sectors / SD_SPEED_TEST_SECTORS;
  if (step == 0) step = 1;
  for (uint32_t i = 0; i < SD_SPEED_TEST_SECTORS && i * step < sectors; i++) {
    uint32_t sector = i * step;
    if (!SDCARD.readRAW(first, sector) || !SDCARD.readRAW(second, sector)) return false;
    if (memcmp(first, second, sizeof(first)) != 0) return false;
  }
  return true;
}

bool SdLogger::slowDown() {
  const uint32_t speeds[] = {SD_BUS_MID_KHZ, SD_BUS_SLOW_KHZ};
  uint32_t from = _busKhz;
  bool unmounted = false;
  for (uint32_t khz : speeds) {
    if (khz >= from) continue;
    SDCARD.end();
    unmounted = true;
    if (mountCard(khz)) {
      _busKhz = khz;
      _busCapKhz = khz;
      Serial.printf("SD: errors at %lu MHz - slowed down to %lu MHz (kept until the card is "
                    "removed).\n",
                    static_cast<unsigned long>(from / 1000),
                    static_cast<unsigned long>(_busKhz / 1000));
      return true;
    }
    Serial.printf("SD: card did not mount at %lu MHz.\n", static_cast<unsigned long>(khz / 1000));
  }
  Serial.printf("SD: errors at %lu MHz and no slower clock left.\n",
                static_cast<unsigned long>(from / 1000));
  if (unmounted && !mountCard(from)) {
    // Every slower mount failed and the old clock won't mount either.
    _busKhz = 0;
    _cardPresent = false;
  }
  return false;
}

fs::FS &SdLogger::cardFs() { return SDCARD; }

bool SdLogger::lockCard(uint32_t timeoutMs) {
  if (_gate == nullptr) return false;
  uint32_t start = millis();
  if (xSemaphoreTake(_gate, pdMS_TO_TICKS(timeoutMs)) != pdTRUE) return false;
  // Holding the gate keeps new shared users out; wait for the current ones to finish.
  while (__atomic_load_n(&_sharedUsers, __ATOMIC_SEQ_CST) > 0) {
    if (millis() - start >= timeoutMs) {
      xSemaphoreGive(_gate);
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  return true;
}

void SdLogger::unlockCard() {
  if (_gate != nullptr) xSemaphoreGive(_gate);
}

bool SdLogger::lockCardShared(uint32_t timeoutMs) {
  if (_gate == nullptr) return false;
  // Passing through the gate: no exclusive user right now (and none can start until the
  // count is up, since they take the gate before checking it). Another shared user may be
  // passing through at the same moment, so even a "don't wait" call waits a few ms.
  uint32_t waitMs = timeoutMs < 20 ? 20 : timeoutMs;
  if (xSemaphoreTake(_gate, pdMS_TO_TICKS(waitMs)) != pdTRUE) return false;
  __atomic_add_fetch(&_sharedUsers, 1, __ATOMIC_SEQ_CST);
  xSemaphoreGive(_gate);
  return true;
}

void SdLogger::unlockCardShared() {
  if (__atomic_load_n(&_sharedUsers, __ATOMIC_SEQ_CST) > 0) {
    __atomic_sub_fetch(&_sharedUsers, 1, __ATOMIC_SEQ_CST);
  }
}

String SdLogger::activeLogName() const {
  if (!_logging) return String();
  return String(_activeName);
}

bool SdLogger::remount() {
  if (_logging) return _cardPresent;
  SDCARD.end();
  return mount();
}

bool SdLogger::start(const char *stamp) {
  if (_logging) return true;
  if (_usbShared) {
    Serial.println("SD: card is shared over USB - eject the drive on the computer first.");
    return false;
  }
  if (!_cardPresent) {
    Serial.println("SD: logging start requested but no card is present.");
    return false;
  }

  // Next number: one above the highest log_NNNN... on the card, so numbers keep counting
  // up in the order the logs were made even when the names also carry a date.
  uint16_t highest = 0;
  File root = SDCARD.open("/");
  if (root && root.isDirectory()) {
    File f = root.openNextFile();
    while (f) {
      const char *name = f.name();
      const char *slash = strrchr(name, '/');
      if (slash != nullptr) name = slash + 1;
      unsigned number = 0;
      if (!f.isDirectory() && strncmp(name, "log_", 4) == 0 &&
          sscanf(name + 4, "%4u", &number) == 1 && number > highest &&
          number <= SD_MAX_LOG_FILES) {
        highest = static_cast<uint16_t>(number);
      }
      f.close();
      f = root.openNextFile();
    }
  }
  if (root) root.close();

  uint16_t chosen = highest + 1;
  if (chosen > SD_MAX_LOG_FILES) {
    // Every number is used - reuse the last one rather than silently refusing to log.
    // With a stamp the name is still new; without one log_9999.csv is overwritten.
    chosen = SD_MAX_LOG_FILES;
    Serial.println("SD: log file numbers exhausted, reusing the last one.");
  }

  if (stamp != nullptr && stamp[0] != '\0') {
    snprintf(_activeName, sizeof(_activeName), "log_%04u_%s.csv", chosen, stamp);
  } else {
    snprintf(_activeName, sizeof(_activeName), "log_%04u.csv", chosen);
  }
  char path[sizeof(_activeName) + 1];
  snprintf(path, sizeof(path), "/%s", _activeName);

  _file = SDCARD.open(path, FILE_WRITE);
  if (!_file) {
    Serial.printf("SD: failed to open %s for writing.\n", path);
    return false;
  }

  _fileIndex = chosen;
  _logging = true;
  Serial.printf("SD: logging started -> %s\n", path);
  return true;
}

void SdLogger::stop() {
  if (!_logging) return;
  _file.flush();
  _file.close();
  _logging = false;
  Serial.printf("SD: logging stopped (%s).\n", _activeName);
}

bool SdLogger::toggle() {
  if (_logging) {
    stop();
  } else {
    start();
  }
  return _logging;
}

void SdLogger::beginRow() { _fieldWrittenThisRow = false; }

void SdLogger::writeSeparatorIfNeeded() {
  if (_fieldWrittenThisRow) _file.print(',');
  _fieldWrittenThisRow = true;
}

void SdLogger::field(const char *value) {
  if (!_logging) return;
  writeSeparatorIfNeeded();
  _file.print(value);
}

void SdLogger::field(float value, uint8_t decimals) {
  if (!_logging) return;
  writeSeparatorIfNeeded();
  _file.print(value, decimals);
}

void SdLogger::field(int32_t value) {
  if (!_logging) return;
  writeSeparatorIfNeeded();
  _file.print(value);
}

void SdLogger::field(uint32_t value) {
  if (!_logging) return;
  writeSeparatorIfNeeded();
  _file.print(value);
}

void SdLogger::field(bool value) {
  if (!_logging) return;
  writeSeparatorIfNeeded();
  _file.print(value ? '1' : '0');
}

void SdLogger::emptyField() {
  if (!_logging) return;
  writeSeparatorIfNeeded();
}

void SdLogger::endRow() {
  if (!_logging) return;
  _file.println();
  _file.flush();  // sample rate is ~1.4 Hz, so flushing every row is cheap insurance
                   // against losing the tail of a log on sudden power loss
}
