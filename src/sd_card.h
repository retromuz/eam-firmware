// The SD card on the ESP32-P4's SDMMC host, slot 0, 4-bit (board V2.5 on) - or, on V2.2-V2.4
// boards (BOARD_LEGACY), in SPI mode on SPI2 (SD_SPI_* pins in board_config.h).
//
// Slot 0 has fixed pins (IO_MUX only): CLK GPIO43, CMD GPIO44, DAT0..DAT3 GPIO39..42.
// Slot 1 belongs to the ESP32-C6 (ESP-Hosted Wi-Fi over SDIO, GPIO14-19); the two slots
// share one host controller, so this code initialises and releases only slot 0
// (sdmmc_host_deinit_slot) and ESP-Hosted only slot 1 - neither tears down the other.
//
// The Arduino core's SD_MMC library isn't used: on the generic esp32-p4 board it switches
// GPIO45 as a card power pin (display line B3 here) and takes over LDO channel 4 (the
// GPIO39-48 supply, set to 3.3 V by io_power.*). The card is powered from 3V3_PERIPH and
// has external 10k pull-ups on CMD and DAT0-3.
//
// SDCARD is an fs::FS like the Arduino SD objects, plus the raw-sector calls the USB drive
// needs. The file system is FAT32 or exFAT (src/fatfs_exfat/).
#pragma once

#include <Arduino.h>
#include <FS.h>

#include "sd_protocol_types.h"  // sdmmc_card_t

class SdmmcCard : public fs::FS {
 public:
  SdmmcCard();
  // Initialises slot 0 at `khz` (e.g. 40000 = high speed, 20000 = default speed) and
  // mounts the card's FAT file system at "/sdcard". Never formats. Returns false (and
  // leaves the slot released) if there is no card, it doesn't answer or won't mount.
  bool begin(uint32_t khz, uint8_t maxOpenFiles = 8);
  void end();
  bool mounted() const { return _card != nullptr; }

  uint64_t cardSize() const;     // bytes
  uint32_t numSectors() const;   // raw sectors on the card
  uint32_t sectorSize() const;   // normally 512
  uint32_t busKhz() const;       // the clock actually running on the bus (0 = unmounted)
  const char *typeName() const;  // "SDHC/SDXC", "SDSC", "MMC" or "none"
  const char *busName() const;   // "4-bit SDMMC" or "SPI mode"
  uint8_t drive() const { return _drive; }  // FatFs drive number (disk_read/disk_write)
  sdmmc_card_t *card() const { return _card; }  // driver handle (nullptr = unmounted)

  // One raw sector through FatFs's disk layer (the same path the file system uses).
  bool readRAW(uint8_t *buffer, uint32_t sector);
  bool writeRAW(const uint8_t *buffer, uint32_t sector);

 private:
  sdmmc_card_t *_card = nullptr;
  uint8_t _drive = 0xFF;
};

extern SdmmcCard SDCARD;
