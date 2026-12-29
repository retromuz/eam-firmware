#include "sd_card.h"

#include "diskio.h"
#include "diskio_sdmmc.h"
#include "driver/sdmmc_host.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "sdmmc_lock.h"
#include "vfs_api.h"

namespace {
constexpr const char *MOUNT_POINT = "/sdcard";
}

SdmmcCard::SdmmcCard() : fs::FS(fs::FSImplPtr(new VFSImpl())) {}

bool SdmmcCard::begin(uint32_t khz, uint8_t maxOpenFiles) {
  if (_card != nullptr) end();

  sdmmc_host_t host = SDMMC_HOST_DEFAULT();
  host.slot = SDMMC_HOST_SLOT_0;
  // 4-bit only (8-bit would also claim GPIO45-48, the display's blue lines). DEINIT_ARG
  // makes unmounting release only this slot, not the host the C6 also uses.
  host.flags = SDMMC_HOST_FLAG_4BIT | SDMMC_HOST_FLAG_1BIT | SDMMC_HOST_FLAG_DEINIT_ARG;
  host.max_freq_khz = static_cast<int>(khz);

  // Slot 0 is routed through IO_MUX: its pins are fixed and must be left unset here
  // (0, not GPIO_NUM_NC - the driver tests them with !pin; Arduino's SD_MMC does the same).
  sdmmc_slot_config_t slot = {};
  slot.cd = SDMMC_SLOT_NO_CD;  // card detect is read by SdLogger (GPIO29)
  slot.wp = SDMMC_SLOT_NO_WP;
  slot.width = 4;
  slot.flags = 0;  // external pull-ups (R30-R34)

  esp_vfs_fat_sdmmc_mount_config_t mount = {};
  mount.format_if_mount_failed = false;  // the user's card: never format it
  mount.max_files = maxOpenFiles;
  mount.allocation_unit_size = 0;
  mount.disk_status_check_enable = false;

  sdmmc_card_t *card = nullptr;
  // The whole mount (slot set-up, card init at changing clocks, FAT) in one go, so the
  // ESP32-C6 link on slot 1 never transfers in between (sdmmc_lock.h).
  sdmmcBusLock();
  esp_err_t err = esp_vfs_fat_sdmmc_mount(MOUNT_POINT, &host, &slot, &mount, &card);
  sdmmcBusUnlock();
  if (err != ESP_OK) {
    log_e("SD card mount failed: %s", esp_err_to_name(err));
    return false;
  }
  _card = card;
  _drive = ff_diskio_get_pdrv_card(card);
  _impl->mountpoint(MOUNT_POINT);
  return true;
}

void SdmmcCard::end() {
  if (_card == nullptr) return;
  _impl->mountpoint(nullptr);
  sdmmcBusLock();
  esp_vfs_fat_sdcard_unmount(MOUNT_POINT, _card);
  sdmmcBusUnlock();
  _card = nullptr;
  _drive = 0xFF;
}

uint64_t SdmmcCard::cardSize() const {
  if (_card == nullptr) return 0;
  return static_cast<uint64_t>(_card->csd.capacity) * _card->csd.sector_size;
}

uint32_t SdmmcCard::numSectors() const { return _card ? static_cast<uint32_t>(_card->csd.capacity) : 0; }

uint32_t SdmmcCard::sectorSize() const { return _card ? static_cast<uint32_t>(_card->csd.sector_size) : 0; }

uint32_t SdmmcCard::busKhz() const { return _card ? static_cast<uint32_t>(_card->real_freq_khz) : 0; }

const char *SdmmcCard::typeName() const {
  if (_card == nullptr) return "none";
  if (_card->is_mmc) return "MMC";
  return (_card->ocr & SD_OCR_SDHC_CAP) ? "SDHC/SDXC" : "SDSC";
}

bool SdmmcCard::readRAW(uint8_t *buffer, uint32_t sector) {
  return _card != nullptr && disk_read(_drive, buffer, sector, 1) == RES_OK;
}

bool SdmmcCard::writeRAW(const uint8_t *buffer, uint32_t sector) {
  return _card != nullptr && disk_write(_drive, buffer, sector, 1) == RES_OK;
}

SdmmcCard SDCARD;
