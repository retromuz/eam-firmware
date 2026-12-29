#include "sd_card.h"

#include "board_config.h"
#include "diskio.h"
#include "diskio_sdmmc.h"
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "sdmmc_lock.h"
#include "vfs_api.h"

namespace {
constexpr const char *MOUNT_POINT = "/sdcard";
spi_host_device_t spiHost = SPI2_HOST;  // V2.2-V2.4 boards (SPI mode); SPI3 if SPI2 is taken
bool spiBusUp = false;

// Prints a failed step once, not again on every probe until something else happens.
void reportSpi(const char *step, esp_err_t err) {
  static const char *lastStep = nullptr;
  static esp_err_t lastErr = ESP_OK;
  if (err == ESP_OK) {
    lastStep = nullptr;
    lastErr = ESP_OK;
    return;
  }
  if (step == lastStep && err == lastErr) return;
  lastStep = step;
  lastErr = err;
  Serial.printf("SD: SPI mode - %s failed: %s\n", step, esp_err_to_name(err));
}

// V2.2-V2.4 boards: the card in SPI mode (SD_SPI_* pins) on SPI2, or SPI3 if SPI2 is in use.
esp_err_t mountSpi(uint32_t khz, const esp_vfs_fat_sdmmc_mount_config_t &mount, sdmmc_card_t **card) {
  if (!spiBusUp) {
    // GPIO24 (CS) is a USB-Serial-JTAG pad and GPIO27 (SCK) a USB OTG1.1 pad. The SPI
    // driver only routes signals through the GPIO matrix; it doesn't take a pad from a USB
    // PHY. gpio_reset_pin() (gpio_config()) does, so every SD pin goes through it first.
    for (int pin : {SD_SPI_SCK_PIN, SD_SPI_MOSI_PIN, SD_SPI_MISO_PIN, SD_SPI_CS_PIN}) {
      gpio_reset_pin(static_cast<gpio_num_t>(pin));
    }
    spi_bus_config_t bus = {};
    bus.mosi_io_num = SD_SPI_MOSI_PIN;
    bus.miso_io_num = SD_SPI_MISO_PIN;
    bus.sclk_io_num = SD_SPI_SCK_PIN;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 4096;
    // ESP_ERR_INVALID_STATE here means the host is already taken by another driver -
    // adding the card to it would then fail, so the other host is tried instead.
    esp_err_t err = ESP_FAIL;
    for (spi_host_device_t h : {SPI2_HOST, SPI3_HOST}) {
      err = spi_bus_initialize(h, &bus, SDSPI_DEFAULT_DMA);
      if (err == ESP_OK) {
        spiHost = h;
        break;
      }
    }
    if (err != ESP_OK) {
      reportSpi("starting the SPI bus (SPI2 and SPI3)", err);
      return err;
    }
    spiBusUp = true;
  }
  sdmmc_host_t host = SDSPI_HOST_DEFAULT();
  host.slot = spiHost;
  host.max_freq_khz = static_cast<int>(khz < SD_SPI_MAX_KHZ ? khz : SD_SPI_MAX_KHZ);
  sdspi_device_config_t dev = SDSPI_DEVICE_CONFIG_DEFAULT();
  dev.gpio_cs = static_cast<gpio_num_t>(SD_SPI_CS_PIN);
  dev.host_id = spiHost;
  esp_err_t err = esp_vfs_fat_sdspi_mount(MOUNT_POINT, &host, &dev, &mount, card);
  reportSpi(spiHost == SPI2_HOST ? "mounting the card (SPI2)" : "mounting the card (SPI3)", err);
  if (err != ESP_OK) {
    esp_err_t freeErr = spi_bus_free(spiHost);
    // Still in use (the mount left its device attached): keep the bus as it is.
    if (freeErr == ESP_OK) spiBusUp = false;
  }
  return err;
}
}  // namespace

const char *SdmmcCard::busName() const { return BOARD_LEGACY ? "SPI mode" : "4-bit SDMMC"; }

SdmmcCard::SdmmcCard() : fs::FS(fs::FSImplPtr(new VFSImpl())) {}

bool SdmmcCard::begin(uint32_t khz, uint8_t maxOpenFiles) {
  if (_card != nullptr) end();

  if (BOARD_LEGACY) {
    esp_vfs_fat_sdmmc_mount_config_t mount = {};
    mount.format_if_mount_failed = false;  // the user's card: never format it
    mount.max_files = maxOpenFiles;
    sdmmc_card_t *card = nullptr;
    esp_err_t err = mountSpi(khz, mount, &card);
    if (err != ESP_OK) return false;
    _card = card;
    _drive = ff_diskio_get_pdrv_card(card);
    _impl->mountpoint(MOUNT_POINT);
    return true;
  }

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
  if (spiBusUp && spi_bus_free(spiHost) == ESP_OK) spiBusUp = false;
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
