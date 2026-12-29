#include "usb_speed.h"

#include <Arduino.h>
#include <string.h>

#include "board_config.h"

#if ARDUINO_USB_MODE == 0 && CONFIG_IDF_TARGET_ESP32P4
#include "tusb.h"

namespace {
// DWC2 USB-OTG high-speed controller (TinyUSB rhport 1 on the P4), device registers.
constexpr uintptr_t DWC2_HS_BASE = 0x50000000UL;
volatile uint32_t &DCFG = *reinterpret_cast<volatile uint32_t *>(DWC2_HS_BASE + 0x800);
volatile uint32_t &DCTL = *reinterpret_cast<volatile uint32_t *>(DWC2_HS_BASE + 0x804);
volatile uint32_t &DSTS = *reinterpret_cast<volatile uint32_t *>(DWC2_HS_BASE + 0x808);
constexpr uint32_t DCFG_DSPD_MASK = 0x3;
constexpr uint32_t DCFG_DSPD_FS_ON_HS_PHY = 1;
constexpr uint32_t DCTL_SOFT_DISCONNECT = 1u << 1;
constexpr uint16_t FS_MAX_PACKET = 64;

alignas(4) uint8_t fsConfig[512];  // the patched copy handed to TinyUSB
}  // namespace

// The core's descriptor (esp32-hal-tinyusb.c); reached through -Wl,--wrap.
extern "C" uint8_t const *__real_tud_descriptor_configuration_cb(uint8_t index);

// At full speed, bulk and interrupt endpoints may not exceed 64 bytes; the core always
// describes them at the high-speed size (512), which TinyUSB would refuse to open.
extern "C" uint8_t const *__wrap_tud_descriptor_configuration_cb(uint8_t index) {
  const uint8_t *desc = __real_tud_descriptor_configuration_cb(index);
  if (desc == nullptr || tud_speed_get() != TUSB_SPEED_FULL) return desc;
  uint16_t total = static_cast<uint16_t>(desc[2] | (desc[3] << 8));
  if (total > sizeof(fsConfig)) return desc;
  memcpy(fsConfig, desc, total);
  for (uint16_t i = 0; i + 1 < total && fsConfig[i] >= 2; i += fsConfig[i]) {
    if (fsConfig[i + 1] != TUSB_DESC_ENDPOINT || fsConfig[i] < 7) continue;
    uint8_t type = fsConfig[i + 3] & 0x3;
    uint16_t mps = static_cast<uint16_t>(fsConfig[i + 4] | (fsConfig[i + 5] << 8)) & 0x7FF;
    if ((type == TUSB_XFER_BULK || type == TUSB_XFER_INTERRUPT) && mps > FS_MAX_PACKET) {
      fsConfig[i + 4] = FS_MAX_PACKET;
      fsConfig[i + 5] = 0;
    }
  }
  return fsConfig;
}

void usbForceFullSpeed() {
  if (!USB_FORCE_FULL_SPEED) return;
  // The core started the port at high speed before setup(). Drop off the bus long enough
  // for the host to notice, switch the speed, and come back: the host then enumerates
  // the device again, this time at full speed.
  DCTL |= DCTL_SOFT_DISCONNECT;
  delay(USB_RECONNECT_GAP_MS);
  DCFG = (DCFG & ~DCFG_DSPD_MASK) | DCFG_DSPD_FS_ON_HS_PHY;
  DCTL &= ~DCTL_SOFT_DISCONNECT;
  // Read back the status register so the writes above have reached the controller.
  [[maybe_unused]] uint32_t status = DSTS;
}

#else
void usbForceFullSpeed() {}
#endif
