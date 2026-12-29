// One lock around ESP-IDF's SDMMC host driver, shared by the SD card (slot 0, sd_card.cpp)
// and the ESP32-C6 link (slot 1, ESP-Hosted: Wi-Fi and Bluetooth).
//
// The driver's own rule (driver/sdmmc_host.h, sdmmc_host_do_transaction()): transfers on
// the two slots may run at the same time, but not while another task initialises a slot,
// removes it, or changes its clock or bus width. Nothing in the driver enforces that.
// The SD card side reconfigures slot 0 at every mount attempt - every few seconds while
// no card is inserted - and with Bluetooth on, ESP-Hosted moves data on slot 1 all the
// time. When the two met, a C6 transfer was corrupted: a panic in ESP-Hosted's
// 'sdio_read' task, or ESP-Hosted seeing a broken link and restarting the chip.
//
// The linker sends every call to these functions - from this firmware, from ESP-IDF's
// FAT/SD code and from the prebuilt ESP-Hosted library - to the __wrap_ versions below
// (-Wl,--wrap=... in platformio.ini), which take one recursive mutex around the real
// function (__real_...). Transfers are then never in flight while a slot is being set up.
// sdmmc_host_io_int_wait() is not wrapped: ESP-Hosted blocks in it waiting for the C6,
// and it doesn't touch the bus.
#include "sdmmc_lock.h"

#include "driver/sdmmc_host.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace {
StaticSemaphore_t mutexBuffer;
SemaphoreHandle_t mutex = nullptr;

SemaphoreHandle_t get() {
  // First use is in setup() (the SD card mount) or in ESP-Hosted's start-up, both after
  // the scheduler runs; a critical section keeps two first calls from both creating it.
  if (mutex == nullptr) {
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&mux);
    if (mutex == nullptr) mutex = xSemaphoreCreateRecursiveMutexStatic(&mutexBuffer);
    portEXIT_CRITICAL(&mux);
  }
  return mutex;
}

struct Hold {
  Hold() { sdmmcBusLock(); }
  ~Hold() { sdmmcBusUnlock(); }
};
}  // namespace

void sdmmcBusLock() { xSemaphoreTakeRecursive(get(), portMAX_DELAY); }
void sdmmcBusUnlock() { xSemaphoreGiveRecursive(get()); }

extern "C" {
esp_err_t __real_sdmmc_host_do_transaction(int slot, sdmmc_command_t *cmdinfo);
esp_err_t __real_sdmmc_host_init_slot(int slot, const sdmmc_slot_config_t *slot_config);
esp_err_t __real_sdmmc_host_deinit_slot(int slot);
esp_err_t __real_sdmmc_host_set_card_clk(int slot, uint32_t freq_khz);
esp_err_t __real_sdmmc_host_set_bus_width(int slot, size_t width);
esp_err_t __real_sdmmc_host_set_bus_ddr_mode(int slot, bool ddr_enabled);
esp_err_t __real_sdmmc_host_set_cclk_always_on(int slot, bool cclk_always_on);
esp_err_t __real_sdmmc_host_set_input_delay(int slot, sdmmc_delay_phase_t delay_phase);
esp_err_t __real_sdmmc_host_io_int_enable(int slot);

esp_err_t __wrap_sdmmc_host_do_transaction(int slot, sdmmc_command_t *cmdinfo) {
  Hold h;
  return __real_sdmmc_host_do_transaction(slot, cmdinfo);
}
esp_err_t __wrap_sdmmc_host_init_slot(int slot, const sdmmc_slot_config_t *slot_config) {
  Hold h;
  return __real_sdmmc_host_init_slot(slot, slot_config);
}
esp_err_t __wrap_sdmmc_host_deinit_slot(int slot) {
  Hold h;
  return __real_sdmmc_host_deinit_slot(slot);
}
esp_err_t __wrap_sdmmc_host_set_card_clk(int slot, uint32_t freq_khz) {
  Hold h;
  return __real_sdmmc_host_set_card_clk(slot, freq_khz);
}
esp_err_t __wrap_sdmmc_host_set_bus_width(int slot, size_t width) {
  Hold h;
  return __real_sdmmc_host_set_bus_width(slot, width);
}
esp_err_t __wrap_sdmmc_host_set_bus_ddr_mode(int slot, bool ddr_enabled) {
  Hold h;
  return __real_sdmmc_host_set_bus_ddr_mode(slot, ddr_enabled);
}
esp_err_t __wrap_sdmmc_host_set_cclk_always_on(int slot, bool cclk_always_on) {
  Hold h;
  return __real_sdmmc_host_set_cclk_always_on(slot, cclk_always_on);
}
esp_err_t __wrap_sdmmc_host_set_input_delay(int slot, sdmmc_delay_phase_t delay_phase) {
  Hold h;
  return __real_sdmmc_host_set_input_delay(slot, delay_phase);
}
esp_err_t __wrap_sdmmc_host_io_int_enable(int slot) {
  Hold h;
  return __real_sdmmc_host_io_int_enable(slot);
}
}
