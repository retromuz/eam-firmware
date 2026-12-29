// One lock for the SDMMC host controller, shared by the SD card (slot 0) and the ESP32-C6
// link (slot 1, ESP-Hosted). See sdmmc_lock.cpp for why: ESP-IDF's driver must not set
// up one slot while the other is transferring. Every driver call already takes it (via
// the linker's --wrap); sdmmcBusLock() / sdmmcBusUnlock() hold it across a whole
// sequence, e.g. an SD card mount. Recursive: the same task may take it again.
#pragma once

void sdmmcBusLock();
void sdmmcBusUnlock();
