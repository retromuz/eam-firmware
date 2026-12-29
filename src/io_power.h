// I/O supply set-up for the ESP32-P4 core module.
//
// On the VIEWE ESP32-P4-Core module, GPIO39..GPIO48 are powered from the ESP32-P4's
// internal LDO output 4 (module pin 58, ESP_LDO_VO4), which comes up at 1.8 V. Every
// one of those pins on this board talks to a 3.3 V part - the SD card (39-44, board V2.5)
// and display data lines (45-48) - so the LDO has to be raised to 3.3 V before any of
// them is used.
#pragma once

// Raises the GPIO39..48 supply to IO_LDO_VOLTAGE_MV (see board_config.h). Call it at the
// very start of setup(), before the display or the SD card touches those pins.
// Returns false (and logs why) if the regulator could not be set.
bool setIoSupplyVoltage();
