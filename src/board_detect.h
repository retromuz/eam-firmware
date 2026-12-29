#pragma once

#include <Arduino.h>

// Works out which board layout this is (early layout or the touch-pad layout - see
// "Board layout" in board_config.h) and sets BOARD_TOUCH_PAD. Call once at start-up,
// before the PD source, the display or the touch pad touch their pins.
//
// The board revision set in display setup (display_config.h) decides it when there is one:
// V2.2-V2.4 the pins from before V2.5 (BOARD_LEGACY: SD card in SPI mode), V2.5-V2.7 the
// early layout, V2.9 on the touch-pad layout. V2.8 came in both, so there (and with no
// revision set) the layout is detected from GPIO29. A V2.2-V2.4 board can't be detected:
// it runs with the V2.5 pins until its revision is set.
void detectBoard();

// The board revision as printed on the board, times ten (26 = V2.6); 0 = not set (detect).
uint8_t boardRevision();
// Saves it (0 = detect again); takes effect after a restart. False if not saved, or not a
// revision this firmware knows (BOARD_REV_MIN..BOARD_REV_MAX).
bool saveBoardRevision(uint8_t rev10);
constexpr uint8_t BOARD_REV_MIN = 22;  // V2.1 and earlier need older firmware
constexpr uint8_t BOARD_REV_MAX = 39;
// "V2.6", or "not set" for 0.
const char *boardRevisionName(uint8_t rev10);
