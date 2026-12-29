#pragma once

// Works out which board layout this is (early V2.8 or the touch-pad layout - see
// "Board layout" in board_config.h) and sets BOARD_TOUCH_PAD. Call once at start-up,
// before the PD source, the display or the touch pad touch their pins.
void detectBoard();
