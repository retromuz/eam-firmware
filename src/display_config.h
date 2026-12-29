#pragma once

#include <Arduino.h>

// The fitted display panel (399 or 340, see "Which display panel" in board_config.h) and
// which way up the picture goes (rotation 0 or 180, LCD_FLIP_180), kept in the internal
// flash.

// Reads them into g_eamPanel (EAM_PANEL) and g_lcdFlip180 (LCD_FLIP_180). A rotation not
// stored yet is saved as LCD_FLIP_180_DEFAULT. A panel is never guessed: with none stored,
// displayPanelKnown() is false and the display must not be started (waitForDisplaySetup).
// Call at start-up before the display starts.
void loadDisplayConfig();
bool displayPanelKnown();

// For a board with no panel stored: runs display setup over the serial console, asking
// again after a timeout, until the answers are saved and the board restarts. Never returns.
// idle() is called while waiting (e.g. to keep `make flash` working).
[[noreturn]] void waitForDisplaySetup(void (*idle)());

// Save a new setting; takes effect after a restart. False if not saved.
bool saveDisplayPanel(uint16_t panel);
bool saveDisplayFlip180(bool flip180);

// Display setup over the USB serial console, started by holding BOOT or the touch pad for
// DISPLAY_SETUP_HOLD_MS (main.cpp). While active it asks three questions, one line each:
// the board revision (as printed on the board, e.g. 2.6, or auto - board_detect.h), the
// panel (399 or 340), then the rotation (0 or 180); an empty line keeps that setting (not
// for the panel when none is stored - it must be answered). After
// the last answer it saves what changed and restarts - or, with nothing changed, just ends. Ends by itself after DISPLAY_SETUP_TIMEOUT_MS, saving nothing.
void startDisplaySetup();
bool displaySetupActive();
// Call from loop(). Outside setup, typing "setup" + Enter on the serial console starts it
// (no button needed); anything else typed is discarded.
void serviceDisplaySetup();
