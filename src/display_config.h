#pragma once

#include <Arduino.h>

// The fitted display panel (399 or 340, see "Which display panel" in board_config.h) and
// which way up the picture goes (rotation 0 or 180, LCD_FLIP_180), kept in the internal
// flash.

// Reads them into g_eamPanel (EAM_PANEL) and g_lcdFlip180 (LCD_FLIP_180); one not stored
// yet is saved as its default (EAM_PANEL_DEFAULT 340, LCD_FLIP_180_DEFAULT 180) and used.
// Call at start-up before the display starts.
void loadDisplayConfig();

// Save a new setting; takes effect after a restart. False if not saved.
bool saveDisplayPanel(uint16_t panel);
bool saveDisplayFlip180(bool flip180);

// Display setup over the USB serial console, started by holding BOOT or the touch pad for
// DISPLAY_SETUP_HOLD_MS (main.cpp). While active it asks two questions, one line each:
// the panel (399 or 340), then the rotation (0 or 180); an empty line keeps that setting.
// After the second answer it saves what changed and restarts - or, with nothing changed,
// just ends. Ends by itself after DISPLAY_SETUP_TIMEOUT_MS, saving nothing.
void startDisplaySetup();
bool displaySetupActive();
// Call from loop(). Outside setup it discards anything typed on the serial console.
void serviceDisplaySetup();
