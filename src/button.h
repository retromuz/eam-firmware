// Debounced push button with short, long and very long press detection. Wire one side to
// GND; the internal pull-up is enabled so the idle state reads HIGH.
// Also works as a capacitive touch pad (beginTouch()): pressed = the touch reading is more
// than TOUCH_THRESHOLD_PERCENT above its untouched level; the press timing is the same.
//
// What the presses do (see main.cpp; BTN and BOOT behave the same):
//   - short press (released before BUTTON_LONG_PRESS_MS): next page; in the settings
//     overlay, next option
//   - long press (released between BUTTON_LONG_PRESS_MS and BUTTON_VERY_LONG_PRESS_MS):
//     open the settings overlay
//   - very long press (held for BUTTON_VERY_LONG_PRESS_MS): also opens it
//   - in the overlay main.cpp doesn't wait for the release: once heldMs() reaches
//     BUTTON_LONG_PRESS_MS it runs the highlighted option and calls consumePress()
// Short and long presses are reported on release, so holding on towards the very long
// time never runs an option on the way. The very long press is reported once while still
// held, so you can let go as soon as the screen changes.
#pragma once

#include <Arduino.h>

enum class ButtonEvent : uint8_t {
  None,
  ShortPress,     // released before BUTTON_LONG_PRESS_MS
  LongPress,      // released after BUTTON_LONG_PRESS_MS but before BUTTON_VERY_LONG_PRESS_MS
  VeryLongPress,  // held for BUTTON_VERY_LONG_PRESS_MS - reported once, while still held
};

class PageButton {
 public:
  void begin(int pin);
  // Capacitive touch pad on a touch-capable GPIO (ESP32-P4: GPIO2..15) instead of a switch.
  void beginTouch(int pin);
  // Call every loop(); returns each press exactly once.
  ButtonEvent poll();
  // How long the current press has been held (debounced), or 0 when not pressed - also 0
  // for a press that will not count (held since boot, or past the very long press).
  uint32_t heldMs() const;
  // How long the button has been held down without a break, counting presses that won't
  // be reported (used up, past the very long press). 0 when not pressed.
  uint32_t pressedMs() const;
  // Treats the current press as used up: its release (and a very long press) are not
  // reported. For acting while the button is still held.
  void consumePress();

 private:
  bool readPressed();

  int _pin = -1;
  bool _touch = false;
  float _touchBase = 0;        // untouched level
  bool _touchActive = false;   // with hysteresis
  uint32_t _touchLastMs = 0;
  uint32_t _touchLogMs = 0;
  uint32_t _touchSinceMs = 0;  // when the current touch started
  bool _stablePressed = false;
  bool _lastReading = false;
  uint32_t _lastChangeMs = 0;
  uint32_t _pressStartMs = 0;
  bool _ignoreUntilRelease = false;  // held at boot, or very long press already reported
};
