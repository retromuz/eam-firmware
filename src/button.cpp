#include "button.h"

#include "board_config.h"

void PageButton::beginTouch(int pin) {
  _pin = pin;
  _touch = true;
  // First reading starts the touch sensor; then average a few for the untouched level.
  touchRead(_pin);
  delay(20);
  float sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += touchRead(_pin);
    delay(5);
  }
  _touchBase = sum / 8;
  _touchActive = false;
  _touchLastMs = millis();
  _stablePressed = _lastReading = false;
  _lastChangeMs = millis();
  _ignoreUntilRelease = false;
  Serial.printf("Touch pad: GPIO%d, untouched level %.0f\n", _pin, _touchBase);
}

bool PageButton::readPressed() {
  if (!_touch) return digitalRead(_pin) == LOW;
  uint32_t now = millis();
  float raw = static_cast<float>(touchRead(_pin));
  if (_touchBase <= 0) _touchBase = raw;
  float changePct = (raw - _touchBase) * 100.0f / _touchBase;
  if (!_touchActive && changePct >= TOUCH_THRESHOLD_PERCENT) {
    _touchActive = true;
    _touchSinceMs = now;
  } else if (_touchActive && changePct < TOUCH_THRESHOLD_PERCENT / 2) {
    _touchActive = false;
  } else if (_touchActive && now - _touchSinceMs >= TOUCH_STUCK_MS) {
    // Held far too long: something is resting on the spot. Start again from here.
    Serial.printf("Touch: held %lu s - taking %.0f as the new untouched level\n",
                  static_cast<unsigned long>(TOUCH_STUCK_MS / 1000), raw);
    _touchBase = raw;
    _touchActive = false;
  }
  // Untouched level: follow slow drift while untouched (first-order filter,
  // TOUCH_BASELINE_TAU_MS); a reading below it is followed at once (a touch only raises it).
  uint32_t dt = now - _touchLastMs;
  _touchLastMs = now;
  if (!_touchActive) {
    if (raw < _touchBase) {
      _touchBase = raw;
    } else if (dt > 0) {
      float k = static_cast<float>(dt) / static_cast<float>(TOUCH_BASELINE_TAU_MS);
      if (k > 1) k = 1;
      _touchBase += (raw - _touchBase) * k;
    }
  }
  if (TOUCH_DEBUG_LOG && now - _touchLogMs >= 200) {
    _touchLogMs = now;
    Serial.printf("Touch: reading %.0f, untouched %.0f, change %+.2f%%%s\n", raw, _touchBase,
                  changePct, _touchActive ? "  TOUCHED" : "");
  }
  return _touchActive;
}

void PageButton::begin(int pin) {
  _pin = pin;
  pinMode(_pin, INPUT_PULLUP);
  _stablePressed = _lastReading = (digitalRead(_pin) == LOW);
  _lastChangeMs = millis();
  _pressStartMs = _lastChangeMs;
  // A button already held at boot is not a press.
  _ignoreUntilRelease = _stablePressed;
}

uint32_t PageButton::pressedMs() const {
  if (!_stablePressed) return 0;
  return millis() - _pressStartMs;
}

uint32_t PageButton::heldMs() const {
  if (!_stablePressed || _ignoreUntilRelease) return 0;
  return millis() - _pressStartMs;
}

void PageButton::consumePress() {
  if (_stablePressed) _ignoreUntilRelease = true;
}

ButtonEvent PageButton::poll() {
  if (_pin < 0) return ButtonEvent::None;
  bool reading = readPressed();
  uint32_t now = millis();

  if (reading != _lastReading) {
    _lastReading = reading;
    _lastChangeMs = now;
  }

  if (now - _lastChangeMs > BUTTON_DEBOUNCE_MS && reading != _stablePressed) {
    _stablePressed = reading;
    if (_stablePressed) {
      _pressStartMs = now;
      _ignoreUntilRelease = false;
    } else {
      bool ignore = _ignoreUntilRelease;
      _ignoreUntilRelease = false;
      if (!ignore) {
        return (now - _pressStartMs >= BUTTON_LONG_PRESS_MS) ? ButtonEvent::LongPress
                                                             : ButtonEvent::ShortPress;
      }
    }
  }

  if (_stablePressed && !_ignoreUntilRelease && now - _pressStartMs >= BUTTON_VERY_LONG_PRESS_MS) {
    _ignoreUntilRelease = true;  // the release that follows is not another press
    return ButtonEvent::VeryLongPress;
  }
  return ButtonEvent::None;
}
