#include "board_detect.h"

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>

#include "board_config.h"

bool g_boardTouchPad = BOARD_TOUCH_PAD_FORCE == 1;

namespace {
constexpr int PROBE_PIN = 29;
constexpr uint8_t FUSB_REG_RESET = 0x0C;
constexpr uint8_t FUSB_RESET_SW = 0x01;
}  // namespace

// GPIO29 is the probe:
//   early V2.8: the SD socket's card-detect contact, with a 10k pull-up (R25) and 100 nF
//     (C82). The 10k beats the chip's ~45k internal pull-down, and a card closing the
//     contact holds the pin low against the internal pull-up - so the pin never follows
//     both internal pulls.
//   touch-pad layout: the FUSB302B's open-drain INT_N and nothing else. With the FUSB302B's
//     interrupts masked (a software reset sets INT_MASK) the pin floats, so it follows
//     whichever internal pull is on.
// "Follows both" can only happen on the touch-pad layout, so that answer is remembered.
// If the pin does not follow and the FUSB302B did not answer (no 12 V yet - its INT_N
// may then be clamped low), the remembered answer is used.
void detectBoard() {
  if (BOARD_TOUCH_PAD_FORCE >= 0) {
    Serial.printf("Board: %s layout (set at build time)\n",
                  g_boardTouchPad ? "touch-pad" : "early V2.8");
    return;
  }

  Wire.begin(PD_I2C_SDA_PIN, PD_I2C_SCL_PIN, PD_I2C_HZ);
  Wire.beginTransmission(PD_FUSB302_I2C_ADDR);
  Wire.write(FUSB_REG_RESET);
  Wire.write(FUSB_RESET_SW);
  bool fusbAnswered = Wire.endTransmission() == 0;
  Wire.end();
  delay(2);

  pinMode(PROBE_PIN, INPUT_PULLDOWN);
  delay(3);  // 100 nF x 10k settles in ~1 ms; the bare pin in microseconds
  int withPullDown = digitalRead(PROBE_PIN);
  pinMode(PROBE_PIN, INPUT_PULLUP);
  delay(3);
  int withPullUp = digitalRead(PROBE_PIN);
  pinMode(PROBE_PIN, INPUT);
  bool follows = withPullDown == LOW && withPullUp == HIGH;

  Preferences prefs;
  prefs.begin("board", false);
  bool saved = prefs.getBool("touchpad", false);
  const char *why;
  if (follows) {
    g_boardTouchPad = true;
    why = "GPIO29 follows the internal pulls";
  } else if (fusbAnswered) {
    g_boardTouchPad = false;
    why = "GPIO29 held by the card-detect pull-up/switch";
  } else {
    g_boardTouchPad = saved;
    why = "PD chip not answering, using the last result";
  }
  if (g_boardTouchPad != saved) prefs.putBool("touchpad", g_boardTouchPad);
  prefs.end();

  Serial.printf("Board: %s layout (%s; GPIO29 down=%d up=%d, PD chip %s)\n",
                g_boardTouchPad ? "touch-pad" : "early V2.8", why, withPullDown, withPullUp,
                fusbAnswered ? "answered" : "silent");
}
