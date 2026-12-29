#include "board_detect.h"

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>

#include "board_config.h"

bool g_boardTouchPad = BOARD_TOUCH_PAD_FORCE == 1;
bool g_boardLegacy = false;
// esp_lcd order B0..B4, G0..G5, R0..R4 (board_config.h); G4/G5 move on V2.2-V2.4 boards.
int g_lcdDataPins[16] = {48, 47, 46, 45, 8, 7, 6, 5, 4, 24, 25, 13, 12, 11, 10, 53};

namespace {
constexpr int PROBE_PIN = 29;
constexpr const char *PREFS_NAMESPACE = "board";
constexpr const char *PREFS_REVISION = "rev";  // revision x 10, set in display setup
uint8_t g_rev = 0;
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
uint8_t boardRevision() { return g_rev; }

const char *boardRevisionName(uint8_t rev10) {
  static char buf[8];
  if (rev10 == 0) return "not set";
  snprintf(buf, sizeof(buf), "V%u.%u", rev10 / 10, rev10 % 10);
  return buf;
}

bool saveBoardRevision(uint8_t rev10) {
  if (rev10 != 0 && (rev10 < BOARD_REV_MIN || rev10 > BOARD_REV_MAX)) return false;
  Preferences prefs;
  bool ok = prefs.begin(PREFS_NAMESPACE, false) && prefs.putUChar(PREFS_REVISION, rev10) == 1;
  prefs.end();
  return ok;
}

void detectBoard() {
  {
    Preferences prefs;
    if (prefs.begin(PREFS_NAMESPACE, true)) {  // read-only; fails until something is saved
      g_rev = prefs.getUChar(PREFS_REVISION, 0);
      prefs.end();
    }
    if (g_rev != 0 && (g_rev < BOARD_REV_MIN || g_rev > BOARD_REV_MAX)) g_rev = 0;
  }
  if (BOARD_TOUCH_PAD_FORCE >= 0) {
    Serial.printf("Board: %s layout (set at build time)\n",
                  g_boardTouchPad ? "touch-pad" : "early");
    return;
  }
  // V2.2-V2.4: the pins before V2.5 (BOARD_LEGACY). Only the revision can tell.
  if (g_rev != 0 && g_rev <= 24) {
    g_boardLegacy = true;
    g_boardTouchPad = false;
    g_lcdDataPins[9] = 44;   // G4
    g_lcdDataPins[10] = 43;  // G5
    Serial.printf("Board: %s, V2.2-V2.4 pins: SD card in SPI mode, K-Line 40/39, PD SCL 41 / INT 42, "
                  "display G4/G5 44/43 (revision set in display setup)\n", boardRevisionName(g_rev));
    return;
  }
  // A revision set in display setup decides, except V2.8 (both layouts carry it).
  if (g_rev != 0 && g_rev != 28) {
    g_boardTouchPad = g_rev >= 29;
    Serial.printf("Board: %s, %s layout (revision set in display setup)\n",
                  boardRevisionName(g_rev), g_boardTouchPad ? "touch-pad" : "early");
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

  Serial.printf("Board: %s, %s layout (%s; GPIO29 down=%d up=%d, PD chip %s)\n",
                boardRevisionName(g_rev), g_boardTouchPad ? "touch-pad" : "early", why,
                withPullDown, withPullUp, fusbAnswered ? "answered" : "silent");
}
