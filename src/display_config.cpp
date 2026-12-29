#include "display_config.h"

#include <Preferences.h>
#include <strings.h>

#include "board_config.h"
#include "board_detect.h"
#include "app_health.h"

uint16_t g_eamPanel = EAM_PANEL_DEFAULT;
bool g_lcdFlip180 = LCD_FLIP_180_DEFAULT;
// All three settings (board revision, panel, rotation) were answered in display setup on
// this board (PREFS_CONFIRMED in flash). Values older firmware saved by itself don't count.
bool g_setupConfirmed = false;

namespace {
constexpr const char *PREFS_NAMESPACE = "board";
constexpr const char *PREFS_PANEL = "panel";
constexpr const char *PREFS_ROTATION = "rotate";  // 0 or 180
constexpr const char *PREFS_CONFIRMED = "setupOk";  // 1 once display setup was completed

const char *panelName(uint16_t panel) {
  return panel == 340 ? "3.4\" GL34004C40 (340)" : "3.99\" ER-TFT3.99-1 (399)";
}

bool active = false;
uint32_t activeSinceMs = 0;
uint8_t question = 0;     // 0 = board revision, 1 = panel, 2 = rotation
uint8_t newRev = 0;       // the answers so far (revision x 10, 0 = detect)
uint16_t newPanel = 0;
bool newFlip180 = false;
char line[8];
uint8_t lineLen = 0;
bool lineTooLong = false;

// Until setup has been completed once, every question must be answered: Enter alone
// ("keep") isn't accepted, as nothing has been confirmed yet.
void askRevision() {
  if (!g_setupConfirmed) {
    Serial.println("1/3 Board revision, as printed on the board: type it (e.g. 2.3, 2.6 or 3.2).");
    return;
  }
  Serial.printf("1/3 Board revision, as printed on the board: type it (e.g. 2.3, 2.6 or 3.2), "
                "or just Enter to keep %s.\n", boardRevisionName(boardRevision()));
}

void askPanel() {
  if (!g_setupConfirmed) {
    Serial.println("2/3 Panel: type 399 (3.99\" ER-TFT3.99-1) or 340 (3.4\" GL34004C40). "
                   "Check the label on the panel's ribbon if unsure.");
    return;
  }
  Serial.printf("2/3 Panel: type 399 (3.99\" ER-TFT3.99-1) or 340 (3.4\" GL34004C40), "
                "or just Enter to keep %u.\n", g_eamPanel);
}

void askRotation() {
  if (!g_setupConfirmed) {
    Serial.println("3/3 Rotation: type 180 (the usual way up) or 0 (if the picture comes out "
                   "upside down).");
    return;
  }
  Serial.printf("3/3 Rotation: type 0 or 180 (if the picture is upside down, the other one), "
                "or just Enter to keep %u.\n", g_lcdFlip180 ? 180 : 0);
}

// The line just typed as a board revision x 10 ("2.6" -> 26); -1 if it is empty,
// -2 if it isn't one this firmware knows.
int32_t lineRevision() {
  if (lineTooLong) return -2;
  if (lineLen == 0) return -1;
  const char *p = line;
  if (*p == 'v' || *p == 'V') p++;
  if (!isdigit(static_cast<unsigned char>(p[0])) || p[1] != '.' ||
      !isdigit(static_cast<unsigned char>(p[2])) || p[3] != '\0') {
    return -2;
  }
  int32_t rev = (p[0] - '0') * 10 + (p[2] - '0');
  return rev >= BOARD_REV_MIN && rev <= BOARD_REV_MAX ? rev : -2;
}

// The line just typed, as a number; -1 if it is empty, -2 if it isn't a number.
int32_t lineValue() {
  if (lineTooLong) return -2;
  if (lineLen == 0) return -1;
  for (uint8_t i = 0; i < lineLen; i++) {
    if (!isdigit(static_cast<unsigned char>(line[i]))) return -2;
  }
  return atoi(line);
}

// All questions answered: save what changed and restart, or end if nothing did.
void finish() {
  active = false;
  bool first = !g_setupConfirmed;  // not completed before: everything is saved
  bool revChanged = first || newRev != boardRevision();
  bool panelChanged = first || newPanel != g_eamPanel;
  bool flipChanged = first || newFlip180 != g_lcdFlip180;
  if (!revChanged && !panelChanged && !flipChanged) {
    Serial.println("Display setup: nothing changed.");
    return;
  }
  bool ok = (!revChanged || saveBoardRevision(newRev)) &&
            (!panelChanged || saveDisplayPanel(newPanel)) &&
            (!flipChanged || saveDisplayFlip180(newFlip180));
  if (ok && first) {
    // Last, so a board that loses power part-way through still counts as not set up.
    Preferences prefs;
    ok = prefs.begin(PREFS_NAMESPACE, false) && prefs.putUChar(PREFS_CONFIRMED, 1) == 1;
    prefs.end();
  }
  if (!ok) {
    Serial.println("Display setup: could not save to flash - not everything was saved.");
    return;
  }
  Serial.printf("Display setup: board %s, %s, rotation %u saved - restarting.\n",
                boardRevisionName(newRev), panelName(newPanel), newFlip180 ? 180 : 0);
  // An update waits here for setup before it has run long enough to be confirmed: without
  // this, the restart below would put the previous firmware back (app_health.h).
  appHealthConfirmNow("set up");
  Serial.flush();
  delay(300);
  ESP.restart();
}
}  // namespace

void loadDisplayConfig() {
  Preferences prefs;
  uint16_t panel = 0;
  int16_t rotation = -1;
  uint8_t confirmed = 0;
  if (prefs.begin(PREFS_NAMESPACE, true)) {  // read-only; fails until something is saved
    panel = prefs.getUShort(PREFS_PANEL, 0);
    rotation = prefs.getShort(PREFS_ROTATION, -1);
    confirmed = prefs.getUChar(PREFS_CONFIRMED, 0);
    prefs.end();
  }
  bool panelStored = panel == 399 || panel == 340;
  bool rotationStored = rotation == 0 || rotation == 180;
  g_eamPanel = panelStored ? panel : EAM_PANEL_DEFAULT;
  g_lcdFlip180 = rotationStored ? rotation == 180 : LCD_FLIP_180_DEFAULT;
  // Nothing is guessed: the two panels need different start-up commands and timing (the
  // wrong ones can leave a panel flickering), and the board revision sets the pins. Older
  // firmware saved a panel (340) and rotation by itself, so only a completed setup counts.
  g_setupConfirmed = confirmed == 1 && panelStored && rotationStored && boardRevision() != 0;
  if (!g_setupConfirmed) {
    Serial.println("Display: board revision, panel and rotation not set - the display stays off "
                   "until they are.");
    return;
  }
  Serial.printf("Display: %s, rotation %u, board %s (type setup + Enter here, or hold BOOT or the touch pad 20 s, to change)\n",
                panelName(g_eamPanel), g_lcdFlip180 ? 180 : 0, boardRevisionName(boardRevision()));
}

bool displaySetupConfirmed() { return g_setupConfirmed; }

void waitForDisplaySetup(void (*idle)()) {
  // Called with the display off and nothing else started. Keeps asking until the answers
  // are saved (finish() restarts the board); a timeout or "nothing changed" just asks again.
  for (;;) {
    Serial.println();
    Serial.println("This board's revision, display panel and rotation aren't set yet. Answer "
                   "the three questions below (make monitor, 115200 baud).");
    startDisplaySetup();
    uint32_t askedMs = millis();
    while (displaySetupActive()) {
      if (Serial.available()) askedMs = millis();
      serviceDisplaySetup();
      // The console may be opened after this was printed: repeat the question every 10 s
      // until something is typed.
      if (active && lineLen == 0 && millis() - askedMs >= 10000) {
        askedMs = millis();
        if (question == 0) askRevision();
        else if (question == 1) askPanel();
        else askRotation();
      }
      if (idle) idle();
      delay(10);
    }
  }
}

bool saveDisplayPanel(uint16_t panel) {
  if (panel != 399 && panel != 340) return false;
  Preferences prefs;
  bool ok = prefs.begin(PREFS_NAMESPACE, false) && prefs.putUShort(PREFS_PANEL, panel) == 2;
  prefs.end();
  return ok;
}

bool saveDisplayFlip180(bool flip180) {
  Preferences prefs;
  bool ok = prefs.begin(PREFS_NAMESPACE, false) &&
            prefs.putShort(PREFS_ROTATION, flip180 ? 180 : 0) == 2;
  prefs.end();
  return ok;
}

void startDisplaySetup() {
  active = true;
  activeSinceMs = millis();
  question = 0;
  newRev = boardRevision();
  newPanel = g_eamPanel;
  newFlip180 = g_lcdFlip180;
  lineLen = 0;
  lineTooLong = false;
  while (Serial.available()) Serial.read();  // nothing typed before counts
  Serial.println();
  Serial.println("=== Display setup ===");
  Serial.printf("Now: board %s (%s layout), %s, rotation %u. (Ends by itself in %lu s, "
                "saving nothing.)\n", boardRevisionName(boardRevision()),
                BOARD_TOUCH_PAD ? "touch-pad" : "early",
                g_setupConfirmed ? panelName(g_eamPanel) : "panel not set",
                g_lcdFlip180 ? 180 : 0, static_cast<unsigned long>(DISPLAY_SETUP_TIMEOUT_MS / 1000));
  askRevision();
}

bool displaySetupActive() { return active; }

void serviceDisplaySetup() {
  if (!active) {
    // Outside setup the only thing typed that counts is "setup" + Enter, which starts it -
    // for a board whose buttons don't work (wrong board layout, BOOT not fitted).
    static char cmd[8];
    static uint8_t cmdLen = 0;
    while (Serial.available()) {
      char c = static_cast<char>(Serial.read());
      if (c == '\r' || c == '\n') {
        cmd[cmdLen < sizeof(cmd) ? cmdLen : sizeof(cmd) - 1] = '\0';
        bool start = cmdLen == 5 && strcasecmp(cmd, "setup") == 0;
        cmdLen = 0;
        if (start) {
          startDisplaySetup();
          return;
        }
      } else if (cmdLen < sizeof(cmd)) {
        cmd[cmdLen++] = c;
      } else {
        cmdLen = sizeof(cmd);  // too long: not a command
      }
    }
    return;
  }
  if (millis() - activeSinceMs >= DISPLAY_SETUP_TIMEOUT_MS) {
    active = false;
    Serial.println("Display setup: timed out, nothing changed.");
    return;
  }
  static bool lastWasCr = false;
  while (Serial.available() && active) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' && lastWasCr) {  // the \n of \r\n: the line was taken at the \r
      lastWasCr = false;
      continue;
    }
    lastWasCr = c == '\r';
    if (c != '\r' && c != '\n') {
      if (lineLen < sizeof(line) - 1) {
        line[lineLen++] = c;
      } else {
        lineTooLong = true;
      }
      continue;
    }
    line[lineLen] = '\0';
    int32_t value = question == 0 ? lineRevision() : lineValue();
    lineLen = 0;
    lineTooLong = false;
    if (question == 0) {
      if (value >= 0) {
        newRev = static_cast<uint8_t>(value);
      } else if (value != -1 || !g_setupConfirmed) {
        if (value != -1) Serial.printf("Not a revision this firmware knows (V%u.%u to V%u.%u).\n",
                      BOARD_REV_MIN / 10, BOARD_REV_MIN % 10, BOARD_REV_MAX / 10, BOARD_REV_MAX % 10);
        askRevision();
        continue;
      }
      question = 1;
      askPanel();
    } else if (question == 1) {
      if (value == 399 || value == 340) {
        newPanel = static_cast<uint16_t>(value);
      } else if (value != -1 || !g_setupConfirmed) {
        askPanel();
        continue;
      }
      question = 2;
      askRotation();
    } else {
      if (value == 0 || value == 180) {
        newFlip180 = value == 180;
      } else if (value != -1 || !g_setupConfirmed) {
        askRotation();
        continue;
      }
      finish();
    }
  }
}
