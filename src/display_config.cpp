#include "display_config.h"

#include <Preferences.h>

#include "board_config.h"

uint16_t g_eamPanel = EAM_PANEL_DEFAULT;
bool g_lcdFlip180 = LCD_FLIP_180_DEFAULT;

namespace {
constexpr const char *PREFS_NAMESPACE = "board";
constexpr const char *PREFS_PANEL = "panel";
constexpr const char *PREFS_ROTATION = "rotate";  // 0 or 180

const char *panelName(uint16_t panel) {
  return panel == 340 ? "3.4\" GL34004C40 (340)" : "3.99\" ER-TFT3.99-1 (399)";
}

bool active = false;
uint32_t activeSinceMs = 0;
uint8_t question = 0;     // 0 = panel, 1 = rotation
uint16_t newPanel = 0;    // the answers so far
bool newFlip180 = false;
char line[8];
uint8_t lineLen = 0;
bool lineTooLong = false;

void askPanel() {
  Serial.printf("1/2 Panel: type 399 (3.99\" ER-TFT3.99-1) or 340 (3.4\" GL34004C40), "
                "or just Enter to keep %u.\n", g_eamPanel);
}

void askRotation() {
  Serial.printf("2/2 Rotation: type 0 or 180 (if the picture is upside down, the other one), "
                "or just Enter to keep %u.\n", g_lcdFlip180 ? 180 : 0);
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

// Both questions answered: save what changed and restart, or end if nothing did.
void finish() {
  active = false;
  bool panelChanged = newPanel != g_eamPanel;
  bool flipChanged = newFlip180 != g_lcdFlip180;
  if (!panelChanged && !flipChanged) {
    Serial.println("Display setup: nothing changed.");
    return;
  }
  if ((panelChanged && !saveDisplayPanel(newPanel)) ||
      (flipChanged && !saveDisplayFlip180(newFlip180))) {
    Serial.println("Display setup: could not save to flash - nothing changed.");
    return;
  }
  Serial.printf("Display setup: %s, rotation %u saved - restarting.\n", panelName(newPanel),
                newFlip180 ? 180 : 0);
  Serial.flush();
  delay(300);
  ESP.restart();
}
}  // namespace

void loadDisplayConfig() {
  Preferences prefs;
  uint16_t panel = 0;
  int16_t rotation = -1;
  if (prefs.begin(PREFS_NAMESPACE, true)) {  // read-only; fails until something is saved
    panel = prefs.getUShort(PREFS_PANEL, 0);
    rotation = prefs.getShort(PREFS_ROTATION, -1);
    prefs.end();
  }
  bool panelStored = panel == 399 || panel == 340;
  bool rotationStored = rotation == 0 || rotation == 180;
  g_eamPanel = panelStored ? panel : EAM_PANEL_DEFAULT;
  g_lcdFlip180 = rotationStored ? rotation == 180 : LCD_FLIP_180_DEFAULT;
  // Nothing stored yet: the default becomes the setting.
  bool saved = true;
  if (!panelStored) saved = saveDisplayPanel(g_eamPanel) && saved;
  if (!rotationStored) saved = saveDisplayFlip180(g_lcdFlip180) && saved;
  if (panelStored && rotationStored) {
    Serial.printf("Display: %s, rotation %u (set in flash)\n", panelName(g_eamPanel),
                  g_lcdFlip180 ? 180 : 0);
  } else {
    Serial.printf("Display: %s, rotation %u - %s %s (hold BOOT or the touch pad 20 s to change)\n",
                  panelName(g_eamPanel), g_lcdFlip180 ? 180 : 0,
                  !panelStored && !rotationStored ? "none in flash," : "default",
                  saved ? "saved" : "used (could not save)");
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
  newPanel = g_eamPanel;
  newFlip180 = g_lcdFlip180;
  lineLen = 0;
  lineTooLong = false;
  while (Serial.available()) Serial.read();  // nothing typed before counts
  Serial.println();
  Serial.println("=== Display setup ===");
  Serial.printf("Now: %s, rotation %u. (Ends by itself in %lu s, saving nothing.)\n",
                panelName(g_eamPanel), g_lcdFlip180 ? 180 : 0,
                static_cast<unsigned long>(DISPLAY_SETUP_TIMEOUT_MS / 1000));
  askPanel();
}

bool displaySetupActive() { return active; }

void serviceDisplaySetup() {
  if (!active) {
    while (Serial.available()) Serial.read();  // input only counts during display setup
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
    int32_t value = lineValue();
    lineLen = 0;
    lineTooLong = false;
    if (question == 0) {
      if (value == 399 || value == 340) {
        newPanel = static_cast<uint16_t>(value);
      } else if (value != -1) {
        askPanel();
        continue;
      }
      question = 1;
      askRotation();
    } else {
      if (value == 0 || value == 180) {
        newFlip180 = value == 180;
      } else if (value != -1) {
        askRotation();
        continue;
      }
      finish();
    }
  }
}
