#include "pages.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "board_config.h"
#include "gauge_icons.h"
#include "units.h"

namespace {
// Frame geometry (see pages.h).
constexpr int16_t STATUS_H = 30;
constexpr int16_t CONTENT_Y = 34;
constexpr int16_t PD_BAR_Y = 364;
constexpr int16_t CONTENT_H = PD_BAR_Y - 4 - CONTENT_Y;  // 326
constexpr int16_t PANE_W = SCREEN_WIDTH / 2;              // left = gauges, right = graph
constexpr int16_t GRAPH_X = PANE_W + 12;
constexpr int16_t GRAPH_Y = 86;
constexpr int16_t GRAPH_W = PANE_W - 24;
constexpr int16_t GRAPH_H = 268;
constexpr int16_t LEGEND_Y = 40;


// Prints text and returns the x position just after it.
int16_t printAt(Arduino_GFX *gfx, int16_t x, int16_t y, uint8_t size, uint16_t color,
                const char *text) {
  gfx->setTextSize(size);
  gfx->setTextColor(color);
  gfx->setCursor(x, y);
  gfx->print(text);
  return x + textWidth(text, size);
}

// Top row: page name and the car's clock on the left; "DME CAN IBUS O2" on the right,
// each green (live) or red (not; O2 only once a wideband controller has been heard), plus a "REC" segment while SD card logging is running,
// or "USB DRIVE" while the card is shared with a computer or phone (the two never happen
// at the same time), and "WIFI <network> PW <password>" while the dashboard's Wi-Fi
// network is on, until a phone or laptop joins - then a green "WIFI <network> <address>".
void drawStatusRow(Arduino_GFX *gfx, const BusStatus &bus, const char *title) {
  int16_t titleEnd = printAt(gfx, 8, 7, 2, COLOR_AMBER, title);
  // Car clock (car_clock.h) next to the page name, once the cluster has given the time.
  int16_t leftEnd = titleEnd;
  if (bus.clockText[0] != '\0') leftEnd = printAt(gfx, leftEnd + 24, 7, 2, COLOR_TEXT, bus.clockText);
  // The date makes way for the Wi-Fi name and password, which share this row.
  if (bus.dateText[0] != '\0' && !bus.wifiOn) {
    leftEnd = printAt(gfx, leftEnd + 16, 7, 2, COLOR_TEXT, bus.dateText);
  }
  // Battery voltage after it (light module over the I-Bus), red when out of range.
  if (bus.batteryText[0] != '\0') {
    printAt(gfx, leftEnd + 16, 7, 2, bus.batteryAlarm ? RGB565_RED : COLOR_TEXT, bus.batteryText);
  }

  struct Seg {
    const char *text;
    uint16_t color;
  };
  Seg segs[8];
  uint8_t count = 0;
  if (bus.dmeOff) {
    segs[count++] = {"DME OFF", COLOR_AMBER};
  } else {
    segs[count++] = {"DME", static_cast<uint16_t>(bus.dme ? COLOR_GOOD : RGB565_RED)};
  }
  segs[count++] = {"CAN", static_cast<uint16_t>(bus.canBus ? COLOR_GOOD : RGB565_RED)};
  segs[count++] = {"IBUS", static_cast<uint16_t>(bus.ibus ? COLOR_GOOD : RGB565_RED)};
  // O2 only once a wideband controller has been heard on its bus (most cars have none);
  // after that it shows red if the controller goes quiet.
  if (bus.widebandSeen) {
    segs[count++] = {"O2", static_cast<uint16_t>(bus.wideband ? COLOR_GOOD : RGB565_RED)};
  }
  if (bus.phone != BusStatus::PhoneLink::Hidden) {
    uint16_t c = bus.phone == BusStatus::PhoneLink::Connected   ? COLOR_GOOD
                 : bus.phone == BusStatus::PhoneLink::NotPaired ? COLOR_AMBER
                                                                : RGB565_RED;
    segs[count++] = {"PHONE", c};
  }
  if (bus.sdLogging) segs[count++] = {"REC", COLOR_TEXT};
  if (bus.usbDrive) segs[count++] = {"USB DRIVE", COLOR_TEXT};
  char wifiText[48];
  if (bus.wifiOn) {
    // The network name and password are
    // shown (white) until a phone or laptop has joined; after that the password is
    // replaced by the web page's address and the segment turns green. Both forms are the
    // same width, so the status row does not shift when a device joins.
    if (bus.wifiClient) {
      snprintf(wifiText, sizeof(wifiText), "WIFI %s %s", bus.wifiSsid, bus.wifiAddress);
    } else {
      snprintf(wifiText, sizeof(wifiText), "WIFI %s PW %s", bus.wifiSsid, bus.wifiPassword);
    }
    segs[count++] = {wifiText, static_cast<uint16_t>(bus.wifiClient ? COLOR_GOOD : COLOR_TEXT)};
  }

  constexpr int16_t GAP = 16;
  int16_t totalW = 0;
  for (uint8_t i = 0; i < count; i++) totalW += textWidth(segs[i].text, 2) + GAP;
  int16_t x = gfx->width() - totalW;
  const int16_t segsX = x;
  for (uint8_t i = 0; i < count; i++) x = printAt(gfx, x, 7, 2, segs[i].color, segs[i].text) + GAP;

  // Firmware arriving from the phone: the ring in the middle of the row, moved left of the
  // bus/Wi-Fi segments if they reach that far.
  if (bus.fwUpdatePercent >= 0) {
    int16_t cx = gfx->width() / 2;
    if (cx + FIRMWARE_RING_R + GAP / 2 > segsX) cx = segsX - GAP / 2 - FIRMWARE_RING_R;
    drawFirmwareRing(gfx, cx, STATUS_ROW_CENTER_Y, static_cast<uint8_t>(bus.fwUpdatePercent));
  }

  gfx->drawFastHLine(0, STATUS_H, gfx->width(), COLOR_LINE);
}

void formatPdValues(const PdStatus &pd, char *volts, size_t voltsCap, char *amps, size_t ampsCap,
                    char *watts, size_t wattsCap) {
  snprintf(volts, voltsCap, "%.1f", static_cast<double>(pd.voltageMv) / 1000.0);
  if (pd.currentValid) {
    snprintf(amps, ampsCap, "%.2f", static_cast<double>(pd.currentMa) / 1000.0);
    snprintf(watts, wattsCap, "%.1f", static_cast<double>(pd.powerMw) / 1000.0);
  } else {
    snprintf(amps, ampsCap, "--");
    snprintf(watts, wattsCap, "--");
  }
}

// Bottom strip: the USB-C charging port at a glance.
void drawPdBar(Arduino_GFX *gfx, const PdStatus &pd) {
  constexpr int16_t TEXT_Y = PD_BAR_Y + 10;
  gfx->drawFastHLine(0, PD_BAR_Y, gfx->width(), COLOR_LINE);
  int16_t x = printAt(gfx, 8, TEXT_Y, 2, COLOR_AMBER, "USB-C") + 24;

  if (!pd.outputOn) {
    bool fault = pd.state == PdState::Fault || pd.state == PdState::OverPower ||
                 pd.state == PdState::OverTemp;
    printAt(gfx, x, TEXT_Y, 2, fault ? RGB565_RED : COLOR_MUTED, pdStateName(pd.state));
    return;
  }

  char volts[12], amps[12], watts[12], buf[48];
  formatPdValues(pd, volts, sizeof(volts), amps, sizeof(amps), watts, sizeof(watts));
  snprintf(buf, sizeof(buf), "%s V", volts);
  x = printAt(gfx, x, TEXT_Y, 2, COLOR_TEXT, buf) + 36;
  snprintf(buf, sizeof(buf), "%s A", amps);
  x = printAt(gfx, x, TEXT_Y, 2, COLOR_TEXT, buf) + 36;
  snprintf(buf, sizeof(buf), "%s W", watts);
  x = printAt(gfx, x, TEXT_Y, 2, COLOR_ACCENT, buf) + 36;
  printAt(gfx, x, TEXT_Y, 2, COLOR_MUTED, pdStateName(pd.state));
}

// One icon + value readout (e.g. coolant temperature).
void drawTempReading(Arduino_GFX *gfx, int16_t x, int16_t y, const uint8_t *icon, int16_t iconW,
                     int16_t iconH, const char *text) {
  drawBitmapScaled(gfx, x, y, icon, iconW, iconH, 2, COLOR_AMBER);
  printAt(gfx, x + iconW * 2 + 12, y, 4, COLOR_AMBER, text);
}

// "NOT AVAILABLE" placeholder filling one pane: a reading this DME doesn't give.
void drawNotAvailable(Arduino_GFX *gfx, int16_t x, int16_t y, int16_t w, int16_t h,
                      const char *what) {
  const char *line1 = "NOT AVAILABLE";
  printAt(gfx, x + w / 2 - textWidth(line1, 4) / 2, y + h / 2 - 30, 4, COLOR_MUTED, line1);
  printAt(gfx, x + w / 2 - textWidth(what, 2) / 2, y + h / 2 + 16, 2, COLOR_MUTED, what);
}

// "NO SIGNAL" placeholder filling one pane, instead of stale data that could be mistaken
// for a real reading.
void drawNoSignal(Arduino_GFX *gfx, int16_t x, int16_t y, int16_t w, int16_t h,
                  const char *busName, const char *why) {
  const char *line1 = "NO SIGNAL";
  printAt(gfx, x + w / 2 - textWidth(line1, 4) / 2, y + h / 2 - 30, 4, COLOR_MUTED, line1);
  char buf[40];
  snprintf(buf, sizeof(buf), "(%s %s)", busName, why);
  printAt(gfx, x + w / 2 - textWidth(buf, 2) / 2, y + h / 2 + 16, 2, COLOR_MUTED, buf);
}

void beginPage(Arduino_GFX *gfx, const BusStatus &bus, const char *title) {
  fillBackground(gfx);
  drawStatusRow(gfx, bus, title);
}

void endPage(Arduino_GFX *gfx, const BusStatus &bus, const PdStatus &pd, bool withPdBar) {
  if (withPdBar) drawPdBar(gfx, pd);
  drawSdIndicator(gfx, bus, 1.0f);
}
}  // namespace

void drawFirmwareRing(Arduino_GFX *gfx, int16_t cx, int16_t cy, uint8_t percent) {
  constexpr int16_t R = FIRMWARE_RING_R;
  constexpr int16_t T = 4;  // ring thickness
  if (percent > 100) percent = 100;
  // A dark track all round, then the part done in a bright colour from 12 o'clock clockwise
  // (fillArc's 0 degrees is 3 o'clock, angles grow clockwise on screen). Retro: dark amber
  // and yellow. Modern: the theme's grey and blue are about equally bright, so the ring
  // gets its own: a dark blue-grey track and a vivid sky blue.
  const bool retro = classicLook();
  const uint16_t track = retro ? COLOR_LINE : RGB565(45, 52, 68);
  const uint16_t done = retro ? COLOR_ACCENT : RGB565(40, 175, 255);
  gfx->fillArc(cx, cy, R, R - T, 0.0f, 360.0f, track);
  if (percent > 0) {
    gfx->fillArc(cx, cy, R, R - T, 270.0f, 270.0f + 3.6f * percent, done);
  }
  // Down arrow: a shaft and a head.
  gfx->fillRect(cx - 1, cy - 5, 3, 6, COLOR_TEXT);
  gfx->fillTriangle(cx - 4, cy + 1, cx + 4, cy + 1, cx, cy + 5, COLOR_TEXT);
}

void renderMediaPage(Arduino_GFX *gfx, const BusStatus &bus, const char *title,
                     const char *line1, const char *line2, const char *hint) {
  beginPage(gfx, bus, title);
  int16_t cx = gfx->width() / 2;
  int16_t cy = gfx->height() / 2;
  printAt(gfx, cx - textWidth(line1, 4) / 2, cy - 36, 4, COLOR_AMBER, line1);
  printAt(gfx, cx - textWidth(line2, 2) / 2, cy + 14, 2, COLOR_SOFT, line2);
  printAt(gfx, cx - textWidth(hint, 2) / 2, gfx->height() - 40, 2, COLOR_MUTED, hint);
  drawSdIndicator(gfx, bus, 1.0f);
}

// Prints text with each character black where it sits on the fill (left of fillEndX) and
// `color` elsewhere, so text stays readable as a fill sweeps across it.
static void printOverFill(Arduino_GFX *gfx, int16_t x, int16_t y, uint8_t size, uint16_t color,
                   const char *text, int16_t fillEndX) {
  const int16_t cw = FONT_W * size;
  char one[2] = {0, 0};
  for (const char *p = text; *p != '\0'; p++, x += cw) {
    one[0] = *p;
    printAt(gfx, x, y, size, x + cw / 2 < fillEndX ? RGB565_BLACK : color, one);
  }
}

void drawSettingsOverlay(Arduino_GFX *gfx, const char *title, const SettingsRow *rows,
                         uint8_t count, uint8_t selected, float holdProgress,
                         const char *busyText, float timeLeft) {
  constexpr int16_t TITLE_H = 58;
  constexpr int16_t HINT_H = 46;
  constexpr int16_t PAD = 16;
  constexpr int16_t GAP = 24;  // between an option and its value
  const char *hint = busyText != nullptr ? busyText : "Short press: next    Hold to fill: select";
  // 560 px wide, wider when an option and its value (e.g. Firmware "2.1.0-dev.3 (abc1234)")
  // or the hint line wouldn't fit side by side, up to the screen's width.
  int16_t boxW = 560;
  auto widen = [&](int16_t inner) {
    int16_t w = inner + 2 * PAD + 16;
    if (w > boxW) boxW = w;
  };
  for (uint8_t i = 0; i < count; i++) {
    int16_t w = textWidth(rows[i].label, 3);
    if (rows[i].value != nullptr && rows[i].value[0] != '\0') w += GAP + textWidth(rows[i].value, 3);
    widen(w);
  }
  widen(textWidth(title, 3));
  widen(textWidth(hint, 2));
  if (boxW > gfx->width() - 16) boxW = gfx->width() - 16;
  const int16_t BOX_W = boxW;
  // Rows up to 56 px tall, shorter when there are enough options to need it.
  int16_t rowH = (gfx->height() - 8 - TITLE_H - HINT_H) / (count > 0 ? count : 1);
  if (rowH > 56) rowH = 56;
  const int16_t ROW_H = rowH;
  const int16_t boxH = TITLE_H + count * ROW_H + HINT_H;
  const int16_t x = (gfx->width() - BOX_W) / 2;
  const int16_t y = (gfx->height() - boxH) / 2;

  fillBackground(gfx, x, y, BOX_W, boxH);
  gfx->drawRect(x, y, BOX_W, boxH, COLOR_AMBER);
  gfx->drawRect(x + 1, y + 1, BOX_W - 2, boxH - 2, COLOR_AMBER);

  printAt(gfx, x + PAD, y + 18, 3, COLOR_AMBER, title);
  gfx->drawFastHLine(x + PAD, y + TITLE_H - 8, BOX_W - 2 * PAD, COLOR_AMBER_DIM);

  if (holdProgress < 0.0f) holdProgress = 0.0f;
  if (holdProgress > 1.0f) holdProgress = 1.0f;
  for (uint8_t i = 0; i < count; i++) {
    int16_t rowY = y + TITLE_H + i * ROW_H;
    const int16_t hx = x + PAD - 6;
    const int16_t hw = BOX_W - 2 * PAD + 12;
    const int16_t hh = ROW_H - 8;
    int16_t fillEndX = hx;  // text left of this is drawn black (on the fill)
    if (i == selected) {
      // Outline, filled from the left as the button is held.
      gfx->drawRect(hx, rowY, hw, hh, COLOR_AMBER);
      gfx->drawRect(hx + 1, rowY + 1, hw - 2, hh - 2, COLOR_AMBER);
      int16_t fillW = static_cast<int16_t>(holdProgress * hw + 0.5f);
      if (fillW > 0) gfx->fillRect(hx, rowY, fillW, hh, COLOR_AMBER);
      fillEndX = hx + fillW;
    }
    int16_t textY = rowY + (hh - 3 * FONT_H) / 2;
    printOverFill(gfx, x + PAD + 8, textY, 3, COLOR_AMBER, rows[i].label, fillEndX);
    if (rows[i].value != nullptr && rows[i].value[0] != '\0') {
      int16_t vw = textWidth(rows[i].value, 3);
      printOverFill(gfx, x + BOX_W - PAD - 8 - vw, textY, 3, COLOR_AMBER, rows[i].value, fillEndX);
    }
  }

  uint16_t hintColor = busyText != nullptr ? COLOR_TEXT : COLOR_MUTED;
  printAt(gfx, x + (BOX_W - textWidth(hint, 2)) / 2, y + boxH - HINT_H + 14, 2, hintColor, hint);

  // Time left before the overlay closes by itself: a thin bar under the hint, emptying
  // towards the left. A press fills it again.
  if (timeLeft >= 0.0f) {
    if (timeLeft > 1.0f) timeLeft = 1.0f;
    const int16_t bx = x + PAD, bw = BOX_W - 2 * PAD, by = y + boxH - 9, bh = 3;
    int16_t left = static_cast<int16_t>(timeLeft * bw + 0.5f);
    gfx->fillRect(bx, by, bw, bh, COLOR_AMBER_DIM);
    if (left > 0) gfx->fillRect(bx, by, left, bh, COLOR_AMBER);
  }
}

void drawSdIndicator(Arduino_GFX *gfx, const BusStatus &bus, float breatheBrightness) {
  // Clear the whole footprint first so filled -> outline -> absent transitions leave no
  // stale pixels.
  fillBackground(gfx, SD_INDICATOR_RECT_X, SD_INDICATOR_RECT_Y, SD_INDICATOR_RECT_SIZE,
                 SD_INDICATOR_RECT_SIZE);
  if (!bus.sdCardPresent) return;

  if (bus.sdLogging) {
    gfx->fillCircle(SD_INDICATOR_CX, SD_INDICATOR_CY, SD_INDICATOR_RADIUS,
                    scaleBrightness(COLOR_AMBER, breatheBrightness));
  } else {
    gfx->drawCircle(SD_INDICATOR_CX, SD_INDICATOR_CY, SD_INDICATOR_RADIUS, COLOR_AMBER);
  }
}

void renderPage0(Arduino_GFX *gfx, const float signals[SIG_COUNT], const BusStatus &bus,
                 const IkeTelemetry &ike, float resolvedRpm, bool rpmFromIbus,
                 const LineGraph &knockGraph, float knockAdaptAvgDeg, const PdStatus &pd) {
  beginPage(gfx, bus, "ENGINE");

  // Left pane: RPM and MAP gauges side by side, temperatures in a 2x2 grid below. RPM
  // falls back to the I-Bus broadcast when the DME K-Line is down - accent blue and a
  // "*" flag that it is not DME-sourced.
  constexpr int16_t GAUGE_R = 96;
  constexpr int16_t GAUGE_CY = CONTENT_Y + 108;
  // Warm-up limit from oil temperature (see RPM_REDLINE_FOLLOWS_OIL_TEMP in
  // board_config.h), stepped one LED segment at a time.
  bool ms43 = bus.dme && bus.dmeMs43;
  float redline = ms43 ? RPM_REDLINE_MS43 : RPM_REDLINE;
  float warmLimit = redline;
  if (RPM_REDLINE_FOLLOWS_OIL_TEMP && !ms43) {
    float oil = bus.dme ? signals[SIG_OIL_TEMP] : bus.canOilC;
    float t = isfinite(oil) ? (oil - REDLINE_OIL_COLD_C) / (REDLINE_OIL_WARM_C - REDLINE_OIL_COLD_C)
                            : 0.0f;
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    float rise = floorf(t * (RPM_LIMIT_WARM - RPM_REDLINE_COLD) / RPM_LED_SEGMENT + 1e-3f) *
                 RPM_LED_SEGMENT;
    warmLimit = RPM_REDLINE_COLD + rise;
  }
  drawArcGauge(gfx, 122, GAUGE_CY, GAUGE_R, resolvedRpm, 0, RPM_GAUGE_MAX, redline,
               rpmFromIbus ? "RPM*" : "RPM", "", rpmFromIbus ? COLOR_ACCENT : COLOR_AMBER);
  drawRpmWarningLeds(gfx, 122, GAUGE_CY, GAUGE_R + 3, GAUGE_R + 11, 0, RPM_GAUGE_MAX,
                     RPM_LED_START, RPM_LED_SEGMENT, warmLimit, redline);
  drawArcGauge(gfx, 358, GAUGE_CY, GAUGE_R, signals[SIG_MANIFOLD_ABS_PRESSURE], 0, 2500, NAN,
               "MAP mbar", "", COLOR_AMBER);

  bool ambientFresh = ike.tempValid && (millis() - ike.tempUpdateMs < IBUS_TEMP_STALE_AFTER_MS);
  char bufClt[8], bufOil[8], bufIat[8], bufAmb[8];
  // One reading in deg C, shown in the chosen unit (units.h); "--" when it isn't there.
  auto temp = [](char *out, size_t n, float c) {
    if (isfinite(c)) {
      snprintf(out, n, "%3.0f%s", static_cast<double>(displayTemp(c)), tempUnitLetter());
    } else {
      snprintf(out, n, " --%s", tempUnitLetter());
    }
  };
  // Coolant, oil and intake air come from the DME (K-Line). Without it, these signals
  // hold an unconverted zero (raw 0 reads as -48 C), so show the DME's PT-CAN broadcasts
  // instead (coolant, oil), then the cluster's I-Bus coolant, else "--".
  if (bus.dme) {
    temp(bufClt, sizeof(bufClt), signals[SIG_ENGINE_TEMP]);
    temp(bufOil, sizeof(bufOil), signals[SIG_OIL_TEMP]);
    temp(bufIat, sizeof(bufIat), signals[SIG_INTAKE_AIR_TEMP]);
  } else {
    temp(bufClt, sizeof(bufClt),
         isfinite(bus.canCoolantC) ? bus.canCoolantC
         : ambientFresh            ? static_cast<float>(ike.coolantTempC)
                                   : NAN);
    temp(bufOil, sizeof(bufOil), bus.canOilC);
    temp(bufIat, sizeof(bufIat), NAN);
  }
  temp(bufAmb, sizeof(bufAmb), ambientFresh ? static_cast<float>(ike.ambientTempC) : NAN);
  constexpr int16_t TEMP_COL0 = 24, TEMP_COL1 = 258;
  constexpr int16_t TEMP_ROW0 = 252, TEMP_ROW1 = 308;
  drawTempReading(gfx, TEMP_COL0, TEMP_ROW0, ICON_COOLANT_BITMAP, ICON_COOLANT_WIDTH,
                  ICON_COOLANT_HEIGHT, bufClt);
  drawTempReading(gfx, TEMP_COL1, TEMP_ROW0, ICON_OIL_BITMAP, ICON_OIL_WIDTH, ICON_OIL_HEIGHT,
                  bufOil);
  drawTempReading(gfx, TEMP_COL0, TEMP_ROW1, ICON_INTAKE_AIR_BITMAP, ICON_INTAKE_AIR_WIDTH,
                  ICON_INTAKE_AIR_HEIGHT, bufIat);
  drawTempReading(gfx, TEMP_COL1, TEMP_ROW1, ICON_AMBIENT_BITMAP, ICON_AMBIENT_WIDTH,
                  ICON_AMBIENT_HEIGHT, bufAmb);

  // Right pane: knock. The MS43 keeps it in RAM at an address that changes with its
  // software, so it isn't read there (dme_signals.cpp).
  if (bus.dme && bus.dmeMs43) {
    drawNotAvailable(gfx, PANE_W, CONTENT_Y, PANE_W, CONTENT_H, "(knock: not read from the MS43)");
    endPage(gfx, bus, pd, true);
    return;
  }
  char buf[48];
  snprintf(buf, sizeof(buf), "Knock adaptation avg: %+.2f deg", static_cast<double>(knockAdaptAvgDeg));
  printAt(gfx, GRAPH_X, LEGEND_Y, 2, COLOR_TEXT, buf);
  knockGraph.draw(gfx, GRAPH_X, GRAPH_Y, GRAPH_W, GRAPH_H, "Knock retard [deg] cyl 1-6",
                  knockColors());

  endPage(gfx, bus, pd, true);
}

void renderPage1(Arduino_GFX *gfx, const float signals[SIG_COUNT], const BusStatus &bus,
                 const IkeTelemetry &ike, const LineGraph &vanosGraph, const PdStatus &pd) {
  beginPage(gfx, bus, "DRIVELINE");

  char buf[40];
  float speed = signals[SIG_VEHICLE_SPEED];
  if (isfinite(speed)) {
    snprintf(buf, sizeof(buf), "%3.0f", static_cast<double>(displaySpeed(speed)));
  } else {
    snprintf(buf, sizeof(buf), " --");
  }
  int16_t x = printAt(gfx, 16, CONTENT_Y + 6, 6, COLOR_AMBER, buf);
  printAt(gfx, x + 10, CONTENT_Y + 30, 3, COLOR_AMBER, speedUnitName());

  // Free cross-check from the I-Bus (instrument cluster broadcast) - independent of the
  // DME K-Line, so it still shows even if DS2 is down.
  bool speedRpmFresh =
      ike.speedRpmValid && (millis() - ike.speedRpmUpdateMs < IBUS_STALE_AFTER_MS);
  if (speedRpmFresh) {
    snprintf(buf, sizeof(buf), "I-Bus: %.0f %s  %u rpm",
             static_cast<double>(displaySpeed(static_cast<float>(ike.speedKmh))), speedUnitName(),
             ike.rpm);
  } else {
    snprintf(buf, sizeof(buf), "I-Bus: --");
  }
  printAt(gfx, 16, CONTENT_Y + 62, 2, COLOR_MUTED, buf);

  struct BarSpec {
    float value;
    float minVal, maxVal;
    const char *label;
    const char *unit;
  };
  const BarSpec bars[] = {
      {signals[SIG_THROTTLE_ACTUAL], 0, 100, "Throttle Actual", "%"},
      {signals[SIG_THROTTLE_TARGET], 0, 100, "Throttle Target", "%"},
      // PT-CAN's pedal (every 10-20 ms) when it's there, else the DME's K-Line reading.
      {isfinite(bus.canPedalPercent) ? bus.canPedalPercent : signals[SIG_PEDAL_ANGLE_1], 0, 100,
       "Pedal Angle", "%"},
      {signals[SIG_LAMBDA_INTEGRATOR_BANK_1], 0.8f, 1.2f, "Lambda Bank 1", ""},
      {signals[SIG_LAMBDA_INTEGRATOR_BANK_2], 0.8f, 1.2f, "Lambda Bank 2", ""},
  };
  constexpr int16_t BAR_TOP = CONTENT_Y + 90;
  constexpr int16_t BAR_ROW_H = 47;
  for (uint8_t i = 0; i < 5; i++) {
    drawBarGauge(gfx, 16, BAR_TOP + i * BAR_ROW_H, PANE_W - 32, 20, bars[i].value,
                 bars[i].minVal, bars[i].maxVal, bars[i].label, bars[i].unit, COLOR_AMBER);
  }

  // Right pane: VANOS, with a colour-keyed legend.
  static const char *const LEGEND[4] = {"IN act", "IN tgt", "EX act", "EX tgt"};
  int16_t lx = GRAPH_X;
  bool ms43 = bus.dme && bus.dmeMs43;  // actual positions only (no targets)
  for (uint8_t i = 0; i < 4; i++) {
    if (ms43 && (i == 1 || i == 3)) continue;
    lx = printAt(gfx, lx, LEGEND_Y, 2, vanosColors()[i], LEGEND[i]) + 30;
  }
  // The MS43 gives cam positions in crank degrees (exhaust drawn without its minus sign)
  // and no targets (dme_signals.cpp): its graph has its own scale (main.cpp).
  vanosGraph.draw(gfx, GRAPH_X, GRAPH_Y, GRAPH_W, GRAPH_H,
                  bus.dme && bus.dmeMs43 ? "VANOS cam position [deg crank]"
                                         : "VANOS actual vs target [deg]",
                  vanosColors());

  endPage(gfx, bus, pd, true);
}

void renderPage2(Arduino_GFX *gfx, const BusStatus &bus, const CanTorque &torque, float powerPs,
                 const LineGraph &torquePowerGraph, const PdStatus &pd) {
  beginPage(gfx, bus, "TORQUE");

  bool fresh = torque.valid && (millis() - torque.updateMs < CAN_STALE_AFTER_MS);
  if (!bus.canBus || !fresh) {
    drawNoSignal(gfx, 0, CONTENT_Y, PANE_W, CONTENT_H, "CAN",
                 !bus.canBus ? "not connected" : "no torque message");
  } else {
    // Staircase bar (torque-driven) on top, big "XXX Nm" in amber (measured) and
    // "YYY PS" in accent blue (derived from torque x RPM) below.
    drawStaircaseGauge(gfx, 24, 90, PANE_W - 48, 120, torque.torqueNm, 0, 500, COLOR_AMBER,
                       COLOR_AMBER_DIM);
    char buf[24];
    snprintf(buf, sizeof(buf), "%.0f", static_cast<double>(torque.torqueNm));
    int16_t x = printAt(gfx, 24, 250, 6, COLOR_AMBER, buf);
    printAt(gfx, x + 8, 274, 3, COLOR_AMBER, "Nm");
    snprintf(buf, sizeof(buf), "%.0f", static_cast<double>(powerPs));
    x = printAt(gfx, 262, 250, 6, COLOR_ACCENT, buf);
    printAt(gfx, x + 8, 274, 3, COLOR_ACCENT, "PS");
  }

  if (!bus.canBus) {
    drawNoSignal(gfx, PANE_W, CONTENT_Y, PANE_W, CONTENT_H, "CAN", "not connected");
  } else {
    int16_t lx = printAt(gfx, GRAPH_X, LEGEND_Y, 2, COLOR_AMBER, "Torque (Nm)") + 30;
    printAt(gfx, lx, LEGEND_Y, 2, COLOR_ACCENT, "Power (PS)");
    // Torque (measured) in the theme colour, power (derived) in the accent blue.
    const uint16_t torquePowerColors[2] = {COLOR_AMBER, COLOR_ACCENT};
    torquePowerGraph.draw(gfx, GRAPH_X, GRAPH_Y, GRAPH_W, GRAPH_H, "Torque / power history",
                          torquePowerColors);
  }

  endPage(gfx, bus, pd, true);
}

void renderPage3(Arduino_GFX *gfx, const BusStatus &bus, const PdStatus &pd) {
  beginPage(gfx, bus, "USB-C POWER");

  char volts[12], amps[12], watts[12];
  formatPdValues(pd, volts, sizeof(volts), amps, sizeof(amps), watts, sizeof(watts));
  if (!pd.outputOn) snprintf(volts, sizeof(volts), "0.0");

  struct Column {
    const char *value;
    const char *label;
    uint16_t color;
  };
  const Column columns[3] = {
      {volts, "VOLTS", COLOR_AMBER},
      {amps, "AMPS", COLOR_AMBER},
      {watts, "WATTS", COLOR_ACCENT},
  };
  constexpr int16_t COLUMN_W = SCREEN_WIDTH / 3;
  for (uint8_t i = 0; i < 3; i++) {
    int16_t cx = COLUMN_W * i + COLUMN_W / 2;
    printAt(gfx, cx - textWidth(columns[i].value, 9) / 2, 62, 9, columns[i].color,
            columns[i].value);
    printAt(gfx, cx - textWidth(columns[i].label, 3) / 2, 146, 3, COLOR_MUTED,
            columns[i].label);
  }

  char buf[96];
  bool fault = pd.state == PdState::Fault || pd.state == PdState::OverPower ||
               pd.state == PdState::OverTemp;
  int16_t x = printAt(gfx, 24, 196, 3, fault ? RGB565_RED : COLOR_TEXT, pdStateName(pd.state));
  if (pd.ccPin != 0) {
    snprintf(buf, sizeof(buf), "device on CC%u", pd.ccPin);
    printAt(gfx, x + 24, 200, 2, COLOR_MUTED, buf);
  }
  // U18's temperature (thermal limit), right-aligned on the same line.
  if (pd.tempSensor) {
    bool limited = pd.budgetMw < PD_MAX_POWER_MW;
    if (!pd.tempValid) {
      snprintf(buf, sizeof(buf), "U18 temp: no reading");
    } else if (pd.state == PdState::OverTemp) {
      snprintf(buf, sizeof(buf), "U18 %.0f %s - cooling to %.0f %s",
               static_cast<double>(displayTemp(pd.tempC)), tempUnitLetter(),
               static_cast<double>(displayTemp(PD_THERMAL_RESUME_C)), tempUnitLetter());
    } else if (limited) {
      snprintf(buf, sizeof(buf), "U18 %.0f %s - limited to %.0f W",
               static_cast<double>(displayTemp(pd.tempC)), tempUnitLetter(),
               static_cast<double>(pd.budgetMw) / 1000.0);
    } else {
      snprintf(buf, sizeof(buf), "U18 %.0f %s", static_cast<double>(displayTemp(pd.tempC)),
               tempUnitLetter());
    }
    uint16_t color = (pd.state == PdState::OverTemp || !pd.tempValid) ? RGB565_RED
                     : limited                                       ? COLOR_AMBER
                                                                     : COLOR_MUTED;
    printAt(gfx, SCREEN_WIDTH - 24 - textWidth(buf, 2), 200, 2, color, buf);
  }

  // What the device asked for, and what was agreed - or, after an over-power cut-out,
  // what it drew.
  if (pd.state == PdState::OverPower) {
    snprintf(buf, sizeof(buf), "Output off: drew %.1f W at %.0f V, limit %.1f W (+%u%%)",
             static_cast<double>(pd.overPowerMw) / 1000.0, static_cast<double>(pd.overPowerMv) / 1000.0,
             static_cast<double>(pd.overPowerLimitMw) / 1000.0,
             static_cast<unsigned>(PD_OVER_POWER_MARGIN_PCT));
    printAt(gfx, 24, 234, 2, RGB565_RED, buf);
    printAt(gfx, 24, 260, 2, RGB565_RED, "Unplug the device to switch the port back on.");
  } else if (pd.requestSeen) {
    snprintf(buf, sizeof(buf), "Asked:  %u V (profile %u) at %.2f A, max %.2f A%s",
             pd.requestedMv / 1000, pd.requestedProfile,
             static_cast<double>(pd.requestedMa) / 1000.0,
             static_cast<double>(pd.requestedMaxMa) / 1000.0,
             pd.capabilityMismatch ? " - wants more" : "");
    printAt(gfx, 24, 234, 2, COLOR_TEXT, buf);
    if (!pd.requestAccepted) {
      snprintf(buf, sizeof(buf), "Agreed: nothing - request rejected");
      printAt(gfx, 24, 260, 2, RGB565_RED, buf);
    } else if (pd.state == PdState::Contract) {
      snprintf(buf, sizeof(buf), "Agreed: %.0f V at up to %.2f A (%.0f W), converter limit %.2f A",
               static_cast<double>(pd.voltageMv) / 1000.0, static_cast<double>(pd.contractMa) / 1000.0,
               static_cast<double>(pd.voltageMv) * pd.contractMa / 1e6,
               static_cast<double>(pd.currentLimitMa) / 1000.0);
      printAt(gfx, 24, 260, 2, COLOR_ACCENT, buf);
    } else {
      printAt(gfx, 24, 260, 2, COLOR_MUTED, "Agreed: changing voltage...");
    }
  } else if (pd.state == PdState::TypeCOnly) {
    printAt(gfx, 24, 234, 2, COLOR_TEXT, "Asked:  nothing - the device does not use USB PD");
    snprintf(buf, sizeof(buf), "Agreed: 5 V, up to %.1f A (USB-C current advertisement)",
             static_cast<double>(PD_MAX_CURRENT_MA) / 1000.0);
    printAt(gfx, 24, 260, 2, COLOR_ACCENT, buf);
  } else if (pd.outputOn) {
    printAt(gfx, 24, 234, 2, COLOR_MUTED, "Asked:  waiting for the device...");
  }

  // What the port offers, straight from board_config.h.
  int n = snprintf(buf, sizeof(buf), "Offers:");
  for (uint8_t i = 0; i < PD_SOURCE_PDO_COUNT && n < static_cast<int>(sizeof(buf)) - 16; i++) {
    n += snprintf(buf + n, sizeof(buf) - n, " %uV/%.1fA", PD_SOURCE_VOLTAGES_MV[i] / 1000,
                  static_cast<double>(pdOfferMa(PD_SOURCE_VOLTAGES_MV[i], pd.budgetMw)) / 1000.0);
  }
  snprintf(buf + n, sizeof(buf) - n, "  (max %.1f W%s)", static_cast<double>(pd.budgetMw) / 1000.0,
           pd.budgetMw < PD_MAX_POWER_MW ? ", hot" : "");
  printAt(gfx, 24, 292, 2, COLOR_MUTED, buf);

  if (pd.faultShortCircuit || pd.faultOverVoltage || pd.faultOverCurrent) {
    snprintf(buf, sizeof(buf), "Converter flagged:%s%s%s", pd.faultShortCircuit ? " short circuit" : "",
             pd.faultOverVoltage ? " over-voltage" : "", pd.faultOverCurrent ? " current limit" : "");
    printAt(gfx, 24, 318, 2, RGB565_RED, buf);
  }
  printAt(gfx, 24, 350, 2, COLOR_MUTED,
          pd.currentValid ? "Voltage is the converter set-point; current is measured."
                          : "Voltage is the converter set-point; current sensing is off.");

  endPage(gfx, bus, pd, false);
}

namespace {
// Word-wraps `text` into at most `maxLines` lines of `maxChars` characters (fixed-width
// font), breaking at spaces where it can. The last line ends in "..." if text is left.
uint8_t wrapText(const char *text, size_t maxChars, char lines[][64], uint8_t maxLines) {
  if (maxChars > 63) maxChars = 63;
  uint8_t count = 0;
  const char *p = text;
  while (*p != '\0' && count < maxLines) {
    while (*p == ' ') p++;
    size_t left = strlen(p);
    if (left == 0) break;
    size_t take = left;
    if (left > maxChars) {
      take = maxChars;
      size_t space = take;
      while (space > 0 && p[space] != ' ') space--;
      if (space > maxChars / 3) take = space;  // break at the last space that fits
    }
    memcpy(lines[count], p, take);
    lines[count][take] = '\0';
    p += take;
    count++;
  }
  while (*p == ' ') p++;
  if (*p != '\0' && count > 0) {
    char *last = lines[count - 1];
    size_t n = strlen(last);
    if (n + 3 > maxChars) n = maxChars - 3;
    strcpy(last + n, "...");
  }
  return count;
}

// Draws a 4-bit alpha mask enlarged `scale` times in `color`, blended over the page
// background (COLOR_BG; with the retro look's dithered background the soft edge is a
// close match rather than exact).
void drawAlphaIcon(Arduino_GFX *gfx, int16_t x, int16_t y, const uint8_t *alpha, int16_t w,
                   int16_t h, uint8_t scale, uint16_t color) {
  uint16_t shades[16];
  uint8_t fr = (color >> 11) & 0x1F, fg = (color >> 5) & 0x3F, fb = color & 0x1F;
  uint8_t br = (COLOR_BG >> 11) & 0x1F, bg = (COLOR_BG >> 5) & 0x3F, bb = COLOR_BG & 0x1F;
  for (int a = 0; a < 16; a++) {
    uint16_t r = (fr * a + br * (15 - a)) / 15;
    uint16_t g = (fg * a + bg * (15 - a)) / 15;
    uint16_t b = (fb * a + bb * (15 - a)) / 15;
    shades[a] = static_cast<uint16_t>((r << 11) | (g << 5) | b);
  }
  gfx->startWrite();
  for (int16_t row = 0; row < h; row++) {
    for (int16_t col = 0; col < w; col++) {
      uint8_t byte = alpha[(row * w + col) / 2];
      uint8_t a = (col & 1) ? (byte & 0x0F) : (byte >> 4);
      if (a == 0) continue;
      gfx->writeFillRect(x + col * scale, y + row * scale, scale, scale, shades[a]);
    }
  }
  gfx->endWrite();
}
// Google Maps' route bar, drawn the way Android 16 draws it in the notification
// (NotificationProgressBar): rounded parts with a gap between segments; the stretch
// already driven is a part of its own (light grey, no gap to the rest of its segment);
// parts too short to see are stretched to a minimum width - the driven part too, so the
// grey shows from the first metres - and the others give up the room; a round tracker
// with an arrow sits where the driven part ends. (x, y) is the bar's top-left; positions
// are 0..NAV_ROUTE_SCALE.
void drawRouteBar(Arduino_GFX *gfx, int16_t x, int16_t y, int16_t w, const NavState &nav,
                  bool stale) {
  constexpr int16_t H = 12;          // bar thickness (rounded ends: radius H/2)
  constexpr int16_t GAP = 6;         // between segments
  constexpr float MIN_PART_W = 20.f; // ~16 dp of the phone's bar, at this bar's width
  constexpr int16_t TRACKER_R = 15;
  // The driven part's minimum: wide enough that grey shows beside the tracker that sits
  // on its end (on the phone, about 5 % of the bar early in a trip).
  constexpr float MIN_DRIVEN_W = 40.f;
  constexpr uint8_t MAX_PARTS = NAV_ROUTE_MAX_SEGMENTS + 1;
  if (nav.routeSegments == 0) return;

  // Split the segments into parts: the one the car is in becomes driven + to go.
  struct Part {
    float start, len;  // route units
    float px, pw;      // pixels
    uint16_t color;
    bool driven, gapBefore;
  } part[MAX_PARTS];
  uint8_t n = 0;
  const float progress = nav.routeProgress;
  uint16_t prev = 0;
  // A segment can be very short, even 0 long after rounding (Google Maps sends the
  // stretch already driven as a grey segment of its own): it still gets a part, which the
  // minimum width below makes visible.
  for (uint8_t i = 0; i < nav.routeSegments && n < MAX_PARTS; i++) {
    uint16_t end = (i + 1 == nav.routeSegments) ? NAV_ROUTE_SCALE : nav.segment[i].pos;
    if (end < prev) continue;
    const uint16_t color = nav.segment[i].color;
    const bool gap = n > 0;  // between segments, not before the first
    if (progress > prev && progress < end && n + 1 < MAX_PARTS) {
      part[n] = {static_cast<float>(prev), progress - prev, 0, 0, color, true, gap};
      n++;
      part[n] = {progress, end - progress, 0, 0, color, false, false};
      n++;
    } else {
      part[n] = {static_cast<float>(prev), static_cast<float>(end - prev), 0, 0, color,
                 progress >= end, gap};
      n++;
    }
    prev = end;
  }
  if (n == 0) return;
  uint8_t gaps = 0;
  for (uint8_t i = 0; i < n; i++) gaps += part[i].gapBefore ? 1 : 0;
  const float avail = static_cast<float>(w - GAP * gaps);
  float total = 0;
  for (uint8_t i = 0; i < n; i++) total += part[i].len;
  if (total <= 0 || avail <= 0) return;
  // Stretch the short ones; take the room from the others in proportion to their width.
  float deficit = 0, spare = 0;
  for (uint8_t i = 0; i < n; i++) {
    const float minW = part[i].driven ? MIN_DRIVEN_W : MIN_PART_W;
    part[i].pw = part[i].len / total * avail;
    if (part[i].pw < minW) deficit += minW - part[i].pw;
    else spare += part[i].pw - minW;
  }
  if (deficit > 0 && spare > deficit) {
    for (uint8_t i = 0; i < n; i++) {
      const float minW = part[i].driven ? MIN_DRIVEN_W : MIN_PART_W;
      if (part[i].pw < minW) part[i].pw = minW;
      else part[i].pw -= deficit * (part[i].pw - minW) / spare;
    }
  }
  float cx = x;
  float trackerX = x;  // the end of the driven stretch
  for (uint8_t i = 0; i < n; i++) {
    if (part[i].gapBefore) cx += GAP;
    part[i].px = cx;
    cx += part[i].pw;
    if (part[i].driven) trackerX = cx;
  }
  if (NAV_ROUTE_LOG) {
    // The layout, when the route changes (the page is redrawn ~30 times a second).
    static uint32_t lastSig = 0;
    uint32_t sig = nav.routeProgress * 2654435761u ^ nav.routeSegments;
    for (uint8_t i = 0; i < nav.routeSegments; i++) sig = sig * 31 + nav.segment[i].pos + nav.segment[i].color;
    if (sig != lastSig) {
      lastSig = sig;
      Serial.printf("Nav bar: progress %u, %u parts, bar x %d..%d, tracker at %.1f\n",
                    nav.routeProgress, n, x, x + w, static_cast<double>(trackerX));
      for (uint8_t i = 0; i < n; i++) {
        Serial.printf("Nav bar:   part %u: route %.0f+%.0f -> x %.1f w %.1f %s%s color %04X\n", i,
                      static_cast<double>(part[i].start), static_cast<double>(part[i].len),
                      static_cast<double>(part[i].px), static_cast<double>(part[i].pw),
                      part[i].driven ? "DRIVEN" : "ahead", part[i].gapBefore ? " gap" : "",
                      part[i].color);
      }
    }
  }
  // A route position -> screen x: the same fraction of its part as on the route.
  auto toX = [&](float pos) -> float {
    for (uint8_t i = 0; i < n; i++) {
      if (pos <= part[i].start + part[i].len || i + 1 == n) {
        float f = part[i].len > 0 ? (pos - part[i].start) / part[i].len : 0.f;
        if (f < 0) f = 0;
        if (f > 1) f = 1;
        return part[i].px + f * part[i].pw;
      }
    }
    return static_cast<float>(x + w);
  };

  const uint16_t drivenColor = stale ? COLOR_LINE : COLOR_SOFT;
  for (uint8_t i = 0; i < n; i++) {
    int16_t sx = static_cast<int16_t>(part[i].px + 0.5f);
    int16_t sw = static_cast<int16_t>(part[i].px + part[i].pw + 0.5f) - sx;
    if (sw < H) sw = H;
    uint16_t color = part[i].driven ? drivenColor : stale ? COLOR_MUTED : part[i].color;
    gfx->fillRoundRect(sx, y, sw, H, H / 2, color);
  }
  for (uint8_t i = 0; i < nav.routePoints; i++) {
    int16_t ptx = static_cast<int16_t>(toX(nav.point[i].pos) + 0.5f);
    gfx->fillCircle(ptx, y + H / 2, H / 2 + 3, RGB565_WHITE);
    gfx->fillCircle(ptx, y + H / 2, H / 2, stale ? COLOR_MUTED : nav.point[i].color);
  }

  // Tracker: Maps blue disc, white ring, white arrow pointing along the route.
  int16_t tx = static_cast<int16_t>(trackerX + 0.5f);
  if (tx < x + TRACKER_R) tx = x + TRACKER_R;
  if (tx > x + w - TRACKER_R) tx = x + w - TRACKER_R;
  const int16_t ty = y + H / 2;
  const uint16_t trackerBlue = stale ? COLOR_MUTED : RGB565(26, 115, 232);
  gfx->fillCircle(tx, ty, TRACKER_R, RGB565_WHITE);
  gfx->fillCircle(tx, ty, TRACKER_R - 3, trackerBlue);
  gfx->fillTriangle(tx - 5, ty - 7, tx - 5, ty + 7, tx + 7, ty, RGB565_WHITE);
  gfx->fillTriangle(tx - 5, ty - 7, tx - 2, ty, tx - 5, ty + 7, trackerBlue);  // notch
}
}  // namespace

void renderNavPage(Arduino_GFX *gfx, const BusStatus &bus, const NavState &nav,
                   const uint8_t *icon, uint32_t nowMs, const PdStatus &pd) {
  beginPage(gfx, bus, "NAV");
  // The phone link's state is PHONE in the status row (drawStatusRow()).

  int16_t cx = SCREEN_WIDTH / 2;

  // Pairing (settings overlay > Pair phone): the passkey to type in on the phone, or what
  // to do to get one; a few seconds of "PAIRED" afterwards.
  bool justPaired = nav.pairedAtMs != 0 && nowMs - nav.pairedAtMs < 6000;
  if (nav.pairing || justPaired) {
    char buf[80];
    if (justPaired && !nav.pairing) {
      printAt(gfx, cx - textWidth("PAIRED", 6) / 2, 140, 6, COLOR_GOOD, "PAIRED");
      const char *line = "This phone can now send directions";
      printAt(gfx, cx - textWidth(line, 3) / 2, 230, 3, COLOR_SOFT, line);
    } else if (nav.passkeyShown) {
      const char *line = "Enter this passkey on the phone";
      printAt(gfx, cx - textWidth(line, 3) / 2, 96, 3, COLOR_SOFT, line);
      snprintf(buf, sizeof(buf), "%06lu", static_cast<unsigned long>(nav.passkey));
      printAt(gfx, cx - textWidth(buf, 9) / 2, 156, 9, COLOR_AMBER, buf);
    } else {
      printAt(gfx, cx - textWidth("PAIRING", 6) / 2, 110, 6, COLOR_AMBER, "PAIRING");
      bool failed = nav.pairFailedAtMs != 0 && nowMs - nav.pairFailedAtMs < 8000;
      const char *line = failed          ? "That didn't work - tap Pair in the app to try again"
                         : nav.connected ? "Accept the pairing request on the phone"
                                         : "Open E46 Nav on the phone and tap Pair";
      printAt(gfx, cx - textWidth(line, 3) / 2, 200, 3, failed ? RGB565_RED : COLOR_SOFT, line);
    }
    if (nav.pairing) {
      uint32_t s = (nav.pairingLeftMs + 999) / 1000;
      snprintf(buf, sizeof(buf), "Pairing closes in %lu:%02lu", static_cast<unsigned long>(s / 60),
               static_cast<unsigned long>(s % 60));
      printAt(gfx, cx - textWidth(buf, 2) / 2, 300, 2, COLOR_MUTED, buf);
    }
    endPage(gfx, bus, pd, true);
    return;
  }

  if (!nav.active) {
    const char *line1;
    const char *line2;
    if (!NAV_BLE_ENABLED) {
      line1 = "NAVIGATION OFF";
      line2 = "NAV_BLE_ENABLED is false in board_config.h";
    } else if (nav.failed) {
      line1 = "NO BLUETOOTH";
      line2 = "The ESP32-C6 did not start Bluetooth (make c6-flash?)";
    } else if (nav.connected && !nav.authenticated) {
      line1 = "PHONE NOT PAIRED";
      line2 = "Long-press the button: Settings > Phone > Pair phone";
    } else if (!nav.connected && nav.pairedPhones == 0) {
      line1 = "NO PHONE PAIRED";
      line2 = "Long-press the button: Settings > Phone > Pair phone";
    } else if (!nav.connected) {
      line1 = "NO PHONE";
      line2 = "Open the E46 Nav app on the phone";
    } else {
      line1 = "NO ROUTE";
      line2 = "Start navigation in Google Maps";
    }
    printAt(gfx, cx - textWidth(line1, 4) / 2, 160, 4, COLOR_AMBER, line1);
    printAt(gfx, cx - textWidth(line2, 2) / 2, 210, 2, COLOR_SOFT, line2);
    endPage(gfx, bus, pd, true);
    return;
  }

  bool stale = nav.updatedMs != 0 && static_cast<uint32_t>(nowMs - nav.updatedMs) > NAV_STALE_MS;
  uint16_t mainColor = stale ? COLOR_MUTED : COLOR_AMBER;
  uint16_t textColor = stale ? COLOR_MUTED : COLOR_TEXT;

  // The arrow: 96 x 96 drawn 2x, in a 192 px square at the left.
  constexpr int16_t ICON_X = 32;
  constexpr int16_t ICON_Y = 80;
  constexpr uint8_t ICON_SCALE = 2;
  if (icon != nullptr) {
    drawAlphaIcon(gfx, ICON_X, ICON_Y, icon, NAV_ICON_W, NAV_ICON_H, ICON_SCALE, mainColor);
  } else {
    gfx->drawRect(ICON_X, ICON_Y, NAV_ICON_W * ICON_SCALE, NAV_ICON_H * ICON_SCALE, COLOR_LINE);
  }

  // Distance, large; instruction under it, wrapped.
  constexpr int16_t TEXT_X = ICON_X + NAV_ICON_W * ICON_SCALE + 40;  // 264
  constexpr int16_t TEXT_W = SCREEN_WIDTH - TEXT_X - 24;
  // Sizes the smooth font has (smooth_font.h): 9, else 6, else 4.
  uint8_t distSize = 9;
  if (textWidth(nav.distance, distSize) > TEXT_W) distSize = 6;
  if (textWidth(nav.distance, distSize) > TEXT_W) distSize = 4;
  printAt(gfx, TEXT_X, 78, distSize, mainColor, nav.distance);

  char lines[3][64];
  uint8_t size = 4;
  uint8_t n = wrapText(nav.instruction, TEXT_W / (FONT_W * size), lines, 3);
  if (n == 3 || strlen(nav.instruction) > static_cast<size_t>(2 * TEXT_W / (FONT_W * size))) {
    size = 3;  // long instruction: smaller type, up to three lines
    n = wrapText(nav.instruction, TEXT_W / (FONT_W * size), lines, 3);
  }
  int16_t lineH = FONT_H * size + 10;
  int16_t y = 78 + FONT_H * distSize + 26;
  for (uint8_t i = 0; i < n; i++) printAt(gfx, TEXT_X, y + i * lineH, size, textColor, lines[i]);

  // Trip summary along the bottom, and Google Maps' route bar under it (when the phone
  // sends one: Android 16+), above the USB-C strip.
  constexpr int16_t TRIP_Y = 292;
  if (stale) {
    char buf[48];
    snprintf(buf, sizeof(buf), "No update for %lu s",
             static_cast<unsigned long>((nowMs - nav.updatedMs) / 1000));
    printAt(gfx, 32, TRIP_Y, 3, RGB565_RED, buf);
  } else {
    printAt(gfx, 32, TRIP_Y, 3, COLOR_SOFT, nav.trip);
  }
  if (nav.hasRoute && nav.routeSegments > 0) {
    drawRouteBar(gfx, 44, 332, SCREEN_WIDTH - 88, nav, stale);
  }
  endPage(gfx, bus, pd, true);
}
