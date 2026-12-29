#include "ui.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "board_config.h"
#include "splash_logo.h"

namespace {
constexpr float GAUGE_START_DEG = 135.0f;
constexpr float GAUGE_END_DEG = 405.0f;

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void polarPoint(int16_t cx, int16_t cy, float radius, float degrees, int16_t &x, int16_t &y) {
  float rad = degrees * DEG_TO_RAD;
  x = cx + static_cast<int16_t>(lroundf(radius * cosf(rad)));
  y = cy + static_cast<int16_t>(lroundf(radius * sinf(rad)));
}

// Solid ring segment between two angles, as two triangles.
void fillArcSegment(Arduino_GFX *gfx, int16_t cx, int16_t cy, float rInner, float rOuter,
                    float a0, float a1, uint16_t color) {
  int16_t x0, y0, x1, y1, x2, y2, x3, y3;
  polarPoint(cx, cy, rInner, a0, x0, y0);
  polarPoint(cx, cy, rOuter, a0, x1, y1);
  polarPoint(cx, cy, rInner, a1, x2, y2);
  polarPoint(cx, cy, rOuter, a1, x3, y3);
  gfx->fillTriangle(x0, y0, x1, y1, x3, y3, color);
  gfx->fillTriangle(x0, y0, x3, y3, x2, y2, color);
}
}  // namespace

uint16_t COLOR_AMBER = COLOR_CLASSIC_MAIN;
uint16_t COLOR_AMBER_DIM = COLOR_CLASSIC_DIM;
uint16_t COLOR_BG = RGB565_BLACK;
uint16_t COLOR_TEXT = RGB565_WHITE;
uint16_t COLOR_SOFT = RGB565_LIGHTGREY;
uint16_t COLOR_MUTED = RGB565_DARKGREY;
uint16_t COLOR_LINE = RGB565_DARKGREY;
uint16_t COLOR_ACCENT = COLOR_ACCENT_BLUE;
uint16_t COLOR_GOOD = RGB565_LIME;
uint16_t COLOR_NEEDLE = RGB565_WHITE;
uint16_t COLOR_LED_OFF = RGB565(40, 40, 40);

namespace {
const uint16_t KNOCK_MODERN[6] = {RGB565_RED, RGB565_ORANGE, RGB565_YELLOW,
                                  RGB565_LIME, RGB565_CYAN, RGB565_MAGENTA};
const uint16_t VANOS_MODERN[4] = {RGB565_CYAN, RGB565_BLUE, RGB565_ORANGE, RGB565_YELLOW};
// Retro: red through amber to pale yellow, far enough apart to tell the lines apart.
const uint16_t KNOCK_RETRO[6] = {RGB565(255, 0, 0),   RGB565(255, 72, 0),  RGB565(255, 128, 0),
                                 RGB565(255, 176, 0), RGB565(255, 220, 0), RGB565(255, 245, 150)};
const uint16_t VANOS_RETRO[4] = {RGB565(255, 220, 0), RGB565(255, 128, 0), RGB565(255, 40, 0),
                                 RGB565(255, 245, 150)};
}  // namespace

const uint16_t *knockColors() { return classicLook() ? KNOCK_RETRO : KNOCK_MODERN; }
const uint16_t *vanosColors() { return classicLook() ? VANOS_RETRO : VANOS_MODERN; }

namespace {
uint8_t backlightPercent = 100;  // last setBacklightPercent() value

// Retro background bleed, dithered: each 4x4 cell mixes the two nearest RGB565 levels of
// every channel by the Bayer matrix below. bleedLines holds one screen-wide line per row
// phase (y & 3), so a fill is one memcpy per line.
constexpr uint8_t BAYER4[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};
bool bleedDithered = false;
uint16_t bleedLines[4][SCREEN_WIDTH];

uint8_t ditherLevel(float level, uint8_t threshold16, uint8_t max) {
  if (!(level > 0.0f)) return 0;  // also catches NaN
  float whole = floorf(level);
  float frac = level - whole;
  int v = static_cast<int>(whole) + (frac * 16.0f > threshold16 + 0.5f ? 1 : 0);
  return static_cast<uint8_t>(v < 0 ? 0 : (v > max ? max : v));
}

// Recomputes COLOR_BG and the dither lines for the current look and backlight.
void updateBackground() {
  if (!classicLook()) {
    COLOR_BG = COLOR_MODERN_BG;
    bleedDithered = false;
    return;
  }
  // Where the backlight sits between its minimum and 100 % (1 when the minimum is 100 %:
  // the division would be 0/0, and NaN turned every channel to full scale - white).
  float t = 1.0f;
  if (BACKLIGHT_MIN_PERCENT < 100) {
    t = static_cast<float>(static_cast<int>(backlightPercent) - BACKLIGHT_MIN_PERCENT) /
        static_cast<float>(100 - BACKLIGHT_MIN_PERCENT);
  }
  t = clampf(t, 0.0f, 1.0f);
  float k = (RETRO_BLEED_DIM_PERCENT + t * (RETRO_BLEED_BRIGHT_PERCENT - RETRO_BLEED_DIM_PERCENT)) / 100.0f;
  // Target level of each channel in RGB565 units (fractional).
  float r = ((COLOR_CLASSIC_MAIN >> 11) & 0x1F) * k;
  float g = ((COLOR_CLASSIC_MAIN >> 5) & 0x3F) * k;
  float b = (COLOR_CLASSIC_MAIN & 0x1F) * k;
  COLOR_BG = scaleBrightness(COLOR_CLASSIC_MAIN, k);
  uint16_t tile[4][4];
  for (int y = 0; y < 4; y++) {
    for (int x = 0; x < 4; x++) {
      uint8_t th = BAYER4[y][x];
      tile[y][x] = static_cast<uint16_t>((ditherLevel(r, th, 31) << 11) |
                                         (ditherLevel(g, th, 63) << 5) | ditherLevel(b, th, 31));
    }
  }
  for (int y = 0; y < 4; y++) {
    for (int x = 0; x < SCREEN_WIDTH; x++) bleedLines[y][x] = tile[y][x & 3];
  }
  bleedDithered = true;
}
}  // namespace

void setClassicLook(bool on) {
  COLOR_AMBER = on ? COLOR_CLASSIC_MAIN : COLOR_MODERN_MAIN;
  COLOR_AMBER_DIM = on ? COLOR_CLASSIC_DIM : COLOR_MODERN_DIM;
  COLOR_TEXT = on ? RGB565(255, 196, 110) : RGB565_WHITE;
  COLOR_SOFT = on ? RGB565(240, 150, 40) : RGB565_LIGHTGREY;
  COLOR_MUTED = on ? RGB565(190, 90, 0) : RGB565_DARKGREY;
  COLOR_LINE = on ? RGB565(120, 50, 0) : RGB565_DARKGREY;
  COLOR_ACCENT = on ? RGB565(255, 214, 0) : COLOR_ACCENT_BLUE;
  COLOR_GOOD = on ? RGB565(255, 236, 60) : RGB565_LIME;
  COLOR_NEEDLE = on ? RGB565(255, 232, 140) : RGB565_WHITE;
  COLOR_LED_OFF = on ? RGB565(80, 30, 0) : RGB565(40, 40, 40);
  updateBackground();
}

void fillBackground(Arduino_GFX *gfx, int16_t x, int16_t y, int16_t w, int16_t h) {
  // The dithered rows go wherever the display is drawing (always a PanelDisplay here) -
  // not straight into backBuffer(), which isn't what is shown while an H.264 video frame
  // is drawn on the panel directly (the settings overlay came out see-through there).
  PanelDisplay *panel = static_cast<PanelDisplay *>(gfx);
  if (!bleedDithered || panel->backBuffer() == nullptr || gfx->width() != SCREEN_WIDTH ||
      gfx->height() != SCREEN_HEIGHT) {
    gfx->fillRect(x, y, w, h, COLOR_BG);
    return;
  }
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > SCREEN_WIDTH) w = SCREEN_WIDTH - x;
  if (y + h > SCREEN_HEIGHT) h = SCREEN_HEIGHT - y;
  if (w <= 0 || h <= 0) return;
  for (int16_t row = y; row < y + h; row++) panel->writeRow(x, row, &bleedLines[row & 3][x], w);
}

bool classicLook() { return COLOR_AMBER == COLOR_CLASSIC_MAIN; }

int16_t textWidth(const char *text, uint8_t size) {
  return static_cast<int16_t>(strlen(text)) * FONT_W * size;
}

void setBacklightPercent(uint8_t percent) {
  if (percent > 100) percent = 100;
  if (percent != backlightPercent) {
    backlightPercent = percent;
    // The next frame picks the new bleed up (pages redraw their background every frame).
    updateBackground();
  }
  uint32_t maxDuty = (1u << BACKLIGHT_PWM_RESOLUTION_BITS) - 1;
  ledcWrite(LCD_BACKLIGHT_PIN, (maxDuty * percent) / 100);
}

void forceBacklightOff() {
  pinMode(LCD_BACKLIGHT_PIN, OUTPUT);
  digitalWrite(LCD_BACKLIGHT_PIN, LOW);  // SY7201 EN/PWM low = LED driver off
}

PanelDisplay *initDisplay() {
  PanelDisplay *display = new PanelDisplay();
  if (!display->begin()) Serial.println("Display: init failed - screen will stay dark");
  display->fillScreen(RGB565_BLACK);
  display->flush();
  // Let the panel scan out a couple of complete black frames (~20 ms each at 24 MHz PCLK)
  // before the backlight comes on, so nothing left over from power-up shows.
  delay(80);

  ledcAttach(LCD_BACKLIGHT_PIN, BACKLIGHT_PWM_FREQ_HZ, BACKLIGHT_PWM_RESOLUTION_BITS);
  setBacklightPercent(BACKLIGHT_FALLBACK_PERCENT);
  return display;
}

void drawSplashScreen(Arduino_GFX *gfx) {
  int16_t w = gfx->width(), h = gfx->height();
  fillBackground(gfx);
  gfx->drawBitmap(w / 2 - SPLASH_CAR_WIDTH / 2, h / 2 - SPLASH_CAR_HEIGHT / 2, SPLASH_CAR_BITMAP,
                  SPLASH_CAR_WIDTH, SPLASH_CAR_HEIGHT, COLOR_AMBER);
}

float sdBreatheWave(uint32_t nowMs) {
  float phase = static_cast<float>(nowMs % SD_BREATHE_PERIOD_MS) /
                static_cast<float>(SD_BREATHE_PERIOD_MS);
  return 0.5f + 0.5f * sinf(2.0f * PI * phase);
}

float sdBreatheBrightness(uint32_t nowMs) {
  return SD_BREATHE_MIN_BRIGHTNESS + sdBreatheWave(nowMs) * (1.0f - SD_BREATHE_MIN_BRIGHTNESS);
}

void drawMediaLoggingDot(Arduino_GFX *gfx, uint32_t nowMs, bool boxed) {
  const int16_t cx = MEDIA_LOG_DOT_BOX_X + MEDIA_LOG_DOT_BOX_W - 8 - MEDIA_LOG_DOT_R;
  const int16_t cy = MEDIA_LOG_DOT_BOX_Y + MEDIA_LOG_DOT_BOX_H / 2;
  if (boxed) {
    gfx->fillRect(MEDIA_LOG_DOT_BOX_X, MEDIA_LOG_DOT_BOX_Y, MEDIA_LOG_DOT_BOX_W,
                  MEDIA_LOG_DOT_BOX_H, RGB565_BLACK);
  }
  gfx->fillCircle(cx, cy, MEDIA_LOG_DOT_R, scaleBrightness(COLOR_AMBER, sdBreatheBrightness(nowMs)));
}

uint16_t scaleBrightness(uint16_t color565, float factor) {
  factor = clampf(factor, 0.0f, 1.0f);
  uint8_t r5 = (color565 >> 11) & 0x1F;
  uint8_t g6 = (color565 >> 5) & 0x3F;
  uint8_t b5 = color565 & 0x1F;
  r5 = static_cast<uint8_t>(r5 * factor + 0.5f);
  g6 = static_cast<uint8_t>(g6 * factor + 0.5f);
  b5 = static_cast<uint8_t>(b5 * factor + 0.5f);
  return static_cast<uint16_t>((r5 << 11) | (g6 << 5) | b5);
}

void drawBitmapScaled(Arduino_GFX *gfx, int16_t x, int16_t y, const uint8_t *bitmap, int16_t w,
                      int16_t h, uint8_t scale, uint16_t color) {
  int16_t byteWidth = (w + 7) / 8;
  for (int16_t row = 0; row < h; row++) {
    for (int16_t col = 0; col < w; col++) {
      uint8_t b = pgm_read_byte(bitmap + row * byteWidth + col / 8);
      if (b & (0x80 >> (col & 7))) gfx->fillRect(x + col * scale, y + row * scale, scale, scale, color);
    }
  }
}

void drawRpmWarningLeds(Arduino_GFX *gfx, int16_t cx, int16_t cy, int16_t rInner,
                        int16_t rOuter, float minVal, float maxVal, float start, float segment,
                        float amberFrom, float redFrom) {
  if (segment <= 0.0f || maxVal <= minVal) return;
  float degPerUnit = (GAUGE_END_DEG - GAUGE_START_DEG) / (maxVal - minVal);
  constexpr float GAP_DEG = 1.5f;  // dark gap between neighbouring LEDs
  constexpr uint16_t LED_AMBER = RGB565(255, 140, 0);
  for (float lo = start; lo + segment <= maxVal + 0.5f; lo += segment) {
    float a0 = GAUGE_START_DEG + (lo - minVal) * degPerUnit + GAP_DEG / 2;
    float a1 = GAUGE_START_DEG + (lo + segment - minVal) * degPerUnit - GAP_DEG / 2;
    uint16_t color = lo >= redFrom - 0.5f     ? RGB565_RED
                     : lo >= amberFrom - 0.5f ? LED_AMBER
                                              : COLOR_LED_OFF;
    fillArcSegment(gfx, cx, cy, rInner, rOuter, a0, a1, color);
  }
}

void drawArcGauge(Arduino_GFX *gfx, int16_t cx, int16_t cy, int16_t radius, float value,
                  float minVal, float maxVal, float redlineValue, const char *label,
                  const char *unit, uint16_t color) {
  float span = (maxVal > minVal) ? (maxVal - minVal) : 1.0f;
  // No reading (NAN: not available from this DME): empty arc, no needle, "--".
  bool hasValue = isfinite(value);
  float v = hasValue ? clampf(value, minVal, maxVal) : minVal;
  float valueAngle = GAUGE_START_DEG + (v - minVal) / span * (GAUGE_END_DEG - GAUGE_START_DEG);
  bool hasRedline = !isnan(redlineValue);
  float redlineAngle = GAUGE_END_DEG;
  if (hasRedline) {
    float r = clampf(redlineValue, minVal, maxVal);
    redlineAngle = GAUGE_START_DEG + (r - minVal) / span * (GAUGE_END_DEG - GAUGE_START_DEG);
  }

  float rInner = radius * 0.84f;
  // Background ticks every 9 degrees.
  for (float a = GAUGE_START_DEG; a <= GAUGE_END_DEG + 0.1f; a += 9.0f) {
    bool inRedline = hasRedline && a >= redlineAngle;
    fillArcSegment(gfx, cx, cy, rInner, radius, a - 0.6f, a + 0.6f,
                   inRedline ? RGB565_RED : COLOR_LINE);
  }
  // Solid progress arc up to the current value.
  constexpr float STEP = 3.0f;
  for (float a = GAUGE_START_DEG; a < valueAngle; a += STEP) {
    float a1 = a + STEP > valueAngle ? valueAngle : a + STEP;
    bool inRedline = hasRedline && a >= redlineAngle;
    fillArcSegment(gfx, cx, cy, rInner, radius, a, a1, inRedline ? RGB565_RED : color);
  }
  // Needle (a thin triangle) + hub.
  int16_t nx, ny, bx0, by0, bx1, by1;
  polarPoint(cx, cy, radius * 0.78f, valueAngle, nx, ny);
  polarPoint(cx, cy, 5, valueAngle + 90.0f, bx0, by0);
  polarPoint(cx, cy, 5, valueAngle - 90.0f, bx1, by1);
  if (hasValue) gfx->fillTriangle(nx, ny, bx0, by0, bx1, by1, COLOR_NEEDLE);
  gfx->fillCircle(cx, cy, 8, COLOR_NEEDLE);

  // Label and value sit in the open bottom of the sweep.
  gfx->setTextColor(color);
  gfx->setTextSize(2);
  gfx->setCursor(cx - textWidth(label, 2) / 2, cy + radius * 30 / 100);
  gfx->print(label);

  char buf[24];
  if (hasValue) {
    snprintf(buf, sizeof(buf), "%.0f%s", static_cast<double>(value), unit);
  } else {
    snprintf(buf, sizeof(buf), "--");
  }
  gfx->setTextSize(3);
  gfx->setCursor(cx - textWidth(buf, 3) / 2, cy + radius * 55 / 100);
  gfx->print(buf);
}

void drawBarGauge(Arduino_GFX *gfx, int16_t x, int16_t y, int16_t w, int16_t barH, float value,
                  float minVal, float maxVal, const char *label, const char *unit,
                  uint16_t color) {
  gfx->setTextColor(COLOR_TEXT);
  gfx->setTextSize(2);
  gfx->setCursor(x, y);
  gfx->print(label);

  // Narrow scales (lambda 0.8-1.2) need two decimals: with one, 0.96-1.04 all read 1.0.
  char buf[24];
  bool hasValue = isfinite(value);  // NAN: not available from this DME
  if (hasValue) {
    snprintf(buf, sizeof(buf), maxVal - minVal <= 2.0f ? "%.2f%s" : "%.1f%s",
             static_cast<double>(value), unit);
  } else {
    snprintf(buf, sizeof(buf), "--");
  }
  gfx->setCursor(x + w - textWidth(buf, 2), y);
  gfx->print(buf);

  int16_t barY = y + FONT_H * 2 + 3;
  gfx->drawRect(x, barY, w, barH, COLOR_LINE);
  float span = (maxVal > minVal) ? (maxVal - minVal) : 1.0f;
  if (!hasValue) return;
  float v = clampf(value, minVal, maxVal);
  int16_t fillW = static_cast<int16_t>((w - 2) * (v - minVal) / span);
  if (fillW > 0) gfx->fillRect(x + 1, barY + 1, fillW, barH - 2, color);
}

void drawStaircaseGauge(Arduino_GFX *gfx, int16_t x, int16_t y, int16_t w, int16_t h,
                        float value, float minVal, float maxVal, uint16_t barColor,
                        uint16_t dimColor) {
  constexpr uint8_t BAR_COUNT = 20;
  constexpr int16_t GAP = 4;
  float v = clampf(value, minVal, maxVal);
  float ratio = (maxVal > minVal) ? (v - minVal) / (maxVal - minVal) : 0.0f;
  uint8_t filledCount = static_cast<uint8_t>(ratio * BAR_COUNT + 0.5f);

  int16_t barW = (w - GAP * (BAR_COUNT - 1)) / BAR_COUNT;
  int16_t baseY = y + h;
  for (uint8_t i = 0; i < BAR_COUNT; i++) {
    // Ascending height left -> right: shortest bar ~22% of h, tallest = full h.
    int16_t barH = static_cast<int16_t>(h * (0.22f + 0.78f * i / (BAR_COUNT - 1)));
    int16_t bx = x + i * (barW + GAP);
    if (i < filledCount) {
      gfx->fillRect(bx, baseY - barH, barW, barH, barColor);
    } else {
      gfx->drawRect(bx, baseY - barH, barW, barH, dimColor);
    }
  }

  // Thin index tick at the exact value, independent of the coarser bar steps.
  int16_t tickX = x + static_cast<int16_t>(ratio * (w - 3));
  gfx->fillRect(tickX, y - 12, 3, 10, COLOR_NEEDLE);

  // Min/mid/max scale labels above the bars.
  gfx->setTextColor(COLOR_MUTED);
  gfx->setTextSize(2);
  char buf[16];
  int16_t labelY = y - 32;
  snprintf(buf, sizeof(buf), "%.0f", static_cast<double>(minVal));
  gfx->setCursor(x, labelY);
  gfx->print(buf);
  snprintf(buf, sizeof(buf), "%.0f", static_cast<double>((minVal + maxVal) / 2));
  gfx->setCursor(x + w / 2 - textWidth(buf, 2) / 2, labelY);
  gfx->print(buf);
  snprintf(buf, sizeof(buf), "%.0f", static_cast<double>(maxVal));
  gfx->setCursor(x + w - textWidth(buf, 2), labelY);
  gfx->print(buf);
}

void LineGraph::begin(uint8_t seriesCount, float minVal, float maxVal) {
  _seriesCount = seriesCount > GRAPH_MAX_SERIES ? GRAPH_MAX_SERIES : seriesCount;
  _minVal = minVal;
  _maxVal = maxVal;
  _count = 0;
  _head = 0;
}

void LineGraph::addSample(const float *values) {
  uint8_t idx = (_head + _count) % GRAPH_MAX_SAMPLES;
  for (uint8_t s = 0; s < _seriesCount; s++) _samples[s][idx] = values[s];
  if (_count < GRAPH_MAX_SAMPLES) {
    _count++;
  } else {
    _head = (_head + 1) % GRAPH_MAX_SAMPLES;
  }
}

void LineGraph::draw(Arduino_GFX *gfx, int16_t x, int16_t y, int16_t w, int16_t h,
                     const char *title, const uint16_t *colors) const {
  gfx->drawRect(x, y, w, h, COLOR_LINE);
  gfx->setTextColor(COLOR_TEXT);
  gfx->setTextSize(2);
  gfx->setCursor(x, y - FONT_H * 2 - 4);
  gfx->print(title);

  if (_count < 2) return;
  float span = (_maxVal > _minVal) ? (_maxVal - _minVal) : 1.0f;
  float xStep = static_cast<float>(w - 3) / (GRAPH_MAX_SAMPLES - 1);
  for (uint8_t s = 0; s < _seriesCount; s++) {
    int16_t prevX = 0, prevY = 0;
    bool havePrev = false;
    for (uint8_t i = 0; i < _count; i++) {
      uint8_t idx = (_head + i) % GRAPH_MAX_SAMPLES;
      // A missing reading (NAN: not from this DME) leaves a gap in the line.
      if (!isfinite(_samples[s][idx])) {
        havePrev = false;
        continue;
      }
      float v = clampf(_samples[s][idx], _minVal, _maxVal);
      int16_t px = x + 1 + static_cast<int16_t>((GRAPH_MAX_SAMPLES - _count + i) * xStep);
      int16_t py = y + h - 3 - static_cast<int16_t>((v - _minVal) / span * (h - 5));
      if (havePrev) {
        // Two passes one pixel apart: a single-pixel line is too faint on this panel.
        gfx->drawLine(prevX, prevY, px, py, colors[s]);
        gfx->drawLine(prevX, prevY + 1, px, py + 1, colors[s]);
      }
      prevX = px;
      prevY = py;
      havePrev = true;
    }
  }
}
