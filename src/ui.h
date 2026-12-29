// Display bring-up, backlight control and the gauge/graph drawing primitives used by
// pages.cpp. Everything is sized for the V2.2 board's single 960x400 landscape screen.
#pragma once

#include <Arduino_GFX_Library.h>

#include "display_panel.h"

// Creates and initialises the display and attaches the backlight PWM. Must be called
// once from setup(). The returned object is never null; check ok() on it.
PanelDisplay *initDisplay();

// Sets backlight brightness (0-100%) via hardware PWM on the SY7201's EN/PWM pin.
void setBacklightPercent(uint8_t percent);

// Holds the backlight off with a plain digitalWrite. Call this first thing in setup():
// until the ST7701S has been initialised and the frame buffer cleared, the panel shows
// whatever noise it powered up with.
void forceBacklightOff();

// Startup splash: the car line-art from splash_logo.h, amber on black, centred.
void drawSplashScreen(Arduino_GFX *gfx);

// --- Colour theme ------------------------------------------------------------------
// COLOR_AMBER / COLOR_AMBER_DIM are the theme's main colour, used for almost everything
// that isn't a status colour. With the classic look (the default) that is BMW's
// instrument-cluster orange (E36/E46/E39 era, roughly 605 nm; 255,170,0 read as yellow on
// this panel - lower green = redder). With it off it is the modern colour below.
// setClassicLook() switches between them; the "Retro look" option in the settings overlay
// does that together with the pixel/smooth text and remembers it in flash (main.cpp).
constexpr uint16_t COLOR_CLASSIC_MAIN = RGB565(255, 100, 0);
constexpr uint16_t COLOR_CLASSIC_DIM = RGB565(70, 28, 0);  // unfilled bar segments/outlines
constexpr uint16_t COLOR_MODERN_MAIN = RGB565(210, 228, 255);  // cool white
constexpr uint16_t COLOR_MODERN_DIM = RGB565(40, 46, 60);
// COLOR_BG: the dashboard pages' background. Black with the modern look; with the classic
// look a faint amber "backlight bleed" whose strength follows the backlight
// (RETRO_BLEED_*_PERCENT in board_config.h, updated by setBacklightPercent()). Photos and
// videos are not tinted. At these levels RGB565 only has a few steps (red moves in 1/31s),
// so fillBackground() paints the bleed with a 4x4 ordered dither of the two nearest
// levels: an even, in-between shade that changes smoothly with the backlight. COLOR_BG
// itself is the nearest single colour, for anything that needs just one.
constexpr uint16_t COLOR_MODERN_BG = RGB565_BLACK;
extern uint16_t COLOR_AMBER;
extern uint16_t COLOR_AMBER_DIM;
extern uint16_t COLOR_BG;
void setClassicLook(bool on);
bool classicLook();
// Paints the background (COLOR_BG, dithered with the retro look) over a rectangle, in
// screen coordinates; use it instead of fillRect(..., COLOR_BG) / fillScreen.
void fillBackground(Arduino_GFX *gfx, int16_t x, int16_t y, int16_t w, int16_t h);
inline void fillBackground(Arduino_GFX *gfx) { fillBackground(gfx, 0, 0, gfx->width(), gfx->height()); }
// Role colours for everything else, also switched by setClassicLook(). The modern look
// keeps white text, grey lines and secondary text, a blue accent and green "OK"; the
// retro look uses only shades of amber, yellow and red, like the original displays:
//   COLOR_TEXT    main text, gauge labels          white       / pale amber
//   COLOR_SOFT    secondary text, lighter          light grey  / light amber
//   COLOR_MUTED   secondary text, hints, scales    dark grey   / mid amber
//   COLOR_LINE    frames, separators, scale ticks  dark grey   / dark amber
//   COLOR_ACCENT  second value (power, watts...)   blue        / yellow
//   COLOR_GOOD    bus OK, Wi-Fi connected          green       / bright yellow
//   COLOR_NEEDLE  gauge needle and hub             white       / pale yellow
//   COLOR_LED_OFF unlit shift lights               dark grey   / dark amber
// Red stays red in both.
constexpr uint16_t COLOR_ACCENT_BLUE = RGB565(130, 160, 255);
extern uint16_t COLOR_TEXT;
extern uint16_t COLOR_SOFT;
extern uint16_t COLOR_MUTED;
extern uint16_t COLOR_LINE;
extern uint16_t COLOR_ACCENT;
extern uint16_t COLOR_GOOD;
extern uint16_t COLOR_NEEDLE;
extern uint16_t COLOR_LED_OFF;
// Colours for multi-series graphs (knock: 6 cylinders, VANOS: 4 lines), per look.
const uint16_t *knockColors();  // 6
const uint16_t *vanosColors();  // 4

// Built-in font cell is 6x8 px per unit of text size.
constexpr int16_t FONT_W = 6;
constexpr int16_t FONT_H = 8;
int16_t textWidth(const char *text, uint8_t size);

// Scales an RGB565 color's brightness by `factor` (0.0 = black, 1.0 = unchanged).
uint16_t scaleBrightness(uint16_t color565, float factor);

// The logging indicator's breathing brightness at `nowMs`: a smooth sine between
// SD_BREATHE_MIN_BRIGHTNESS and 1 over SD_BREATHE_PERIOD_MS, not a hard blink.
float sdBreatheBrightness(uint32_t nowMs);
// The same breathing as a plain 0..1 wave (0 at the dimmest point).
float sdBreatheWave(uint32_t nowMs);

// The PHOTOS page's logging indicator: the same breathing amber dot as the dashboard's,
// bottom right, on a black patch that ends at the right edge. Drawn only while logging.
constexpr int16_t MEDIA_LOG_DOT_R = 10;  // as SD_INDICATOR_RADIUS (pages.h)
constexpr int16_t MEDIA_LOG_DOT_BOX_W = 36;
constexpr int16_t MEDIA_LOG_DOT_BOX_H = 26;
constexpr int16_t MEDIA_LOG_DOT_BOX_X = 960 - MEDIA_LOG_DOT_BOX_W;
constexpr int16_t MEDIA_LOG_DOT_BOX_Y = 400 - 3 - MEDIA_LOG_DOT_BOX_H;
// boxed = false: no black patch, the dot is drawn straight onto the picture; true: on its
// black patch (the photos page).
void drawMediaLoggingDot(Arduino_GFX *gfx, uint32_t nowMs, bool boxed = true);

// Draws a 1-bit bitmap (same format as Arduino_GFX::drawBitmap) enlarged by an integer
// factor, for the small 16x16 gauge icons.
void drawBitmapScaled(Arduino_GFX *gfx, int16_t x, int16_t y, const uint8_t *bitmap, int16_t w,
                      int16_t h, uint8_t scale, uint16_t color);

// --- Gauge primitives --------------------------------------------------------------

// 270-degree sweep gauge with a needle, value readout and label. redlineValue draws the
// arc beyond that point in red; pass NAN to disable the redline.
void drawArcGauge(Arduino_GFX *gfx, int16_t cx, int16_t cy, int16_t radius, float value,
                  float minVal, float maxVal, float redlineValue, const char *label,
                  const char *unit, uint16_t color);

// E46 M3-style warm-up lights: a ring of segments (radius rInner..rOuter) around an
// drawArcGauge() with the same centre and scale, one per `segment` from `start` to
// maxVal. Segments at or above redFrom are red, those from amberFrom up to redFrom
// amber, the rest dark grey (unlit).
void drawRpmWarningLeds(Arduino_GFX *gfx, int16_t cx, int16_t cy, int16_t rInner,
                        int16_t rOuter, float minVal, float maxVal, float start, float segment,
                        float amberFrom, float redFrom);

// Horizontal bar with a label above it on the left and the value/unit on the right.
// (x, y) is the top-left of the label line; the bar itself is `barH` tall below it.
void drawBarGauge(Arduino_GFX *gfx, int16_t x, int16_t y, int16_t w, int16_t barH, float value,
                  float minVal, float maxVal, const char *label, const char *unit,
                  uint16_t color);

// OEM-style ascending "staircase" bar gauge with min/mid/max scale labels above it and
// a thin white index tick at the exact value.
void drawStaircaseGauge(Arduino_GFX *gfx, int16_t x, int16_t y, int16_t w, int16_t h,
                        float value, float minVal, float maxVal, uint16_t barColor,
                        uint16_t dimColor);

// --- Scrolling line graph -----------------------------------------------------------

constexpr uint8_t GRAPH_MAX_SERIES = 6;
constexpr uint8_t GRAPH_MAX_SAMPLES = 96;

class LineGraph {
 public:
  void begin(uint8_t seriesCount, float minVal, float maxVal);
  void addSample(const float *values);  // one value per series, called once per poll
  // (x, y, w, h) is the plot frame; the title is drawn on the line above it.
  void draw(Arduino_GFX *gfx, int16_t x, int16_t y, int16_t w, int16_t h, const char *title,
            const uint16_t *colors) const;

 private:
  uint8_t _seriesCount = 0;
  float _minVal = 0, _maxVal = 1;
  float _samples[GRAPH_MAX_SERIES][GRAPH_MAX_SAMPLES]{};
  uint8_t _count = 0;  // number of valid samples so far (<= GRAPH_MAX_SAMPLES)
  uint8_t _head = 0;   // index of the oldest sample
};
