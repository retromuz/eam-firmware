// Sample screens for the README (see render.sh): the firmware's real pages.cpp/ui.cpp
// drawing code and the real Arduino_GFX library, drawing into a 960x400 RGB565 buffer
// instead of the panel. One scene per save() call; edit the values below to taste.
#include <Arduino.h>
#include <vector>
#include <string>
#include "pages.h"
#include "board_config.h"
#include "nav_ble.h"
#include "smooth_font.h"
#include "ui.h"

uint32_t g_fakeMillis = 600000;
HardwareSerial Serial;

static std::vector<uint16_t> fb(SCREEN_WIDTH * SCREEN_HEIGHT);

PanelDisplay::PanelDisplay() : Arduino_GFX(SCREEN_WIDTH, SCREEN_HEIGHT) {}
bool PanelDisplay::begin(int32_t) { _back = _ownBack = fb.data(); return true; }
void PanelDisplay::writeRow(int16_t x, int16_t y, const uint16_t *src, int16_t w) {
  for (int16_t i = 0; i < w; i++) fb[y * SCREEN_WIDTH + x + i] = src[i];
}

// Smooth text (the modern look): the same as display_panel.cpp, drawing into fb.
namespace {
const SmoothFont *smoothFontFor(uint8_t size) {
  for (uint8_t i = 0; i < SMOOTH_FONT_COUNT; i++) {
    if (SMOOTH_FONTS[i].size == size) return &SMOOTH_FONTS[i];
  }
  return nullptr;
}
inline uint16_t blend565(uint16_t bg, uint16_t fg, uint32_t a) {
  uint32_t na = 15 - a;
  uint32_t r = (((fg >> 11) & 0x1F) * a + ((bg >> 11) & 0x1F) * na + 7) / 15;
  uint32_t g = (((fg >> 5) & 0x3F) * a + ((bg >> 5) & 0x3F) * na + 7) / 15;
  uint32_t b = ((fg & 0x1F) * a + (bg & 0x1F) * na + 7) / 15;
  return static_cast<uint16_t>((r << 11) | (g << 5) | b);
}
}  // namespace

size_t PanelDisplay::write(uint8_t c) {
  if (_smoothText && gfxFont == nullptr && textsize_x == textsize_y && drawSmoothChar(c)) return 1;
  return Arduino_GFX::write(c);
}

bool PanelDisplay::drawSmoothChar(uint8_t c) {
  const SmoothFont *font = smoothFontFor(textsize_x);
  if (font == nullptr) return false;
  if (c != '\n' && c != '\r' && (c < SMOOTH_FONT_FIRST || c > SMOOTH_FONT_LAST)) return false;
  const int16_t size = textsize_x, cellW = 6 * size, cellH = 8 * size;
  if (c == '\n') { cursor_x = _min_text_x; cursor_y += cellH; return true; }
  if (c == '\r') return true;
  if (wrap && cursor_x + cellW - 1 > _max_text_x) { cursor_x = _min_text_x; cursor_y += cellH; }
  if (textbgcolor != textcolor) fillRect(cursor_x, cursor_y, cellW, cellH, textbgcolor);
  const SmoothGlyph &g = font->glyphs[c - SMOOTH_FONT_FIRST];
  const uint8_t *alpha = font->alpha + g.offset;
  const int16_t bytesPerRow = (g.w + 1) / 2;
  for (int16_t row = 0; row < g.h; row++) {
    int16_t y = cursor_y + g.y + row;
    if (y < 0 || y >= SCREEN_HEIGHT) continue;
    const uint8_t *src = alpha + row * bytesPerRow;
    for (int16_t col = 0; col < g.w; col++) {
      uint32_t a = (col & 1) ? (src[col >> 1] & 0x0F) : (src[col >> 1] >> 4);
      if (a == 0) continue;
      int16_t x = cursor_x + g.x + col;
      if (x < 0 || x >= SCREEN_WIDTH) continue;
      uint16_t &p = fb[y * SCREEN_WIDTH + x];
      p = (a == 15) ? textcolor : blend565(p, textcolor, a);
    }
  }
  cursor_x += cellW;
  return true;
}
void PanelDisplay::writePixelPreclipped(int16_t x, int16_t y, uint16_t c) { fb[y * SCREEN_WIDTH + x] = c; }
void PanelDisplay::writeFillRectPreclipped(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) {
  for (int16_t j = 0; j < h; j++) for (int16_t i = 0; i < w; i++) fb[(y + j) * SCREEN_WIDTH + x + i] = c;
}
void PanelDisplay::writeFastHLine(int16_t x, int16_t y, int16_t w, uint16_t c) { Arduino_GFX::writeFastHLine(x, y, w, c); }
void PanelDisplay::writeFastVLine(int16_t x, int16_t y, int16_t h, uint16_t c) { Arduino_GFX::writeFastVLine(x, y, h, c); }
void PanelDisplay::flush() {}
void PanelDisplay::flushRect(int16_t, int16_t, int16_t, int16_t) {}

const char *pdStateName(PdState s) {
  switch (s) {
    case PdState::Disabled: return "PD hardware not found";
    case PdState::Unattached: return "No device";
    case PdState::PoweringUp: return "Starting";
    case PdState::Negotiating: return "Negotiating";
    case PdState::Transition: return "Changing voltage";
    case PdState::Contract: return "PD contract";
    case PdState::TypeCOnly: return "5V (no PD)";
    case PdState::Recovering: return "Resetting";
    case PdState::Fault: return "FAULT";
  }
  return "?";
}

static void save(const char *name) {
  std::string p = std::string("raw/") + name + ".rgb565";
  FILE *f = fopen(p.c_str(), "wb");
  fwrite(fb.data(), 2, fb.size(), f);
  fclose(f);
}

static float noise(int i, int k) { return sinf(i * 0.37f + k * 1.7f) * 0.5f + sinf(i * 0.11f + k) * 0.5f; }

int main() {
  PanelDisplay disp;
  disp.begin();
  Arduino_GFX *gfx = &disp;

  float sig[SIG_COUNT] = {};
  sig[SIG_ENGINE_SPEED] = 3480;
  sig[SIG_MANIFOLD_ABS_PRESSURE] = 820;
  sig[SIG_ENGINE_TEMP] = 92;
  sig[SIG_OIL_TEMP] = 104;
  sig[SIG_INTAKE_AIR_TEMP] = 31;
  sig[SIG_VEHICLE_SPEED] = 87;
  sig[SIG_THROTTLE_ACTUAL] = 38;
  sig[SIG_THROTTLE_TARGET] = 41;
  sig[SIG_PEDAL_ANGLE_1] = 36;
  sig[SIG_LAMBDA_INTEGRATOR_BANK_1] = 1.02f;
  sig[SIG_LAMBDA_INTEGRATOR_BANK_2] = 0.98f;
  for (int k = 0; k < 6; k++) sig[SIG_KNOCK_ADAPT_1 + k] = -0.25f - 0.05f * k;

  IkeTelemetry ike;
  ike.tempValid = true; ike.ambientTempC = 24; ike.coolantTempC = 90; ike.tempUpdateMs = g_fakeMillis - 500;
  ike.speedRpmValid = true; ike.speedKmh = 86; ike.rpm = 3460; ike.speedRpmUpdateMs = g_fakeMillis - 300;

  LineGraph knock, vanos, tp;
  knock.begin(6, -4.0f, 2.0f);
  vanos.begin(4, -10.0f, 70.0f);
  tp.begin(2, 0.0f, 500.0f);
  for (int i = 0; i < GRAPH_MAX_SAMPLES; i++) {
    float k[6];
    for (int c = 0; c < 6; c++) {
      // A few isolated knock events: retard steps in, then is wound back out.
      static const int at[6] = {-100, 22, -100, 51, 74, -100};
      static const float depth[6] = {0, -1.5f, 0, -0.75f, -2.25f, 0};
      int d = i - at[c];
      k[c] = (d >= 0 && d < 10) ? depth[c] * (1.0f - d / 10.0f) : 0.0f;
    }
    knock.addSample(k);
    float inT = 30 + 25 * sinf(i * 0.08f), exT = 20 + 15 * sinf(i * 0.06f + 1);
    float v4[4] = {inT - 2 + noise(i, 1) * 2, inT, exT - 1.5f + noise(i, 2) * 2, exT};
    vanos.addSample(v4);
    float rpm = 2500 + 1800 * (0.5f + 0.5f * sinf(i * 0.07f));
    float tq = 180 + 110 * (0.5f + 0.5f * sinf(i * 0.07f + 0.6f)) + noise(i, 3) * 8;
    float ps = tq * rpm * (2.0f * 3.14159265f / 60.0f) / 735.49875f;
    float v2[2] = {tq, ps};
    tp.addSample(v2);
  }

  PdStatus pd;
  // A laptop charging at 20 V within the 40 W cap (2 A at 20 V), as measured in the car.
  pd.state = PdState::Contract; pd.outputOn = true; pd.voltageMv = 20000; pd.contractMa = 2000;
  pd.currentValid = true; pd.currentMa = 1830; pd.powerMw = 20000ul * 1830 / 1000;
  pd.ccPin = 1; pd.requestSeen = pd.requestAccepted = true; pd.requestedProfile = 5;
  pd.requestedMv = 20000; pd.requestedMa = pd.requestedMaxMa = 2000;
  pd.tempSensor = pd.tempValid = true; pd.tempC = 47; pd.currentLimitMa = pdCurrentLimitMa(20000);

  BusStatus bus;
  bus.dme = bus.canBus = bus.ibus = bus.wideband = true;
  bus.sdCardPresent = true;
  bus.wifiSsid = WIFI_AP_SSID;
  bus.wifiPassword = "3F9A07C2";
  bus.wifiAddress = "192.168.4.1";
  bus.clockText = "17:49";  // car clock read over the I-Bus (car_clock.h)
  bus.dateText = "27.12.2026";
  bus.batteryText = "13.9V";  // light module over the I-Bus

  CanTorque torque; torque.valid = true; torque.torqueNm = 286; torque.updateMs = g_fakeMillis - 50;
  float rpm = 3480;
  float powerPs = torque.torqueNm * rpm * (2.0f * 3.14159265f / 60.0f) / 735.49875f;

  // 1. ENGINE, logging, Wi-Fi off.
  bus.sdLogging = true; bus.wifiOn = false;
  renderPage0(gfx, sig, bus, ike, rpm, false, knock, -0.31f, pd); save("01-engine");

  // 2. DRIVELINE, Wi-Fi just turned on, nobody joined yet: name + password.
  bus.sdLogging = false; bus.wifiOn = true; bus.wifiClient = false;
  renderPage1(gfx, sig, bus, ike, vanos, pd); save("02-driveline-wifi-waiting");

  // 3. TORQUE, a phone has joined: name + web address in green.
  bus.wifiClient = true;
  renderPage2(gfx, bus, torque, powerPs, tp, pd); save("03-torque-wifi-joined");

  // 4. USB-C POWER, 20 V contract, card shared over USB.
  bus.wifiOn = false; bus.wifiClient = false; bus.usbDrive = true;
  renderPage3(gfx, bus, pd); save("04-usbc-power-usb-drive");

  // 5. TORQUE with PT-CAN not connected: CAN red, NO SIGNAL, card present but idle.
  bus.usbDrive = false; bus.canBus = false;
  renderPage2(gfx, bus, torque, powerPs, tp, pd); save("05-torque-no-signal");

  // The same pages in both looks, for the website: retro (pixel font, BMW amber, backlight
  // bleed) and modern (smooth text, white/blue/green). Saved as retro-<page> / modern-<page>.
  NavState nav;
  nav.started = nav.connected = nav.authenticated = nav.active = nav.hasIcon = true;
  nav.pairedPhones = 1;
  nav.updatedMs = g_fakeMillis - 400;
  snprintf(nav.distance, sizeof nav.distance, "180 m");
  snprintf(nav.instruction, sizeof nav.instruction, "Turn right onto Parkland Dr");
  snprintf(nav.trip, sizeof nav.trip, "Arrive 17:58 - 2 hr 4 min - 154 km");  // as Google Maps writes it
  nav.hasRoute = true; nav.routeProgress = 40;
  const uint16_t blue = RGB565(40, 110, 230), orange = RGB565(250, 160, 20), red = RGB565(220, 40, 40);
  const NavRouteMark segs[] = {{560, blue}, {600, orange}, {640, red}, {700, orange}, {NAV_ROUTE_SCALE, blue}};
  nav.routeSegments = sizeof segs / sizeof segs[0];
  for (uint8_t i = 0; i < nav.routeSegments; i++) nav.segment[i] = segs[i];
  // A "turn right" arrow drawn like the icon Google Maps sends (the real one comes from the
  // phone): a stem with a flat end, a rounded elbow, the shaft and an open chevron with
  // round ends. 4-bit alpha, 4x4 supersampled.
  static uint8_t icon[NAV_ICON_BYTES];
  auto inside = [](float x, float y) {
    const float h = 10.5f / 2;  // half the stroke width
    auto seg = [](float px, float py, float ax, float ay, float bx, float by) {
      float vx = bx - ax, vy = by - ay;
      float t = ((px - ax) * vx + (py - ay) * vy) / (vx * vx + vy * vy);
      t = t < 0 ? 0 : t > 1 ? 1 : t;
      return hypotf(px - (ax + t * vx), py - (ay + t * vy));
    };
    if (fabsf(x - 18) <= h && y >= 52 && y <= 88) return true;                   // stem
    if (x <= 32 && y <= 52 && fabsf(hypotf(x - 32, y - 52) - 14) <= h) return true;  // elbow
    if (fabsf(y - 38) <= h && x >= 32 && x <= 84) return true;                   // shaft
    return seg(x, y, 84, 38, 65, 19) <= h || seg(x, y, 84, 38, 65, 57) <= h;     // chevron
  };
  for (int y = 0; y < NAV_ICON_H; y++)
    for (int x = 0; x < NAV_ICON_W; x++) {
      int n = 0;
      for (int sy = 0; sy < 4; sy++)
        for (int sx = 0; sx < 4; sx++) n += inside(x + (sx + 0.5f) / 4, y + (sy + 0.5f) / 4);
      uint8_t a = static_cast<uint8_t>(n * 15 / 16);
      uint8_t &b = icon[(y * NAV_ICON_W + x) / 2];
      b = (x & 1) ? ((b & 0xF0) | a) : ((b & 0x0F) | (a << 4));
    }

  bus.canBus = true; bus.sdLogging = true; bus.wifiOn = false; bus.wifiClient = false;
  bus.phone = BusStatus::PhoneLink::Connected;
  bus.usbDrive = false;
  for (int retro = 1; retro >= 0; retro--) {
    disp.setSmoothText(!retro);
    setClassicLook(retro);
    std::string pre = retro ? "retro-" : "modern-";
    renderPage0(gfx, sig, bus, ike, rpm, false, knock, -0.31f, pd); save((pre + "engine").c_str());
    renderPage1(gfx, sig, bus, ike, vanos, pd); save((pre + "driveline").c_str());
    renderPage2(gfx, bus, torque, powerPs, tp, pd); save((pre + "torque").c_str());
    renderNavPage(gfx, bus, nav, icon, g_fakeMillis, pd); save((pre + "nav").c_str());
    renderPage3(gfx, bus, pd); save((pre + "usbc").c_str());

    // Firmware update from the SD card (firmware_update.h): the prompt, the About panel
    // and the progress screen (as drawUpdateProgress() in main.cpp draws it).
    renderPage0(gfx, sig, bus, ike, rpm, false, knock, -0.31f, pd);
    const SettingsRow prompt[] = {{"Install 2.0.6", ""}, {"Not now", ""}};
    drawSettingsOverlay(gfx, "FIRMWARE UPDATE", prompt, 2, 0, 0.45f,
                        "Keep the ignition on while it installs (about 30 s)", 1.0f);
    save((pre + "fw-prompt").c_str());
    renderPage0(gfx, sig, bus, ike, rpm, false, knock, -0.31f, pd);
    const SettingsRow about[] = {{"Product", "E46 Ashtray Monitor"}, {"Firmware", "2.0.5 (ce4072c)"},
                                 {"Display", "3.4\" 412x960"}, {"Website", "cnest.io"},
                                 {"Check SD card for update", ""}, {"< Back", ""}};
    drawSettingsOverlay(gfx, "SETTINGS > ABOUT", about, 6, 4, 0.0f, nullptr, 0.7f);
    save((pre + "fw-about").c_str());
    {
      const uint16_t fg = retro ? COLOR_CLASSIC_MAIN : COLOR_MODERN_MAIN;
      const uint16_t dim = retro ? COLOR_CLASSIC_DIM : COLOR_MODERN_DIM;
      const uint8_t percent = 62;
      gfx->fillScreen(RGB565_BLACK);
      gfx->setTextColor(fg);
      gfx->setTextSize(3);
      gfx->setCursor(40, 90);
      gfx->print("Installing firmware 2.0.6");
      gfx->setTextSize(2);
      gfx->setCursor(40, 140);
      gfx->print("Keep the ignition on. The unit restarts when it's done.");
      const int16_t x = 40, y = 210, w = SCREEN_WIDTH - 80, h = 36;
      gfx->drawRect(x, y, w, h, fg);
      gfx->fillRect(x + 3, y + 3, w - 6, h - 6, dim);
      gfx->fillRect(x + 3, y + 3, static_cast<int16_t>((w - 6) * percent / 100), h - 6, fg);
      gfx->setTextSize(3);
      gfx->setCursor(40, 270);
      gfx->print("62 %");
      save((pre + "fw-progress").c_str());
    }
    // Firmware arriving from the phone (E46 Nav): the ring in the status row.
    bus.fwUpdatePercent = 56;
    renderPage0(gfx, sig, bus, ike, rpm, false, knock, -0.31f, pd);
    save((pre + "fw-phone").c_str());
    bus.fwUpdatePercent = -1;
  }
  return 0;
}
