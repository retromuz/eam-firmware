#include "display_panel.h"

#include <string.h>

#include "board_config.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "driver/gpio.h"
#include "driver/ppa.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "smooth_font.h"
#include "st7701_init.h"

namespace {
// Called from the RGB driver's interrupt at every vertical sync; flush() waits on it so it
// never writes into a frame buffer that is still on screen.
// Vertical syncs so far, and when the last one came (see waitForSwap()).
volatile uint32_t vsyncCount = 0;
volatile int64_t vsyncUs = 0;

// A buffer switch asked for this close before a vertical sync may only happen at the sync
// after it (see waitForSwap()).
constexpr int64_t SWAP_LATE_MARGIN_US = 4000;

IRAM_ATTR bool onVsync(esp_lcd_panel_handle_t, const esp_lcd_rgb_panel_event_data_t *,
                       void *userCtx) {
  vsyncUs = esp_timer_get_time();
  vsyncCount = vsyncCount + 1;
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(static_cast<SemaphoreHandle_t>(userCtx), &woken);
  return woken == pdTRUE;
}

// PSRAM buffers handed to the PPA must be aligned to the cache line.
constexpr size_t PSRAM_DMA_ALIGN = 128;

const SmoothFont *smoothFontFor(uint8_t size) {
  for (uint8_t i = 0; i < SMOOTH_FONT_COUNT; i++) {
    if (SMOOTH_FONTS[i].size == size) return &SMOOTH_FONTS[i];
  }
  return nullptr;
}

// fg over bg at alpha a/15, per RGB565 channel.
inline uint16_t blend565(uint16_t bg, uint16_t fg, uint32_t a) {
  uint32_t na = 15 - a;
  uint32_t r = (((fg >> 11) & 0x1F) * a + ((bg >> 11) & 0x1F) * na + 7) / 15;
  uint32_t g = (((fg >> 5) & 0x3F) * a + ((bg >> 5) & 0x3F) * na + 7) / 15;
  uint32_t b = ((fg & 0x1F) * a + (bg & 0x1F) * na + 7) / 15;
  return static_cast<uint16_t>((r << 11) | (g << 5) | b);
}
}  // namespace

PanelDisplay::PanelDisplay() : Arduino_GFX(SCREEN_WIDTH, SCREEN_HEIGHT) {}

// One 9-bit word on the ST7701S's 3-wire SPI: a data/command bit, then 8 bits MSB
// first, sampled by the panel on the rising clock edge.
void PanelDisplay::spiWrite9(bool isData, uint8_t value) {
  digitalWrite(LCD_SPI_CS_PIN, LOW);
  digitalWrite(LCD_SPI_SCK_PIN, LOW);
  digitalWrite(LCD_SPI_SDA_PIN, isData ? HIGH : LOW);
  delayMicroseconds(1);
  digitalWrite(LCD_SPI_SCK_PIN, HIGH);
  delayMicroseconds(1);
  for (int8_t bit = 7; bit >= 0; bit--) {
    digitalWrite(LCD_SPI_SCK_PIN, LOW);
    digitalWrite(LCD_SPI_SDA_PIN, (value >> bit) & 1 ? HIGH : LOW);
    delayMicroseconds(1);
    digitalWrite(LCD_SPI_SCK_PIN, HIGH);
    delayMicroseconds(1);
  }
  digitalWrite(LCD_SPI_SCK_PIN, LOW);
  digitalWrite(LCD_SPI_CS_PIN, HIGH);
}

void PanelDisplay::sendInitSequence() {
  const uint8_t *p = DISPLAY_INIT_VARIANT == 3   ? ST7701_INIT_GL34004C40
                     : DISPLAY_INIT_VARIANT == 2 ? ST7701_INIT_ER_TFT399
                     : DISPLAY_INIT_VARIANT == 1 ? ST7701_INIT_BAR400X960
                                                 : ST7701_INIT_PLACEHOLDER;
  for (;;) {
    uint8_t cmd = pgm_read_byte(p++);
    if (cmd == ST7701_END) return;
    uint8_t count = pgm_read_byte(p++);
    if (cmd == ST7701_DELAY) {
      delay(pgm_read_byte(p++));
      continue;
    }
    if (cmd == 0xC3 && LCD_HV_MODE) {
      // RGBCTRL: bit 7 = HV mode (syncs active low, latch on rising PCLK), then the
      // horizontal and vertical back porch as the panel should count them.
      p += count;
      spiWrite9(false, cmd);
      spiWrite9(true, 0x80);
      spiWrite9(true, static_cast<uint8_t>(LCD_HSYNC_PULSE + LCD_HSYNC_BACK_PORCH));
      spiWrite9(true, static_cast<uint8_t>(LCD_VSYNC_PULSE + LCD_VSYNC_BACK_PORCH));
      continue;
    }
    spiWrite9(false, cmd);
    for (uint8_t i = 0; i < count; i++) spiWrite9(true, pgm_read_byte(p++));
  }
}

bool PanelDisplay::begin(int32_t) {
  Serial.printf("Display: panel %s, %dx%d native, init table %u, PCLK %lu Hz\n",
                EAM_PANEL == 340 ? "3.4\" GL34004C40" : "3.99\" ER-TFT3.99-1", LCD_PANEL_WIDTH,
                LCD_PANEL_HEIGHT, DISPLAY_INIT_VARIANT, static_cast<unsigned long>(LCD_PCLK_HZ));
  // Hardware reset, then the register init over 3-wire SPI.
  pinMode(LCD_SPI_CS_PIN, OUTPUT);
  pinMode(LCD_SPI_SCK_PIN, OUTPUT);
  pinMode(LCD_SPI_SDA_PIN, OUTPUT);
  pinMode(LCD_RST_PIN, OUTPUT);
  digitalWrite(LCD_SPI_CS_PIN, HIGH);
  digitalWrite(LCD_SPI_SCK_PIN, LOW);
  digitalWrite(LCD_RST_PIN, HIGH);
  delay(10);
  digitalWrite(LCD_RST_PIN, LOW);
  delay(100);  // BuyDisplay's example: low 100 ms, then 200 ms before the first command
  digitalWrite(LCD_RST_PIN, HIGH);
  delay(200);
  sendInitSequence();

  esp_lcd_rgb_panel_config_t config = {};
  config.clk_src = LCD_CLK_SRC_DEFAULT;
  config.timings.pclk_hz = LCD_PCLK_HZ;
  config.timings.h_res = LCD_PANEL_WIDTH;
  config.timings.v_res = LCD_PANEL_HEIGHT;
  config.timings.hsync_pulse_width = LCD_HSYNC_PULSE;
  config.timings.hsync_back_porch = LCD_HSYNC_BACK_PORCH;
  config.timings.hsync_front_porch = LCD_HSYNC_FRONT_PORCH;
  config.timings.vsync_pulse_width = LCD_VSYNC_PULSE;
  config.timings.vsync_back_porch = LCD_VSYNC_BACK_PORCH;
  config.timings.vsync_front_porch = LCD_VSYNC_FRONT_PORCH;
  config.timings.flags.pclk_active_neg = LCD_PCLK_ACTIVE_NEG;
  config.data_width = 16;
  config.bits_per_pixel = 16;
  config.num_fbs = LCD_DOUBLE_BUFFER ? 2 : 1;
  // 64-byte DMA bursts from PSRAM. LCD_BOUNCE_LINES (board_config.h) is 0, so the DMA
  // reads the frame buffer directly - no CPU refill interrupt that could fall behind.
  config.dma_burst_size = 64;
  config.bounce_buffer_size_px = static_cast<size_t>(LCD_BOUNCE_LINES) * LCD_PANEL_WIDTH;
  config.hsync_gpio_num = LCD_HSYNC_PIN;
  config.vsync_gpio_num = LCD_VSYNC_PIN;
  config.de_gpio_num = LCD_DE_PIN;
  config.pclk_gpio_num = LCD_PCLK_PIN;
  config.disp_gpio_num = -1;
  for (uint8_t i = 0; i < 16; i++) config.data_gpio_nums[i] = LCD_DATA_PINS[i];
  // GPIO24/25 (G4/G5 on board V2.5) are the USB-Serial-JTAG pads. gpio_config() (via
  // gpio_reset_pin()) hands a pad over from the USB PHY to the GPIO matrix, so do that
  // before the RGB driver routes its data signals there.
  for (uint8_t i = 0; i < 16; i++) {
    if (LCD_DATA_PINS[i] == 24 || LCD_DATA_PINS[i] == 25) {
      gpio_reset_pin(static_cast<gpio_num_t>(LCD_DATA_PINS[i]));
    }
  }
  config.flags.fb_in_psram = 1;

  esp_lcd_panel_handle_t panel = nullptr;
  if (esp_lcd_new_rgb_panel(&config, &panel) != ESP_OK) {
    Serial.println("Display: esp_lcd_new_rgb_panel failed");
    return false;
  }
  if (LCD_DATA_DRIVE >= 0) {
    const gpio_drive_cap_t cap = static_cast<gpio_drive_cap_t>(LCD_DATA_DRIVE);
    for (uint8_t i = 0; i < 16; i++) gpio_set_drive_capability(static_cast<gpio_num_t>(LCD_DATA_PINS[i]), cap);
    gpio_set_drive_capability(static_cast<gpio_num_t>(LCD_PCLK_PIN), cap);
    Serial.printf("Display: data/PCLK drive strength %d\n", LCD_DATA_DRIVE);
  }
  if (esp_lcd_panel_reset(panel) != ESP_OK || esp_lcd_panel_init(panel) != ESP_OK) {
    Serial.println("Display: RGB panel init failed");
    return false;
  }
  void *fb0 = nullptr, *fb1 = nullptr;
  esp_err_t fbErr = LCD_DOUBLE_BUFFER ? esp_lcd_rgb_panel_get_frame_buffer(panel, 2, &fb0, &fb1)
                                      : esp_lcd_rgb_panel_get_frame_buffer(panel, 1, &fb0);
  if (fbErr != ESP_OK || fb0 == nullptr || (LCD_DOUBLE_BUFFER && fb1 == nullptr)) {
    Serial.println("Display: could not get the panel frame buffer(s)");
    return false;
  }
  _fb[0] = static_cast<uint16_t *>(fb0);
  _fb[1] = static_cast<uint16_t *>(fb1);
  _front = 0;
  _panel = panel;

  if (LCD_DOUBLE_BUFFER) {
    SemaphoreHandle_t sem = xSemaphoreCreateBinary();
    esp_lcd_rgb_panel_event_callbacks_t cbs = {};
    cbs.on_vsync = onVsync;
    if (sem == nullptr || esp_lcd_rgb_panel_register_event_callbacks(panel, &cbs, sem) != ESP_OK) {
      Serial.println("Display: could not register the VSYNC callback");
      return false;
    }
    _vsync = sem;
  }

  if (LCD_USE_PPA) {
    ppa_client_config_t ppaConfig = {};
    ppaConfig.oper_type = PPA_OPERATION_SRM;
    ppaConfig.max_pending_trans_num = 1;
    ppa_client_handle_t client = nullptr;
    if (ppa_register_client(&ppaConfig, &client) == ESP_OK) {
      _ppa = client;
    } else {
      Serial.println("Display: PPA not available - rotating with the CPU instead");
    }
  }

  size_t bytes = static_cast<size_t>(SCREEN_WIDTH) * SCREEN_HEIGHT * sizeof(uint16_t);
  _back = static_cast<uint16_t *>(
      heap_caps_aligned_alloc(PSRAM_DMA_ALIGN, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (_back == nullptr) {
    Serial.println("Display: could not allocate the back buffer in PSRAM");
    return false;
  }
  memset(_back, 0, bytes);
  _ownBack = _back;
  flush();
  return true;
}

size_t PanelDisplay::write(uint8_t c) {
  // Only for the built-in font (the firmware never sets a GFX or u8g2 font).
  if (_smoothText && gfxFont == nullptr && _back != nullptr && textsize_x == textsize_y &&
      drawSmoothChar(c)) {
    return 1;
  }
  return Arduino_GFX::write(c);
}

// One character of smooth text at the cursor, laid out like the built-in font: newline,
// wrapping at the right edge and a 6 x size advance. Returns false (the caller then
// draws the retro character) when there is no smooth font for this size.
bool PanelDisplay::drawSmoothChar(uint8_t c) {
  const SmoothFont *font = smoothFontFor(textsize_x);
  if (font == nullptr) return false;
  // Characters outside printable ASCII (e.g. the built-in font's degree sign) stay retro.
  if (c != '\n' && c != '\r' && (c < SMOOTH_FONT_FIRST || c > SMOOTH_FONT_LAST)) return false;
  const int16_t size = textsize_x;
  const int16_t cellW = 6 * size;
  const int16_t cellH = 8 * size;
  if (c == '\n') {
    cursor_x = _min_text_x;
    cursor_y += cellH;
    return true;
  }
  if (c == '\r') return true;
  if (wrap && cursor_x + cellW - 1 > _max_text_x) {
    cursor_x = _min_text_x;
    cursor_y += cellH;
  }
  if (textbgcolor != textcolor) fillRect(cursor_x, cursor_y, cellW, cellH, textbgcolor);
  {
    const SmoothGlyph &g = font->glyphs[c - SMOOTH_FONT_FIRST];
    const uint8_t *alpha = font->alpha + g.offset;
    const int16_t bytesPerRow = (g.w + 1) / 2;
    // Reading the pixels underneath to blend is safe in our own back buffer. A buffer
    // swapped in by setBackBuffer() (a video frame, written by DMA) may not be in the
    // CPU's cache, so there the edge pixels are just on or off instead.
    // A frame converted by the PPA straight into the panel buffer (beginYuvFrame()) is
    // fine too: the PPA driver drops the CPU's stale copy of it.
    const bool blend = (_back == _ownBack) || _blendAnywhere || _direct != nullptr;
    const uint16_t color = textcolor;
    for (int16_t row = 0; row < g.h; row++) {
      int16_t y = cursor_y + g.y + row;
      if (y < 0 || y >= SCREEN_HEIGHT) continue;
      const uint8_t *src = alpha + row * bytesPerRow;
      for (int16_t col = 0; col < g.w; col++) {
        uint32_t a = (col & 1) ? (src[col >> 1] & 0x0F) : (src[col >> 1] >> 4);
        if (a == 0) continue;
        int16_t x = cursor_x + g.x + col;
        if (x < 0 || x >= SCREEN_WIDTH) continue;
        uint16_t *p = pixel(x, y);
        if (a == 15) {
          *p = color;
        } else if (blend) {
          *p = blend565(*p, color, a);
        } else if (a >= 8) {
          *p = color;
        }
      }
    }
  }
  cursor_x += cellW;
  return true;
}

void PanelDisplay::writePixelPreclipped(int16_t x, int16_t y, uint16_t color) {
  if (_back != nullptr) *pixel(x, y) = color;
}

void PanelDisplay::writeFillRectPreclipped(int16_t x, int16_t y, int16_t w, int16_t h,
                                            uint16_t color) {
  if (_back == nullptr) return;
  if (_direct != nullptr) {
    // Turned by 90 degrees: a landscape column is a run along one panel row.
    for (int16_t col = x; col < x + w; col++) {
      for (int16_t row = y; row < y + h; row++) *pixel(col, row) = color;
    }
    return;
  }
  for (int16_t row = y; row < y + h; row++) {
    uint16_t *p = _back + static_cast<int32_t>(row) * SCREEN_WIDTH + x;
    for (int16_t i = 0; i < w; i++) p[i] = color;
  }
}

void PanelDisplay::writeRow(int16_t x, int16_t y, const uint16_t *src, int16_t w) {
  if (_back == nullptr || w <= 0) return;
  if (_direct == nullptr) {
    memcpy(_back + static_cast<int32_t>(y) * SCREEN_WIDTH + x, src, static_cast<size_t>(w) * sizeof(uint16_t));
    return;
  }
  for (int16_t i = 0; i < w; i++) *pixel(x + i, y) = src[i];  // through the 90-degree turn
}

void PanelDisplay::writeFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color) {
  if (y < 0 || y >= SCREEN_HEIGHT) return;
  if (x < 0) { w += x; x = 0; }
  if (x + w > SCREEN_WIDTH) w = SCREEN_WIDTH - x;
  if (w > 0) writeFillRectPreclipped(x, y, w, 1, color);
}

void PanelDisplay::writeFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) {
  if (x < 0 || x >= SCREEN_WIDTH) return;
  if (y < 0) { h += y; y = 0; }
  if (y + h > SCREEN_HEIGHT) h = SCREEN_HEIGHT - y;
  if (h > 0) writeFillRectPreclipped(x, y, 1, h, color);
}

void PanelDisplay::showNativeBands(bool acrossLines, const uint16_t *colors, uint8_t count) {
  if (!ok() || count == 0) return;
  uint16_t *fb = _fb[_front];
  for (int32_t row = 0; row < LCD_PANEL_HEIGHT; row++) {
    uint16_t *dst = fb + row * LCD_PANEL_WIDTH;
    for (int32_t col = 0; col < LCD_PANEL_WIDTH; col++) {
      uint8_t band = acrossLines ? static_cast<uint8_t>(row * count / LCD_PANEL_HEIGHT)
                                 : static_cast<uint8_t>(col * count / LCD_PANEL_WIDTH);
      dst[col] = colors[band];
    }
  }
  _padsBlack[_front] = false;  // the bands may have run across the pad columns
  esp_lcd_panel_draw_bitmap(static_cast<esp_lcd_panel_handle_t>(_panel), 0, 0, LCD_PANEL_WIDTH,
                            LCD_PANEL_HEIGHT, fb);
}

// Landscape (x, y) lands on the portrait panel at column (LCD_PANEL_WIDTH - 1 - PAD - y),
// row x - a 90-degree clockwise turn - or at column (PAD + y), row (959 - x) when
// LCD_FLIP_180 is set (90 degrees counter-clockwise). PAD = LCD_PANEL_PAD: 0 on the 3.99",
// 6 on the 3.4" (412 columns): fillPads() fills those outer columns.
void PanelDisplay::rotateInto(uint16_t *dst) {
  rotatePicture(dst);
  // A video frame swapped in as the back buffer (setBackBuffer()) gets black bands, like
  // the PPA-decoded ones; a drawn page gets its edge colours.
  fillPads(dst, _back != _ownBack);
}

// The 3.4" panel's 6 spare lines above and below the 960x400 picture (LCD_PANEL_PAD columns
// at each side of the portrait frame buffer). For a drawn page (black = false) each takes
// the colour of the picture's nearest line - the top line's colour above it, the bottom
// line's below - so the page's background, header and status bar run to the panel's edge
// in either look instead of leaving thin black bands. For video (black = true) they're
// black, like the bars round the picture. A buffer already black is left alone. Written by
// the CPU: esp_lcd_panel_draw_bitmap() writes the cache back before the panel shows it, as
// for the overlays drawn into a PPA frame (pixel()).
void PanelDisplay::fillPads(uint16_t *dst, bool black) {
  if (LCD_PANEL_PAD <= 0 || dst == nullptr) return;
  int idx = dst == _fb[1] ? 1 : 0;
  if (black && _padsBlack[idx]) return;
  _padsBlack[idx] = black;
  // Panel columns of the band above the picture (landscape y < 0) and below it (y >= 400).
  const int32_t aboveCol = LCD_FLIP_180 ? 0 : LCD_PANEL_WIDTH - LCD_PANEL_PAD;
  const int32_t belowCol = LCD_FLIP_180 ? LCD_PANEL_WIDTH - LCD_PANEL_PAD : 0;
  for (int16_t sx = 0; sx < SCREEN_WIDTH; sx++) {
    int32_t panelRow = LCD_FLIP_180 ? (LCD_PANEL_HEIGHT - 1 - sx) : sx;
    uint16_t *row = dst + panelRow * LCD_PANEL_WIDTH;
    uint16_t above = black ? 0 : _back[sx];
    uint16_t below = black ? 0 : _back[static_cast<int32_t>(SCREEN_HEIGHT - 1) * SCREEN_WIDTH + sx];
    for (int32_t i = 0; i < LCD_PANEL_PAD; i++) {
      row[aboveCol + i] = above;
      row[belowCol + i] = below;
    }
  }
}

void PanelDisplay::rotatePicture(uint16_t *dst) {
  if (_ppa != nullptr) {
    ppa_srm_oper_config_t op = {};
    op.in.buffer = _back;
    op.in.pic_w = SCREEN_WIDTH;
    op.in.pic_h = SCREEN_HEIGHT;
    op.in.block_w = SCREEN_WIDTH;
    op.in.block_h = SCREEN_HEIGHT;
    op.in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    op.out.buffer = dst;
    op.out.buffer_size = static_cast<uint32_t>(LCD_PANEL_WIDTH) * LCD_PANEL_HEIGHT * sizeof(uint16_t);
    op.out.pic_w = LCD_PANEL_WIDTH;
    op.out.pic_h = LCD_PANEL_HEIGHT;
    op.out.block_offset_x = LCD_PANEL_PAD;
    op.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    // The PPA turns counter-clockwise.
    op.rotation_angle = LCD_FLIP_180 ? PPA_SRM_ROTATION_ANGLE_90 : PPA_SRM_ROTATION_ANGLE_270;
    op.scale_x = 1.0f;
    op.scale_y = 1.0f;
    op.mode = PPA_TRANS_MODE_BLOCKING;
    if (ppa_do_scale_rotate_mirror(static_cast<ppa_client_handle_t>(_ppa), &op) == ESP_OK) return;
    Serial.println("Display: PPA rotation failed - using the CPU from now on");
    _ppa = nullptr;
  }
  for (int16_t sx = 0; sx < SCREEN_WIDTH; sx++) {
    int32_t panelRow = LCD_FLIP_180 ? (LCD_PANEL_HEIGHT - 1 - sx) : sx;
    uint16_t *dstRow = dst + panelRow * LCD_PANEL_WIDTH;
    for (int16_t sy = 0; sy < SCREEN_HEIGHT; sy++) {
      int32_t panelCol = LCD_FLIP_180 ? LCD_PANEL_PAD + sy : (LCD_PANEL_WIDTH - 1 - LCD_PANEL_PAD - sy);
      dstRow[panelCol] = _back[static_cast<int32_t>(sy) * SCREEN_WIDTH + sx];
    }
  }
}

// If PSRAM is ever too busy for the display DMA to keep up (video: JPEG decoding, PPA
// rotation and SD reads all use it), the panel's scan and the DMA fall out of step and the
// whole picture stays shifted and wrapped until the DMA is restarted. ESP-IDF's
// esp_lcd_rgb_panel_restart() only sets a flag that the S3's VSYNC handler acts on - its
// restart code is compiled out on the P4. Resetting and re-initialising the RGB panel
// object stops the controller, empties its FIFO and starts the DMA again from the top of
// the frame buffer, with a fresh VSYNC for the panel. Only the ESP32-P4's LCD controller is
// reset; the ST7701S's register set-up (sendInitSequence()) stays as it is. Called from
// flush() just after a vertical sync, so at most one frame is torn.
void PanelDisplay::resyncIfDue() {
  uint32_t now = millis();
  bool due = _resyncRequested ||
             (LCD_RESYNC_INTERVAL_MS > 0 && now - _lastResyncMs >= LCD_RESYNC_INTERVAL_MS);
  if (!due) return;
  _resyncRequested = false;
  _lastResyncMs = now;
  esp_lcd_panel_handle_t panel = static_cast<esp_lcd_panel_handle_t>(_panel);
  static bool reported = false;
  esp_err_t err = esp_lcd_panel_reset(panel);
  if (err == ESP_OK) err = esp_lcd_panel_init(panel);
  if (err != ESP_OK && !reported) {
    reported = true;
    Serial.printf("Display: restarting the RGB scan failed (%s).\n", esp_err_to_name(err));
  }
}

void PanelDisplay::flush() {
  if (!ok()) return;
  esp_lcd_panel_handle_t panel = static_cast<esp_lcd_panel_handle_t>(_panel);

  if (!LCD_DOUBLE_BUFFER) {
    rotateInto(_fb[0]);
    // Handing the driver its own frame buffer makes it copy nothing and just write the
    // CPU cache back to PSRAM, where the RGB DMA reads it.
    esp_lcd_panel_draw_bitmap(panel, 0, 0, LCD_PANEL_WIDTH, LCD_PANEL_HEIGHT, _fb[0]);
    resyncIfDue();
    return;
  }

  // The buffer about to be filled was on screen until the last requested switch, which
  // happens at the next vertical sync - wait for it (at most one refresh, ~30 ms).
  waitForSwap();
  // Just after a vertical sync, with the front buffer the one the DMA is showing.
  resyncIfDue();
  uint8_t back = _front ^ 1;
  rotateInto(_fb[back]);
  // Passing one of the driver's own frame buffers switches the panel to it at the next
  // vertical sync instead of copying.
  esp_lcd_panel_draw_bitmap(panel, 0, 0, LCD_PANEL_WIDTH, LCD_PANEL_HEIGHT, _fb[back]);
  _front = back;
  _swapPending = true;
  _swapAtVsync = vsyncCount;
  _swapRequestUs = esp_timer_get_time();
}

// Waits until the buffer switch asked for at the last flush() / endDirectFrame() has
// happened, so the buffer that was on screen is no longer being shown and can be drawn
// into. ESP-IDF switches by re-linking the RGB DMA so the new buffer follows the frame being
// sent; with the DMA reading ahead, a request made just before a vertical sync can miss it
// and take effect at the sync after ("the old frame buffer might be sent out again"). So:
// wait for the first sync after the request, and for one more if that first one came
// within SWAP_LATE_MARGIN_US of the request. Otherwise the next frame could be drawn into
// the buffer still on screen - with H.264 the bare video showed for a moment before the
// settings overlay was drawn on it. Syncs are counted, not taken from the semaphore, so
// a sync from before the request can't count. At most ~100 ms, in case syncs stop.
void PanelDisplay::waitForSwap() {
  if (!_swapPending) return;
  SemaphoreHandle_t vsync = static_cast<SemaphoreHandle_t>(_vsync);
  uint32_t start = millis();
  uint32_t needed = 1;
  for (;;) {
    uint32_t passed = vsyncCount - _swapAtVsync;
    if (passed == 1 && needed == 1 && vsyncUs - _swapRequestUs < SWAP_LATE_MARGIN_US) needed = 2;
    if (passed >= needed || millis() - start >= 100) break;
    xSemaphoreTake(vsync, pdMS_TO_TICKS(40));
  }
  _swapPending = false;
}

void PanelDisplay::flushRect(int16_t, int16_t, int16_t, int16_t) { flush(); }

bool PanelDisplay::beginYuvFrame(const YuvFrame &frame) {
  if (!ok() || _ppa == nullptr || _direct != nullptr) return false;
  uint16_t *dst = _fb[0];
  if (LCD_DOUBLE_BUFFER) {
    // As flush(): the buffer to fill was on screen until the switch at the next sync.
    waitForSwap();
    resyncIfDue();
    dst = _fb[_front ^ 1];
  }
  ppa_srm_oper_config_t op = {};
  op.in.buffer = frame.data;
  op.in.pic_w = frame.picW;
  op.in.pic_h = frame.picH;
  op.in.block_w = frame.blockW;
  op.in.block_h = frame.blockH;
  op.in.block_offset_x = frame.blockX;
  op.in.block_offset_y = frame.blockY;
  op.in.srm_cm = PPA_SRM_COLOR_MODE_YUV420;
  op.in.yuv_range = frame.fullRange ? PPA_COLOR_RANGE_FULL : PPA_COLOR_RANGE_LIMIT;
  op.in.yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT601;
  op.out.buffer = dst;
  op.out.buffer_size = static_cast<uint32_t>(LCD_PANEL_WIDTH) * LCD_PANEL_HEIGHT * sizeof(uint16_t);
  op.out.pic_w = LCD_PANEL_WIDTH;
  op.out.pic_h = LCD_PANEL_HEIGHT;
  op.out.block_offset_x = LCD_PANEL_PAD;  // the 960x400 picture centred on a wider panel
  op.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
  op.rotation_angle = LCD_FLIP_180 ? PPA_SRM_ROTATION_ANGLE_90 : PPA_SRM_ROTATION_ANGLE_270;
  op.scale_x = frame.scale;
  op.scale_y = frame.scale;
  op.rgb_swap = frame.rgbSwap;
  op.mode = PPA_TRANS_MODE_BLOCKING;
  esp_err_t err = ppa_do_scale_rotate_mirror(static_cast<ppa_client_handle_t>(_ppa), &op);
  if (err != ESP_OK) {
    static bool reported = false;
    if (!reported) {
      reported = true;
      Serial.printf("Display: PPA YUV conversion failed (%s).\n", esp_err_to_name(err));
    }
    return false;
  }
  fillPads(dst, true);  // black bands round the video picture
  _direct = dst;
  return true;
}

void PanelDisplay::endDirectFrame() {
  if (_direct == nullptr) return;
  uint16_t *fb = _direct;
  _direct = nullptr;
  esp_lcd_panel_handle_t panel = static_cast<esp_lcd_panel_handle_t>(_panel);
  // The driver's own frame buffer: written back from the CPU cache (the overlays) and,
  // double-buffered, shown from the next vertical sync.
  esp_lcd_panel_draw_bitmap(panel, 0, 0, LCD_PANEL_WIDTH, LCD_PANEL_HEIGHT, fb);
  if (LCD_DOUBLE_BUFFER) {
    _front ^= 1;
    _swapPending = true;
    _swapAtVsync = vsyncCount;
    _swapRequestUs = esp_timer_get_time();
  }
}
