// Driver for the V2.2 board's single display: a 3.99" 400x960 ST7701S panel on the
// ESP32-P4's parallel RGB interface (see board_config.h for the pin map).
//
// The ST7701S is configured once over a 3-wire, 9-bit SPI link (bit-banged here - it is
// only a few hundred bytes at boot), after which pixels are clocked out continuously
// from a frame buffer by the ESP-IDF RGB LCD driver.
//
// All drawing goes through the Arduino_GFX API into a landscape 960x400 back buffer in
// PSRAM; nothing reaches the glass until flush() copies it into one of the panel's
// portrait 400x960 frame buffers, doing the 90-degree rotation the ST7701S cannot do
// itself. The copy and rotation are done by the ESP32-P4's pixel-processing accelerator
// (PPA) when LCD_USE_PPA is set, by the CPU otherwise. With LCD_DOUBLE_BUFFER the panel
// has two frame buffers: each flush() fills the one not on screen and the driver
// switches to it at the next vertical sync, so a frame is never shown half-drawn.
#pragma once

#include <Arduino_GFX_Library.h>

#include "board_config.h"

class PanelDisplay : public Arduino_GFX {
 public:
  PanelDisplay();

  // Resets and initialises the ST7701S, starts the RGB interface and allocates the back
  // buffer. Returns false (and logs why) if any step failed.
  bool begin(int32_t speed = GFX_NOT_DEFINED) override;
  void writePixelPreclipped(int16_t x, int16_t y, uint16_t color) override;

  // Faster fills than the per-pixel defaults. Deliberately not marked `override`: if a
  // future Arduino_GFX release changes these signatures the build still succeeds and
  // simply falls back to the slower per-pixel path.
  void writeFillRectPreclipped(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
  void writeFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color);
  void writeFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color);

  // Text: with smooth text on, characters printed with the built-in font at a size that
  // smooth_font.h has (2, 3, 4, 6, 9) are drawn as anti-aliased glyphs in the same 6x8
  // cell, so layouts don't move; other sizes keep the retro pixel font. Off = retro
  // pixel font everywhere (Arduino_GFX's own drawing).
  using Arduino_GFX::write;  // keep the other write() overloads visible
  size_t write(uint8_t c) override;
  void setSmoothText(bool on) { _smoothText = on; }
  bool smoothText() const { return _smoothText; }
  // Smooth text normally blends its edges only in the display's own back buffer (a buffer
  // swapped in with setBackBuffer() was written by DMA and its cached copy may be stale).
  // A caller that has just painted the area under the text itself (e.g. the settings
  // overlay's black box on a video frame) can allow blending there too.
  void setBlendAnywhere(bool on) { _blendAnywhere = on; }

  // Copies the back buffer to the panel (the whole frame; flushRect() is kept for
  // callers that only changed a region, and does the same).
  void flush();
  void flushRect(int16_t x, int16_t y, int16_t w, int16_t h);

  bool ok() const { return _fb[0] != nullptr && _back != nullptr; }

  // Restarts the RGB controller and its DMA from the top of the frame at the next flush()
  // (see LCD_RESYNC_INTERVAL_MS) - clears a slipped picture. Nothing calls it at present:
  // at the 15 MHz pixel clock the picture no longer slips.
  void requestResync() { _resyncRequested = true; }

  // Copies w pixels to landscape row y from x on, wherever drawing goes at the moment (the
  // back buffer, a swapped-in video frame, or the panel buffer of a direct H.264 frame).
  // No clipping: the caller keeps it on the screen.
  void writeRow(int16_t x, int16_t y, const uint16_t *src, int16_t w);

  // Points drawing and flush() at another landscape SCREEN_WIDTH x SCREEN_HEIGHT RGB565
  // buffer (PSRAM, cache-line aligned, like the back buffer) and returns the previous one.
  // The video player uses it to draw its overlay on a decoded frame and show it without a
  // copy; it puts the previous buffer back straight after.
  // The buffer drawing currently goes to.
  uint16_t *backBuffer() const { return _back; }

  uint16_t *setBackBuffer(uint16_t *buffer) {
    uint16_t *previous = _back;
    _back = buffer;
    return previous;
  }

  // A video frame in the ESP32-P4's packed YUV420 (VIDEO page, H.264): a picW x picH
  // landscape picture in DMA-capable PSRAM, of which the block at (blockX, blockY) is
  // scaled by `scale` (a multiple of 1/16) to exactly SCREEN_WIDTH x SCREEN_HEIGHT.
  struct YuvFrame {
    const void *data;
    uint16_t picW, picH;
    uint16_t blockX, blockY, blockW, blockH;
    float scale;
    bool fullRange;  // Y/U/V 0-255, else 16-235/240
    bool rgbSwap;
  };
  // Converts, scales and turns `frame` into the panel's next frame buffer in one PPA pass,
  // then points drawing there (in the usual landscape coordinates) for the overlays.
  // endDirectFrame() shows it. Returns false (nothing changed) without the PPA, or if it
  // fails.
  bool beginYuvFrame(const YuvFrame &frame);
  void endDirectFrame();

  // Bring-up test that bypasses the landscape back buffer and the 90-degree copy: fills
  // the panel's own portrait frame buffer with `count` equal colour bands, either down
  // the panel's 960 lines (acrossLines = true: each band is a group of whole lines, so it
  // tests the gate/row scanning) or across its 400 columns (false: each band is a group
  // of columns, testing the source/column driver), and shows it.
  void showNativeBands(bool acrossLines, const uint16_t *colors, uint8_t count);

 private:
  void spiWrite9(bool isData, uint8_t value);
  void sendInitSequence();
  void rotateInto(uint16_t *dst);
  void rotatePicture(uint16_t *dst);
  void fillPads(uint16_t *dst, bool black);
  void resyncIfDue();
  void waitForSwap();

  bool drawSmoothChar(uint8_t c);

  // Where landscape (x, y) is drawn: the back buffer, or between beginYuvFrame() and
  // endDirectFrame() the panel frame buffer, through the 90-degree turn (see rotateInto()).
  uint16_t *pixel(int16_t x, int16_t y) const {
    if (_direct == nullptr) return _back + static_cast<int32_t>(y) * SCREEN_WIDTH + x;
    return LCD_FLIP_180
               ? _direct + static_cast<int32_t>(LCD_PANEL_HEIGHT - 1 - x) * LCD_PANEL_WIDTH + LCD_PANEL_PAD + y
               : _direct + static_cast<int32_t>(x) * LCD_PANEL_WIDTH + (LCD_PANEL_WIDTH - 1 - LCD_PANEL_PAD - y);
  }

  uint16_t *_back = nullptr;  // landscape SCREEN_WIDTH x SCREEN_HEIGHT, what we draw into
  uint16_t *_ownBack = nullptr;  // the back buffer begin() allocated (_back may be swapped)
  bool _smoothText = false;
  bool _blendAnywhere = false;
  uint16_t *_direct = nullptr;  // panel frame buffer drawn into directly, see pixel()
  // Portrait LCD_PANEL_WIDTH x LCD_PANEL_HEIGHT frame buffers, owned by esp_lcd. _fb[1]
  // is only used with LCD_DOUBLE_BUFFER; _front is the one on screen.
  uint16_t *_fb[2] = {nullptr, nullptr};
  uint8_t _front = 0;
  // Per frame buffer: its LCD_PANEL_PAD columns each side (3.4" panel) hold black, as video
  // wants them, rather than the edge colours fillPads() spread there for a drawn page.
  bool _padsBlack[2] = {true, true};
  bool _swapPending = false;  // a buffer switch was requested and may not have happened yet
  uint32_t _swapAtVsync = 0;  // vertical sync count just after that request
  int64_t _swapRequestUs = 0;  // when it was made
  void *_vsync = nullptr;     // SemaphoreHandle_t, given at every vertical sync
  void *_ppa = nullptr;       // ppa_client_handle_t, or nullptr for the CPU copy
  void *_panel = nullptr;     // esp_lcd_panel_handle_t
  bool _resyncRequested = false;
  uint32_t _lastResyncMs = 0;
};
