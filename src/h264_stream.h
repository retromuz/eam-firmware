// H.264 stream helpers for the VIDEO page's H.264 test (video_player.cpp): finding NAL
// units in an Annex-B byte stream, reading the frame size / frame rate / profile from the
// sequence parameter set (SPS), and converting the decoder's I420 pictures to RGB565.
// Plain C++ with no Arduino or ESP-IDF dependencies, so it can be tested on a computer.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace h264 {

// NAL unit types used here (ITU-T H.264 table 7-1).
constexpr uint8_t NAL_SLICE = 1;
constexpr uint8_t NAL_IDR = 5;
constexpr uint8_t NAL_SPS = 7;
constexpr uint8_t NAL_PPS = 8;

// Offset of the next Annex-B start code (00 00 01) that begins at or after `from` in
// buf[0..len), or `len` if there is none.
size_t findStartCode(const uint8_t *buf, size_t from, size_t len);

// Offset just past the start code at or after `from` (i.e. the NAL header byte), or `len`.
size_t nalPayload(const uint8_t *buf, size_t from, size_t len);

struct SpsInfo {
  uint8_t profile = 0;      // profile_idc: 66 Baseline, 77 Main, 100 High
  uint8_t constraints = 0;  // constraint_set flags byte (0x40 = constraint_set1: Constrained Baseline)
  uint8_t level = 0;        // level_idc (e.g. 40 = 4.0)
  uint16_t width = 0;       // displayed size, after cropping
  uint16_t height = 0;
  uint16_t codedWidth = 0;  // decoded size (whole macroblocks), before cropping
  uint16_t codedHeight = 0;
  uint16_t cropLeft = 0;    // where the displayed part starts in the decoded picture
  uint16_t cropTop = 0;
  bool frameMbsOnly = true;  // false = interlaced coding
  bool fullRange = false;    // video_full_range_flag (VUI): Y 0-255 instead of 16-235
  float fps = 0;             // from the VUI timing info; 0 = not in the stream
};

// Parses an SPS NAL unit; `nal` points at its NAL header byte (type 7). Returns false if it
// is not an SPS or is cut short. Fills as much of `out` as it read (profile first).
bool parseSps(const uint8_t *nal, size_t len, SpsInfo &out);

// I420 (Y plane, then U, then V; 4:2:0) to RGB565 as the CPU stores it (red in the top
// bits, like RGB565()), BT.601. `fullRange`: Y/U/V use 0-255 (JPEG style) rather than the
// video range 16-235/240. Width and height must be even; outStride in pixels.
void i420ToRgb565(const uint8_t *y, const uint8_t *u, const uint8_t *v, int width, int height,
                  int lumaStride, int chromaStride, uint16_t *out, int outStride, bool fullRange);

// I420 to the ESP32-P4's packed YUV420 (what its PPA, JPEG and ISP blocks use, and
// esp_h264's O_UYY_E_VYY): each pair of rows becomes
//   row 0: U Y Y U Y Y ...   (U of each 2x2 block, then that block's two top Y)
//   row 1: V Y Y V Y Y ...   (V, then the two bottom Y)
// 1.5 bytes per pixel. Width must be a multiple of 8, height even; strides in bytes.
// Rows are copied 32 bits at a time when y, u, v and out are 4-byte aligned.
void i420ToPackedYuv420(const uint8_t *y, const uint8_t *u, const uint8_t *v, int width, int height,
                        int lumaStride, int chromaStride, uint8_t *out, int outStride);

// Packed YUV420 (as i420ToPackedYuv420() writes it) to RGB565, like i420ToRgb565(): the
// CPU fallback when the PPA can't convert. inStride in bytes, outStride in pixels.
void packedYuv420ToRgb565(const uint8_t *in, int width, int height, int inStride, uint16_t *out,
                          int outStride, bool fullRange);

}  // namespace h264
