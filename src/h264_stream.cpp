#include "h264_stream.h"

#include <string.h>

namespace h264 {

size_t findStartCode(const uint8_t *buf, size_t from, size_t len) {
  if (len < 3) return len;
  for (size_t i = from; i + 2 < len;) {
    // Look at the third byte first: unless it is 0 or 1, no start code can begin at i,
    // i+1 or i+2's... skip ahead by 3 (the common case in slice data).
    uint8_t c = buf[i + 2];
    if (c > 1) {
      i += 3;
      continue;
    }
    if (c == 1 && buf[i] == 0 && buf[i + 1] == 0) return i;
    i++;
  }
  return len;
}

size_t nalPayload(const uint8_t *buf, size_t from, size_t len) {
  size_t sc = findStartCode(buf, from, len);
  return sc + 3 <= len ? sc + 3 : len;
}

namespace {

// Reads bits from an RBSP (emulation-prevention bytes already removed).
struct BitReader {
  const uint8_t *data;
  size_t bits;
  size_t pos = 0;
  bool overrun = false;

  BitReader(const uint8_t *d, size_t bytes) : data(d), bits(bytes * 8) {}

  uint32_t u(int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++) {
      if (pos >= bits) {
        overrun = true;
        return 0;
      }
      v = (v << 1) | ((data[pos >> 3] >> (7 - (pos & 7))) & 1);
      pos++;
    }
    return v;
  }
  uint32_t ue() {
    int zeros = 0;
    while (u(1) == 0) {
      if (overrun || ++zeros > 31) {
        overrun = true;
        return 0;
      }
    }
    if (zeros == 0) return 0;
    return ((1u << zeros) - 1) + u(zeros);
  }
  int32_t se() {
    uint32_t k = ue();
    return (k & 1) ? static_cast<int32_t>((k + 1) / 2) : -static_cast<int32_t>(k / 2);
  }
};

void skipScalingList(BitReader &br, int size) {
  int last = 8, next = 8;
  for (int j = 0; j < size; j++) {
    if (next != 0) {
      int delta = br.se();
      next = (last + delta + 256) % 256;
    }
    last = (next == 0) ? last : next;
  }
}

}  // namespace

bool parseSps(const uint8_t *nal, size_t len, SpsInfo &out) {
  if (len < 4 || (nal[0] & 0x1F) != NAL_SPS) return false;
  // RBSP: drop emulation-prevention bytes (00 00 03 -> 00 00). An SPS is small; anything
  // past 256 bytes is not needed for the fields read here.
  uint8_t rbsp[256];
  size_t n = 0;
  int zeros = 0;
  for (size_t i = 1; i < len && n < sizeof(rbsp); i++) {
    uint8_t b = nal[i];
    if (zeros >= 2 && b == 3) {
      zeros = 0;
      continue;
    }
    zeros = (b == 0) ? zeros + 1 : 0;
    rbsp[n++] = b;
  }
  BitReader br(rbsp, n);
  out.profile = static_cast<uint8_t>(br.u(8));
  out.constraints = static_cast<uint8_t>(br.u(8));
  out.level = static_cast<uint8_t>(br.u(8));
  br.ue();  // seq_parameter_set_id
  uint32_t chromaFormat = 1;
  switch (out.profile) {
    case 100: case 110: case 122: case 244: case 44: case 83: case 86: case 118: case 128:
    case 138: case 139: case 134: case 135: {
      chromaFormat = br.ue();
      if (chromaFormat == 3) br.u(1);  // separate_colour_plane_flag
      br.ue();                         // bit_depth_luma_minus8
      br.ue();                         // bit_depth_chroma_minus8
      br.u(1);                         // qpprime_y_zero_transform_bypass_flag
      if (br.u(1)) {                   // seq_scaling_matrix_present_flag
        int lists = chromaFormat != 3 ? 8 : 12;
        for (int i = 0; i < lists; i++) {
          if (br.u(1)) skipScalingList(br, i < 6 ? 16 : 64);
        }
      }
      break;
    }
    default:
      break;
  }
  br.ue();  // log2_max_frame_num_minus4
  uint32_t pocType = br.ue();
  if (pocType == 0) {
    br.ue();  // log2_max_pic_order_cnt_lsb_minus4
  } else if (pocType == 1) {
    br.u(1);  // delta_pic_order_always_zero_flag
    br.se();  // offset_for_non_ref_pic
    br.se();  // offset_for_top_to_bottom_field
    uint32_t cycle = br.ue();
    for (uint32_t i = 0; i < cycle && i < 256 && !br.overrun; i++) br.se();
  }
  br.ue();  // max_num_ref_frames
  br.u(1);  // gaps_in_frame_num_value_allowed_flag
  uint32_t widthMbs = br.ue() + 1;
  uint32_t heightUnits = br.ue() + 1;
  out.frameMbsOnly = br.u(1) != 0;
  if (!out.frameMbsOnly) br.u(1);  // mb_adaptive_frame_field_flag
  br.u(1);                         // direct_8x8_inference_flag
  uint32_t cropL = 0, cropR = 0, cropT = 0, cropB = 0;
  if (br.u(1)) {  // frame_cropping_flag
    cropL = br.ue();
    cropR = br.ue();
    cropT = br.ue();
    cropB = br.ue();
  }
  uint32_t cropUnitX = (chromaFormat == 1 || chromaFormat == 2) ? 2 : 1;
  uint32_t cropUnitY = ((chromaFormat == 1) ? 2 : 1) * (out.frameMbsOnly ? 1 : 2);
  uint32_t w = widthMbs * 16;
  uint32_t h = heightUnits * 16 * (out.frameMbsOnly ? 1 : 2);
  uint32_t cw = (cropL + cropR) * cropUnitX, ch = (cropT + cropB) * cropUnitY;
  out.width = static_cast<uint16_t>(cw < w ? w - cw : 0);
  out.height = static_cast<uint16_t>(ch < h ? h - ch : 0);
  out.codedWidth = static_cast<uint16_t>(w);
  out.codedHeight = static_cast<uint16_t>(h);
  out.cropLeft = static_cast<uint16_t>(cropL * cropUnitX);
  out.cropTop = static_cast<uint16_t>(cropT * cropUnitY);
  if (br.overrun) return false;

  if (br.u(1)) {  // vui_parameters_present_flag
    if (br.u(1)) {  // aspect_ratio_info_present_flag
      if (br.u(8) == 255) br.u(32);  // Extended_SAR: sar_width, sar_height
    }
    if (br.u(1)) br.u(1);  // overscan_info_present_flag -> overscan_appropriate_flag
    if (br.u(1)) {         // video_signal_type_present_flag
      br.u(3);             // video_format
      out.fullRange = br.u(1) != 0;
      if (br.u(1)) br.u(24);  // colour_description_present_flag -> primaries, transfer, matrix
    }
    if (br.u(1)) {  // chroma_loc_info_present_flag
      br.ue();
      br.ue();
    }
    if (br.u(1)) {  // timing_info_present_flag
      uint32_t unitsInTick = br.u(32);
      uint32_t timeScale = br.u(32);
      if (!br.overrun && unitsInTick != 0 && timeScale != 0) {
        out.fps = static_cast<float>(timeScale) / (2.0f * static_cast<float>(unitsInTick));
      }
    }
  }
  return true;  // a VUI cut short only loses the frame rate / range, not the size
}

namespace {

// BT.601 YUV -> RGB in integer steps, per component and range, and clamping tables that
// return the RGB565 field directly. The sums y + (u/v terms) stay within
// -CLIP_OFFSET..CLIP_SIZE-CLIP_OFFSET for every 8-bit input.
constexpr int CLIP_OFFSET = 320;
constexpr int CLIP_SIZE = 896;

struct Tables {
  bool built = false;
  bool fullRange = false;
  int16_t y[256], rv[256], gu[256], gv[256], bu[256];
  uint16_t r[CLIP_SIZE], g[CLIP_SIZE], b[CLIP_SIZE];
};
Tables tables;

int roundToInt(float v) { return static_cast<int>(v >= 0 ? v + 0.5f : v - 0.5f); }

void buildTables(bool fullRange) {
  // Limited range: Y 16-235, Cb/Cr 16-240. Full range (JPEG): all 0-255.
  const float ky = fullRange ? 1.0f : 255.0f / 219.0f;
  const float kc = fullRange ? 1.0f : 255.0f / 224.0f;
  const int y0 = fullRange ? 0 : 16;
  for (int i = 0; i < 256; i++) {
    float c = static_cast<float>(i - 128) * kc;
    tables.y[i] = static_cast<int16_t>(roundToInt(static_cast<float>(i - y0) * ky));
    tables.rv[i] = static_cast<int16_t>(roundToInt(1.402f * c));
    tables.gu[i] = static_cast<int16_t>(roundToInt(-0.344136f * c));
    tables.gv[i] = static_cast<int16_t>(roundToInt(-0.714136f * c));
    tables.bu[i] = static_cast<int16_t>(roundToInt(1.772f * c));
  }
  for (int i = 0; i < CLIP_SIZE; i++) {
    int v = i - CLIP_OFFSET;
    v = v < 0 ? 0 : (v > 255 ? 255 : v);
    tables.r[i] = static_cast<uint16_t>((v >> 3) << 11);
    tables.g[i] = static_cast<uint16_t>((v >> 2) << 5);
    tables.b[i] = static_cast<uint16_t>(v >> 3);
  }
  tables.fullRange = fullRange;
  tables.built = true;
}

}  // namespace

void i420ToRgb565(const uint8_t *y, const uint8_t *u, const uint8_t *v, int width, int height,
                  int lumaStride, int chromaStride, uint16_t *out, int outStride, bool fullRange) {
  if (!tables.built || tables.fullRange != fullRange) buildTables(fullRange);
  const int16_t *ty = tables.y;
  const uint16_t *R = tables.r + CLIP_OFFSET;
  const uint16_t *G = tables.g + CLIP_OFFSET;
  const uint16_t *B = tables.b + CLIP_OFFSET;
  for (int row = 0; row + 1 < height; row += 2) {
    const uint8_t *y0 = y + static_cast<size_t>(row) * lumaStride;
    const uint8_t *y1 = y0 + lumaStride;
    const uint8_t *pu = u + static_cast<size_t>(row / 2) * chromaStride;
    const uint8_t *pv = v + static_cast<size_t>(row / 2) * chromaStride;
    // Two pixels per 32-bit store (outStride and width are even, rows 4-byte aligned).
    uint32_t *o0 = reinterpret_cast<uint32_t *>(out + static_cast<size_t>(row) * outStride);
    uint32_t *o1 = reinterpret_cast<uint32_t *>(out + static_cast<size_t>(row + 1) * outStride);
    for (int x = 0; x < width; x += 2) {
      int cu = *pu++, cv = *pv++;
      int dr = tables.rv[cv], dg = tables.gu[cu] + tables.gv[cv], db = tables.bu[cu];
      int a = ty[y0[x]], b = ty[y0[x + 1]];
      *o0++ = static_cast<uint32_t>(R[a + dr] | G[a + dg] | B[a + db]) |
              (static_cast<uint32_t>(R[b + dr] | G[b + dg] | B[b + db]) << 16);
      a = ty[y1[x]];
      b = ty[y1[x + 1]];
      *o1++ = static_cast<uint32_t>(R[a + dr] | G[a + dg] | B[a + db]) |
              (static_cast<uint32_t>(R[b + dr] | G[b + dg] | B[b + db]) << 16);
    }
  }
}

void packedYuv420ToRgb565(const uint8_t *in, int width, int height, int inStride, uint16_t *out,
                          int outStride, bool fullRange) {
  if (!tables.built || tables.fullRange != fullRange) buildTables(fullRange);
  const int16_t *ty = tables.y;
  const uint16_t *R = tables.r + CLIP_OFFSET;
  const uint16_t *G = tables.g + CLIP_OFFSET;
  const uint16_t *B = tables.b + CLIP_OFFSET;
  for (int row = 0; row + 1 < height; row += 2) {
    const uint8_t *a = in + static_cast<size_t>(row) * inStride;  // U Y Y ...
    const uint8_t *b = a + inStride;                               // V Y Y ...
    uint32_t *o0 = reinterpret_cast<uint32_t *>(out + static_cast<size_t>(row) * outStride);
    uint32_t *o1 = reinterpret_cast<uint32_t *>(out + static_cast<size_t>(row + 1) * outStride);
    for (int x = 0; x < width; x += 2, a += 3, b += 3) {
      int cu = a[0], cv = b[0];
      int dr = tables.rv[cv], dg = tables.gu[cu] + tables.gv[cv], db = tables.bu[cu];
      int p = ty[a[1]], q = ty[a[2]];
      *o0++ = static_cast<uint32_t>(R[p + dr] | G[p + dg] | B[p + db]) |
              (static_cast<uint32_t>(R[q + dr] | G[q + dg] | B[q + db]) << 16);
      p = ty[b[1]];
      q = ty[b[2]];
      *o1++ = static_cast<uint32_t>(R[p + dr] | G[p + dg] | B[p + db]) |
              (static_cast<uint32_t>(R[q + dr] | G[q + dg] | B[q + db]) << 16);
    }
  }
}

namespace {

// One output row: c[i] then y[2i], y[2i+1] for each pair of pixels.
void packRow(const uint8_t *y, const uint8_t *c, int width, uint8_t *out) {
  bool aligned = ((reinterpret_cast<uintptr_t>(y) | reinterpret_cast<uintptr_t>(c) |
                   reinterpret_cast<uintptr_t>(out)) & 3) == 0;
  int x = 0;
  if (aligned) {
    // 8 pixels: 8 Y + 4 chroma in, 12 bytes (3 words) out, little-endian:
    //   c0 y0 y1 c1 | y2 y3 c2 y4 | y5 c3 y6 y7
    const uint32_t *y32 = reinterpret_cast<const uint32_t *>(y);
    const uint32_t *c32 = reinterpret_cast<const uint32_t *>(c);
    uint32_t *o32 = reinterpret_cast<uint32_t *>(out);
    for (; x + 8 <= width; x += 8) {
      uint32_t ya = *y32++, yb = *y32++, cc = *c32++;
      *o32++ = (cc & 0xFF) | ((ya & 0xFFFF) << 8) | ((cc & 0xFF00) << 16);
      *o32++ = (ya >> 16) | ((cc & 0xFF0000)) | ((yb & 0xFF) << 24);
      *o32++ = ((yb >> 8) & 0xFF) | ((cc >> 24) << 8) | ((yb >> 16) << 16);
    }
  }
  for (; x < width; x += 2) {  // the rest, or everything when not aligned
    out[x / 2 * 3] = c[x / 2];
    out[x / 2 * 3 + 1] = y[x];
    out[x / 2 * 3 + 2] = y[x + 1];
  }
}

}  // namespace

void i420ToPackedYuv420(const uint8_t *y, const uint8_t *u, const uint8_t *v, int width, int height,
                        int lumaStride, int chromaStride, uint8_t *out, int outStride) {
  for (int row = 0; row + 1 < height; row += 2) {
    const uint8_t *cu = u + static_cast<size_t>(row / 2) * chromaStride;
    const uint8_t *cv = v + static_cast<size_t>(row / 2) * chromaStride;
    packRow(y + static_cast<size_t>(row) * lumaStride, cu, width, out + static_cast<size_t>(row) * outStride);
    packRow(y + static_cast<size_t>(row + 1) * lumaStride, cv, width,
            out + static_cast<size_t>(row + 1) * outStride);
  }
}

}  // namespace h264
