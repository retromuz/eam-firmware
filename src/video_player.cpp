#include "video_player.h"

#include <FS.h>
#include <string.h>
#include <strings.h>

#include <algorithm>
#include <vector>

#include "board_config.h"
#include "card_markers.h"
#include "display_panel.h"
#include "driver/jpeg_decode.h"
#include "esp_async_memcpy.h"
#include "esp_cache.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "ff.h"  // FatFs, read directly: 64-bit file positions (see readAt())
#include "h264_stream.h"
#include "h264bsd_decoder.h"  // third_party/tinyh264: Espressif's software H.264 decoder
#include "media_files.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sd_card.h"
#include "sd_logger.h"
#include "ui.h"

namespace {
constexpr const char *VIDEO_DIR = "/videos";
constexpr size_t FRAME_BYTES = static_cast<size_t>(SCREEN_WIDTH) * SCREEN_HEIGHT * sizeof(uint16_t);

enum class State : uint8_t {
  Unavailable,  // begin() failed
  Idle,         // page not shown
  NoCard,
  CardBusy,     // card shared with a computer over USB (gate held elsewhere)
  NoFiles,
  BadFile,      // not an MJPEG AVI / Baseline H.264, or not 960x400
  Moving,       // paused: car moving
  Starting,     // opening / buffering
  Playing,
};

SdLogger *logger = nullptr;
PanelDisplay *display = nullptr;
jpeg_decoder_handle_t decoder = nullptr;
uint8_t *inBuf = nullptr;     // one compressed frame (DMA-capable)
size_t inBufSize = 0;
uint16_t *frames[VIDEO_FRAME_BUFFERS] = {};
QueueHandle_t freeQ = nullptr;   // indices of frame buffers the task may decode into
QueueHandle_t readyQ = nullptr;  // decoded frames waiting to be shown
TaskHandle_t task = nullptr;

// An H.264 file's pictures: the decoded size (= the packed YUV420 frame's size) and the
// block of it that the PPA scales up to the screen (960x400 at 1x, 768x320 at 1.25x,
// 480x200 at 2x...). Travels with each frame, so a file change can't mix them up.
struct H264Geometry {
  uint16_t picW = SCREEN_WIDTH, picH = SCREEN_HEIGHT;
  uint16_t blockX = 0, blockY = 0, blockW = SCREEN_WIDTH, blockH = SCREEN_HEIGHT;
  uint8_t scale16 = 16;  // scale x 16 (the PPA scales in 1/16 steps)
  bool fullRange = false;
  size_t stride() const { return static_cast<size_t>(picW) * 3 / 2; }
  size_t bytes() const { return stride() * picH; }
};

struct ReadyFrame {
  int index;
  int64_t dueUs;
  uint32_t generation;
  bool yuv;          // packed YUV420 (H.264), else RGB565
  H264Geometry geo;  // yuv only
};

// Shared between main.cpp's calls and the task. Plain fields: written by one side, read by
// the other; the worst case is one frame of delay in noticing a change.
volatile bool pageShown = false;
volatile bool allowed = true;
const char *volatile pausedWhy = nullptr;  // setAllowed(false, why); nullptr = car moving
MediaOverlayFn extraOverlay = nullptr;  // main.cpp's settings overlay, on top of everything
volatile bool infoShown = true;  // file name, time left, progress line
volatile bool nextRequested = false;
volatile uint32_t generation = 0;  // bumped on every start/stop; stale frames are dropped
volatile State state = State::Unavailable;
volatile uint32_t progressPermille = 0;
volatile uint32_t nameShownUntilMs = 0;
char currentName[256] = "";  // path below /videos, e.g. "Trip/clip.avi"
char shownName[256] = "";    // the same as the display font can draw it (nameForDisplay())
char problem[300] = "";      // detail line for NoFiles / BadFile
volatile uint16_t fileNumber = 0, fileCount = 0;

// VIDEO_DEBUG_LOG counters (each written by one side only).
struct VideoStats {
  volatile uint32_t decoded = 0, retimed = 0, retimedMs = 0, repeats = 0, decodeErrors = 0;  // task
  volatile uint32_t bytesRead = 0, readUs = 0, decodeUs = 0;                     // task
  volatile uint32_t convertUs = 0;     // H.264 byte shuffle (converter task, or the task)
  volatile uint32_t ppaUs = 0;         // H.264 PPA convert-and-rotate (main)
  volatile uint32_t shown = 0, droppedBehind = 0, droppedStale = 0;              // main
  volatile uint32_t showCalls = 0, maxCallGapMs = 0, lastCallMs = 0;             // main
  volatile int32_t lastShowLagMs = 0;                                            // main
} stats;
uint32_t statsDueMs = 0;

// ---- Task-side state ---------------------------------------------------------------
std::vector<String> files;  // sorted names in /videos
int fileIndex = 0;
// Resume point kept on the card ("<file>.video" + "<seconds>.time", card_markers.h).
volatile bool cardChangedFlag = false;  // set by cardChanged(); the task reloads
bool resumeLoadPending = true;          // read the card's markers at the next open
uint32_t resumeSeconds = 0;             // seek here after the next header parse
uint32_t lastResumeSaveMs = 0;
// The video file is read through FatFs directly, not the Arduino File API: File's
// position()/seek() are 32-bit signed (newlib's long), so every read past 2 GiB failed -
// "read error" ~2 GiB into a long film. FatFs (compiled with exFAT, src/fatfs_exfat/) has
// 64-bit positions, and all offsets below are 64-bit.
FIL fil;
bool fileOpen = false;
bool gateHeld = false;
// AVI parse position, kept across pauses so playback resumes where it stopped.
struct AviPos {
  uint64_t pos = 0;      // next chunk header offset; 0 = start of file (parse the header)
  uint64_t moviEnd = 0;  // end of the movi list being read; 0 = between movi lists
  uint32_t usPerFrame = 41667;
  uint32_t frameNo = 0;  // frames passed since the start of the file
  uint32_t totalFrames = 0;  // from the header; 0 = unknown (no remaining time shown)
  uint64_t superIndexPos = 0;  // OpenDML 'indx' of the video stream (0 = none), for seeking
  bool sizeChecked = false;
} avi;
uint64_t fileSize = 0;
int64_t startUs = 0;  // when frame 0 would have been due

// ---- H.264 test (.h264 / .264 files) ----------------------------------------------------
// Raw H.264 byte streams (Annex B, as `make video ... H264=1` writes them), Constrained
// Baseline profile, 960x400, decoded in software by tinyh264 (third_party/tinyh264) and
// converted from I420 to RGB565 by the PPA (or the CPU, VIDEO_H264_PPA_CONVERT). avi.pos is then the file offset of the next
// NAL unit; avi.totalFrames stays 0 (a raw stream has no index), so no time left is shown.
// Pausing keeps the decoder, so playback carries on from the same NAL unit; there is no
// seeking, so a resume point saved before power-off restarts the file.
bool h264File = false;            // the open file is H.264 (else MJPEG AVI)
h264bsd_hd_t h264Dec = nullptr;   // decoder, kept across pauses of the same file
uint8_t *h264Buf = nullptr;       // stream bytes read ahead (PSRAM)
size_t h264BufSize = 0;
size_t h264Rd = 0, h264Wr = 0;    // unread bytes: h264Buf[h264Rd .. h264Wr)
uint64_t h264BufPos = 0;          // file offset of h264Buf[0]
bool h264Eof = false;             // h264Buf holds the rest of the file
H264Geometry h264Geo;             // the open file's (task side; frames carry their own)
bool h264GeoChecked = false;      // checked against the first decoded picture
// Picture size as the decoder reports it. It writes these only when it takes in a stream
// header (SPS), not with every picture, so they must outlive each decode call.
u32 h264Width = 0, h264Height = 0;
// Each decoded picture (I420, inside the decoder) is reshuffled into the P4's packed YUV420
// in a frame buffer (frames[]: 576 KB of their 768 KB). When it is due, one PPA pass
// converts it to RGB565 and turns it straight into the panel's frame buffer
// (PanelDisplay::beginYuvFrame()), and the overlays are drawn there.
//   - VIDEO_H264_PARALLEL_CONVERT: the reshuffle runs on core 1 (converterTask) while core 0
//     decodes the next picture. The decoder keeps a reference picture untouched while it
//     decodes the next one, so one reshuffle may run behind decoding; a non-reference
//     picture is reshuffled before decoding goes on.
//   - VIDEO_H264_SHUFFLE_DMA: the reshuffle writes strips of rows into internal RAM and a
//     DMA (async memcpy) copies them to the frame buffer, so the CPU never writes PSRAM.
constexpr int H264_STRIP_ROWS = 8;
// Strip buffers, sized for the widest picture (960 px: 11.5 KB). The DMA needs a strip to
// be a whole number of 128-byte cache lines - true for widths that are multiples of 32.
constexpr size_t H264_STRIP_MAX_BYTES = static_cast<size_t>(SCREEN_WIDTH) * 3 / 2 * H264_STRIP_ROWS;
constexpr size_t H264_DMA_ALIGN = 128;
bool h264LastRef = true;  // the last decoded picture is a reference picture (nal_ref_idc)
struct ConvertJob {
  const uint8_t *pic;  // decoder's I420 picture
  int index;           // frame buffer to fill
  int64_t dueUs;
  uint32_t generation;
  H264Geometry geo;
};
QueueHandle_t convertQ = nullptr;           // one job at a time to converterTask
SemaphoreHandle_t convertIdle = nullptr;    // given when converterTask has finished a job
async_memcpy_handle_t stripDma = nullptr;   // VIDEO_H264_SHUFFLE_DMA
uint8_t *strips[2] = {nullptr, nullptr};    // internal RAM, filled in turn
SemaphoreHandle_t stripFree = nullptr;      // counts strips the DMA has finished with

uint32_t rd32(const uint8_t *p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
uint32_t padded(uint32_t size) { return size + (size & 1); }  // RIFF chunks are word-aligned

// The card's FatFs drive (sd_card.*, as usb_drive.cpp uses it). The VFS opens
// "/sdcard/videos/x.avi" as "<drive>:/videos/x.avi".
bool openVideoFile(const String &path) {
  uint8_t drive = SDCARD.drive();
  if (drive >= FF_VOLUMES) return false;
  char full[320];
  if (snprintf(full, sizeof(full), "%u:%s", static_cast<unsigned>(drive), path.c_str()) >=
      static_cast<int>(sizeof(full))) {
    return false;
  }
  fileOpen = f_open(&fil, full, FA_READ) == FR_OK;
  return fileOpen;
}

// Whole sectors go from the card straight into dst as one multi-block read; only the
// partial sectors at either end pass through FatFs's own sector buffer.
bool readAt(uint64_t pos, uint8_t *dst, size_t len) {
  if (!fileOpen) return false;
  if (f_tell(&fil) != pos && f_lseek(&fil, pos) != FR_OK) return false;
  UINT got = 0;
  return f_read(&fil, dst, static_cast<UINT>(len), &got) == FR_OK && got == len;
}

bool isH264Name(const char *name) {
  const char *dot = strrchr(name, '.');
  return dot != nullptr && (strcasecmp(dot, ".h264") == 0 || strcasecmp(dot, ".264") == 0);
}

bool isVideoName(const char *name) {
  const char *dot = strrchr(name, '.');
  return dot != nullptr && name[0] != '.' && (strcasecmp(dot, ".avi") == 0 || isH264Name(name));
}

void scanFiles() {
  listMediaFiles(logger->cardFs(), VIDEO_DIR, isVideoName, files);  // subfolders included
  fileCount = static_cast<uint16_t>(files.size());
  if (fileIndex >= static_cast<int>(files.size())) fileIndex = 0;
}

void closeFile() {
  if (fileOpen) {
    f_close(&fil);
    fileOpen = false;
  }
  if (gateHeld) {
    logger->unlockCardShared();
    gateHeld = false;
  }
}

// The 'hdrl' list between start and end: frame rate and frame count from 'avih'
// (dwMicroSecPerFrame, dwTotalFrames), and for OpenDML files (over 1 GB) the whole file's
// frame count from 'LIST odml' / 'dmlh' - avih then counts only the first 1 GB.
void parseHdrl(uint64_t pos, uint64_t end) {
  uint32_t odmlFrames = 0;
  while (pos + 8 <= end) {
    uint8_t c[24];
    if (!readAt(pos, c, 12)) return;
    uint32_t size = rd32(c + 4);
    if (memcmp(c, "avih", 4) == 0 && size >= 20 && readAt(pos + 8, c, 20)) {
      uint32_t us = rd32(c);
      if (us >= 10000 && us <= 1000000) avi.usPerFrame = us;  // 1..100 fps
      avi.totalFrames = rd32(c + 16);
    } else if (memcmp(c, "LIST", 4) == 0 && memcmp(c + 8, "odml", 4) == 0) {
      if (readAt(pos + 12, c, 12) && memcmp(c, "dmlh", 4) == 0) odmlFrames = rd32(c + 8);
    } else if (memcmp(c, "LIST", 4) == 0 && memcmp(c + 8, "strl", 4) == 0 &&
               avi.superIndexPos == 0) {
      // The first stream is the video (make video writes no audio): note its 'indx'.
      uint64_t q = pos + 12, qEnd = pos + 8 + size;
      while (q + 8 <= qEnd) {
        uint8_t d[8];
        if (!readAt(q, d, 8)) break;
        if (memcmp(d, "indx", 4) == 0) {
          avi.superIndexPos = q;
          break;
        }
        q += 8 + padded(rd32(d + 4));
      }
    }
    pos += 8 + padded(size);
  }
  if (odmlFrames > avi.totalFrames) avi.totalFrames = odmlFrames;
}

// Reads the RIFF/AVI header: frame rate and length from 'hdrl', then positions at the
// first 'movi'.
bool parseHeader() {
  uint8_t h[12];
  if (!readAt(0, h, 12) || memcmp(h, "RIFF", 4) != 0 || memcmp(h + 8, "AVI ", 4) != 0) {
    snprintf(problem, sizeof(problem), "%s is not an AVI file", currentName);
    return false;
  }
  uint64_t pos = 12;
  while (pos + 8 <= fileSize) {
    uint8_t c[12];
    if (!readAt(pos, c, 12)) break;
    uint32_t size = rd32(c + 4);
    if (memcmp(c, "LIST", 4) == 0) {
      if (memcmp(c + 8, "movi", 4) == 0) {
        avi.moviEnd = pos + 8 + size;
        avi.pos = pos + 12;
        return true;
      }
      if (memcmp(c + 8, "hdrl", 4) == 0) parseHdrl(pos + 12, pos + 8 + size);
    }
    pos += 8 + padded(size);
  }
  snprintf(problem, sizeof(problem), "%s has no video data", currentName);
  return false;
}

// ---- Seeking to a frame (resume after power-off) ---------------------------------------
bool isVideoChunkAt(uint64_t pos) {
  uint8_t c[8];
  return pos + 8 <= fileSize && readAt(pos, c, 8) && c[2] == 'd' && (c[3] == 'c' || c[3] == 'b');
}

// Frame `target`'s chunk header from the OpenDML indexes: the super index ('indx') gives
// the standard index ('ix00') covering each part of the file and how many frames it has.
bool findFrameOpenDml(uint32_t target, uint64_t &chunkPos) {
  if (avi.superIndexPos == 0) return false;
  uint8_t h[32];
  if (!readAt(avi.superIndexPos, h, 32) || h[11] != 0x00 /* AVI_INDEX_OF_INDEXES */) return false;
  uint32_t entries = rd32(h + 12);
  uint32_t first = 0;  // frame number at the start of this entry
  for (uint32_t e = 0; e < entries && e < 4096; e++) {
    uint8_t en[16];
    if (!readAt(avi.superIndexPos + 32 + e * 16, en, 16)) return false;
    uint64_t ixPos = rd32(en) | (static_cast<uint64_t>(rd32(en + 4)) << 32);
    uint32_t frames = rd32(en + 12);
    if (target >= first + frames) {
      first += frames;
      continue;
    }
    uint8_t ix[32];
    if (!readAt(ixPos, ix, 32) || ix[0] != 'i' || ix[1] != 'x' || ix[11] != 0x01) return false;
    uint32_t k = target - first;
    if (k >= rd32(ix + 12)) return false;
    uint64_t base = rd32(ix + 20) | (static_cast<uint64_t>(rd32(ix + 24)) << 32);  // qwBaseOffset
    uint8_t item[8];
    if (!readAt(ixPos + 32 + k * 8, item, 8)) return false;
    uint64_t at = base + rd32(item);  // points at the chunk's data
    if (at >= 8 && isVideoChunkAt(at - 8)) {
      chunkPos = at - 8;
      return true;
    }
    if (isVideoChunkAt(at)) {  // some writers point at the header instead
      chunkPos = at;
      return true;
    }
    return false;
  }
  return false;
}

// Frame `target` from the classic 'idx1' index after the first 'movi' (files < 1 GB).
// moviData: offset just after the first movi list's 'movi' tag.
bool findFrameIdx1(uint32_t target, uint64_t moviData, uint64_t &chunkPos) {
  uint8_t h[12];
  if (!readAt(0, h, 12)) return false;
  uint64_t end = 8 + static_cast<uint64_t>(rd32(h + 4)), pos = 12;
  uint64_t idxPos = 0;
  uint32_t idxSize = 0;
  while (pos + 8 <= end && pos + 8 <= fileSize) {
    if (!readAt(pos, h, 8)) return false;
    uint32_t size = rd32(h + 4);
    if (memcmp(h, "idx1", 4) == 0) {
      idxPos = pos + 8;
      idxSize = size;
      break;
    }
    pos += 8 + padded(size);
  }
  if (idxPos == 0) return false;
  uint32_t seen = 0;
  uint8_t buf[16 * 32];
  for (uint32_t off = 0; off + 16 <= idxSize; off += sizeof(buf)) {
    uint32_t n = std::min<uint32_t>(sizeof(buf), idxSize - off) / 16 * 16;
    if (!readAt(idxPos + off, buf, n)) return false;
    for (uint32_t i = 0; i < n; i += 16) {
      const uint8_t *e = buf + i;
      if (!(e[2] == 'd' && (e[3] == 'c' || e[3] == 'b'))) continue;
      if (seen++ != target) continue;
      uint32_t o = rd32(e + 8);
      // Offsets count from the 'movi' tag, or (some writers) from the file start.
      if (moviData >= 4 && isVideoChunkAt(moviData - 4 + o)) {
        chunkPos = moviData - 4 + o;
        return true;
      }
      if (isVideoChunkAt(o)) {
        chunkPos = o;
        return true;
      }
      return false;
    }
    if ((off / sizeof(buf)) % 16 == 15) vTaskDelay(1);  // long index: let IDLE run
  }
  return false;
}

// End of the 'movi' list holding `pos` (walks the top-level RIFF parts; 0 = not found).
uint64_t moviEndAround(uint64_t pos) {
  uint64_t p = 0;
  while (p + 12 <= fileSize) {
    uint8_t h[12];
    if (!readAt(p, h, 12) || memcmp(h, "RIFF", 4) != 0) return 0;
    uint64_t end = p + 8 + padded(rd32(h + 4));
    for (uint64_t q = p + 12; q + 12 <= end && q + 12 <= fileSize;) {
      if (!readAt(q, h, 12)) return 0;
      uint32_t size = rd32(h + 4);
      if (memcmp(h, "LIST", 4) == 0 && memcmp(h + 8, "movi", 4) == 0 && pos >= q + 12 &&
          pos < q + 8 + size) {
        return q + 8 + size;
      }
      q += 8 + padded(size);
    }
    p = end;
  }
  return 0;
}

// Positions playback at frame `target` (header already parsed, avi at the first movi).
// Leaves avi unchanged and returns false if the file's indexes can't place it.
bool seekToFrame(uint32_t target) {
  if (target == 0) return true;
  uint64_t chunkPos = 0;
  if (!findFrameOpenDml(target, chunkPos) && !findFrameIdx1(target, avi.pos, chunkPos)) {
    return false;
  }
  uint64_t moviEnd = moviEndAround(chunkPos);
  if (moviEnd == 0) return false;
  avi.pos = chunkPos;
  avi.moviEnd = moviEnd;
  avi.frameNo = target;
  return true;
}

// Writes the resume point (file + seconds into it) to the card. Task side, gate held.
void saveResume() {
  lastResumeSaveMs = millis();
  if (!MEDIA_RESUME_ON_SD || !gateHeld || files.empty() || !logger->cardPresent()) return;
  fs::FS &cardFs = logger->cardFs();
  uint32_t secs = static_cast<uint32_t>(static_cast<uint64_t>(avi.frameNo) * avi.usPerFrame / 1000000);
  card_markers::set(cardFs, card_markers::VIDEO, files[fileIndex]);
  card_markers::set(cardFs, card_markers::TIME, String(secs));
}

// Reads the resume point from the card: which file, and how far in. Gate held.
void loadResume() {
  resumeSeconds = 0;
  if (!MEDIA_RESUME_ON_SD) return;
  scanFiles();
  fs::FS &cardFs = logger->cardFs();
  String name = card_markers::get(cardFs, card_markers::VIDEO);
  if (name.length() == 0) return;
  for (size_t i = 0; i < files.size(); i++) {
    if (files[i] == name) {
      fileIndex = static_cast<int>(i);
      long secs = card_markers::get(cardFs, card_markers::TIME).toInt();
      resumeSeconds = secs > 0 ? static_cast<uint32_t>(secs) : 0;
      return;
    }
  }
}

// Frame: got one. Repeat: AVI repeated frame. End: end of file. Error: read error.
// Bad: the file can't be played (`problem` says why).
enum class Chunk : uint8_t { Frame, Repeat, End, Error, Bad };

// Next video frame ('##dc'/'##db') into inBuf. Steps into 'LIST rec ' lists, and across
// OpenDML 'RIFF AVIX' extensions (files over 1 GB) to their own 'movi' lists.
Chunk nextVideoChunk(uint32_t &size) {
  for (;;) {
    if (avi.pos + 8 > fileSize) return Chunk::End;
    uint8_t c[12];
    if (!readAt(avi.pos, c, 8)) return Chunk::Error;
    uint32_t len = rd32(c + 4);
    if (avi.moviEnd != 0 && avi.pos >= avi.moviEnd) avi.moviEnd = 0;

    if (avi.moviEnd == 0) {
      // Between movi lists: look for the next one (inside a RIFF AVIX), skip everything else.
      if (memcmp(c, "RIFF", 4) == 0) {
        avi.pos += 12;
        continue;
      }
      if (memcmp(c, "LIST", 4) == 0) {
        if (!readAt(avi.pos + 8, c + 8, 4)) return Chunk::Error;
        if (memcmp(c + 8, "movi", 4) == 0) {
          avi.moviEnd = avi.pos + 8 + len;
          avi.pos += 12;
          continue;
        }
      }
      avi.pos += 8 + padded(len);
      continue;
    }

    if (memcmp(c, "LIST", 4) == 0) {  // 'rec ' groups: read their contents in order
      avi.pos += 12;
      continue;
    }
    bool video = c[2] == 'd' && (c[3] == 'c' || c[3] == 'b');
    uint64_t chunkPos = avi.pos;
    avi.pos += 8 + padded(len);
    if (!video) continue;
    if (len == 0) return Chunk::Repeat;  // ffmpeg writes empty chunks for repeated frames
    if (len > inBufSize) continue;       // larger than VIDEO_MAX_FRAME_KB: skip it
    if (!readAt(chunkPos + 8, inBuf, len)) return Chunk::Error;
    // Read by the CPU (cached), decoded by DMA from PSRAM: write it back first, so the
    // decoder never sees bytes of an earlier frame.
    esp_cache_msync(inBuf, len, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
    size = len;
    return Chunk::Frame;
  }
}

// ---- H.264 test ---------------------------------------------------------------------
// Reads more of the stream into h264Buf: moves the unread bytes to the front first. At most
// VIDEO_H264_READ_KB per call, so one read never holds the task up for long.
bool h264Fill() {
  if (h264Eof) return true;
  if (h264Rd > 0) {
    memmove(h264Buf, h264Buf + h264Rd, h264Wr - h264Rd);
    h264BufPos += h264Rd;
    h264Wr -= h264Rd;
    h264Rd = 0;
  }
  uint64_t pos = h264BufPos + h264Wr;
  if (pos >= fileSize) {
    h264Eof = true;
    return true;
  }
  size_t want = h264BufSize - h264Wr;
  if (want > VIDEO_H264_READ_KB * 1024) want = VIDEO_H264_READ_KB * 1024;
  if (want > fileSize - pos) want = static_cast<size_t>(fileSize - pos);
  if (want == 0) return true;  // buffer full
  int64_t start = esp_timer_get_time();
  if (!readAt(pos, h264Buf + h264Wr, want)) return false;
  stats.bytesRead += want;
  stats.readUs += static_cast<uint32_t>(esp_timer_get_time() - start);
  h264Wr += want;
  if (pos + want >= fileSize) h264Eof = true;
  return true;
}

// The next NAL unit, h264Buf[h264Rd .. end): up to the next start code, reading more of
// the file as needed (a NAL unit is only passed on whole).
Chunk h264NextNal(size_t &end) {
  for (;;) {
    if (h264Rd >= h264Wr && h264Eof) return Chunk::End;
    size_t sc = h264::findStartCode(h264Buf, h264Rd + 3, h264Wr);
    if (sc < h264Wr) {
      end = (sc > h264Rd && h264Buf[sc - 1] == 0) ? sc - 1 : sc;  // 4-byte start code
      return Chunk::Frame;
    }
    if (h264Eof) {
      end = h264Wr;
      return Chunk::Frame;
    }
    size_t had = h264Wr - h264Rd;
    if (!h264Fill()) return Chunk::Error;
    if (h264Wr - h264Rd == had && !h264Eof) {
      snprintf(problem, sizeof(problem), "%s: a frame is over %u KB (VIDEO_H264_BUFFER_KB)",
               currentName, static_cast<unsigned>(VIDEO_H264_BUFFER_KB));
      return Chunk::Bad;
    }
  }
}

void h264FreeDecoder() {
  if (convertIdle != nullptr) {  // the converter may still be reading the last picture
    xSemaphoreTake(convertIdle, portMAX_DELAY);
    xSemaphoreGive(convertIdle);
  }
  if (h264Dec != nullptr) {
    h264bsdShutdown(h264Dec);
    h264bsdFree(h264Dec);
    h264Dec = nullptr;
  }
}

// Called by the DMA driver (interrupt) when a strip has been copied out.
IRAM_ATTR bool stripCopied(async_memcpy_handle_t, async_memcpy_event_t *, void *) {
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(stripFree, &woken);
  return woken == pdTRUE;
}

// I420 picture -> packed YUV420 in `dst` (a frame buffer), ready for the PPA.
void h264Shuffle(const uint8_t *pic, uint8_t *dst, const H264Geometry &g) {
  const int w = g.picW, h = g.picH;
  const size_t stride = g.stride();
  const size_t stripBytes = stride * H264_STRIP_ROWS;
  const uint8_t *py = pic;
  const uint8_t *pu = py + static_cast<size_t>(w) * h;
  const uint8_t *pv = pu + static_cast<size_t>(w) * h / 4;
  int row = 0;
  if (stripDma != nullptr && stripBytes % H264_DMA_ALIGN == 0 && h % H264_STRIP_ROWS == 0) {
    // The DMA writes dst from now on: drop any cached copy of it first, so no old dirty
    // cache line can later land on top of the new picture.
    esp_cache_msync(dst, (g.bytes() + H264_DMA_ALIGN - 1) & ~(H264_DMA_ALIGN - 1),
                    ESP_CACHE_MSYNC_FLAG_DIR_M2C);
    for (int s = 0; row < h; row += H264_STRIP_ROWS, s ^= 1) {
      xSemaphoreTake(stripFree, portMAX_DELAY);  // strip s is free (copies finish in order)
      h264::i420ToPackedYuv420(py + static_cast<size_t>(row) * w, pu + static_cast<size_t>(row / 2) * (w / 2),
                               pv + static_cast<size_t>(row / 2) * (w / 2), w, H264_STRIP_ROWS, w, w / 2,
                               strips[s], static_cast<int>(stride));
      esp_cache_msync(strips[s], stripBytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
      if (esp_async_memcpy(stripDma, dst + static_cast<size_t>(row) * stride, strips[s], stripBytes,
                           stripCopied, nullptr) != ESP_OK) {
        xSemaphoreGive(stripFree);
        Serial.println("Video: strip DMA failed - the CPU writes H.264 frames from now on.");
        stripDma = nullptr;  // the rest of this picture, and every later one, by the CPU
        break;
      }
    }
    // Wait for both strips' copies (also before a CPU write of the rest below).
    xSemaphoreTake(stripFree, portMAX_DELAY);
    xSemaphoreTake(stripFree, portMAX_DELAY);
    xSemaphoreGive(stripFree);
    xSemaphoreGive(stripFree);
  }
  if (row < h) {
    uint8_t *out = dst + static_cast<size_t>(row) * stride;
    h264::i420ToPackedYuv420(py + static_cast<size_t>(row) * w, pu + static_cast<size_t>(row / 2) * (w / 2),
                             pv + static_cast<size_t>(row / 2) * (w / 2), w, h - row, w, w / 2, out,
                             static_cast<int>(stride));
    // Written by the CPU, read by the PPA (DMA), possibly from the other core.
    esp_cache_msync(out, static_cast<size_t>(h - row) * stride,
                    ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
  }
}

// Reshuffles a picture into its frame buffer and queues it to be shown.
void h264Convert(const ConvertJob &job) {
  int64_t start = esp_timer_get_time();
  h264Shuffle(job.pic, reinterpret_cast<uint8_t *>(frames[job.index]), job.geo);
  stats.convertUs += static_cast<uint32_t>(esp_timer_get_time() - start);
  ReadyFrame ready = {job.index, job.dueUs, job.generation, true, job.geo};
  xQueueSend(readyQ, &ready, portMAX_DELAY);  // room for every buffer
}

void converterTask(void *) {
  ConvertJob job;
  for (;;) {
    if (xQueueReceive(convertQ, &job, portMAX_DELAY) != pdTRUE) continue;
    h264Convert(job);
    xSemaphoreGive(convertIdle);
  }
}

// First H.264 file: the converter task and the strip DMA (each optional, see above).
void h264SetUpConversion() {
  static bool done = false;
  if (done) return;
  done = true;
  if (VIDEO_H264_SHUFFLE_DMA) {
    async_memcpy_config_t cfg = {};
    cfg.backlog = 2;
    cfg.dma_burst_size = 64;
    stripFree = xSemaphoreCreateCounting(2, 2);
    for (int i = 0; i < 2; i++) {
      strips[i] = static_cast<uint8_t *>(heap_caps_aligned_calloc(
          H264_DMA_ALIGN, 1, H264_STRIP_MAX_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT));
    }
    if (stripFree == nullptr || strips[0] == nullptr || strips[1] == nullptr ||
        esp_async_memcpy_install_gdma_axi(&cfg, &stripDma) != ESP_OK) {  // AXI: reaches PSRAM
      Serial.println("Video: strip DMA unavailable - the CPU writes H.264 frames.");
      stripDma = nullptr;
    }
  }
  if (VIDEO_H264_PARALLEL_CONVERT) {
    convertQ = xQueueCreate(1, sizeof(ConvertJob));
    convertIdle = xSemaphoreCreateBinary();
    if (convertQ == nullptr || convertIdle == nullptr ||
        xTaskCreatePinnedToCore(converterTask, "h264conv", 4096, nullptr,
                                VIDEO_H264_CONVERT_PRIORITY, nullptr, 1) != pdPASS) {
      Serial.println("Video: no converter task - H.264 frames are reshuffled between decodes.");
      convertQ = nullptr;
      convertIdle = nullptr;
    } else {
      xSemaphoreGive(convertIdle);
    }
  }
  if (VIDEO_H264_STATS_LOG) Serial.printf("Video: H.264 reshuffle %s, %s.\n",
                convertQ != nullptr ? "on core 1 alongside decoding" : "between decodes",
                stripDma != nullptr ? "via internal RAM and DMA" : "by the CPU");
}

// How a stream fits the 960x400 screen: scaled up evenly by a multiple of 1/16 (the PPA's
// step) so that its displayed width fills the screen, with the middle rows that then fill
// the height. 960 x 400, 768 x 320 (1.25), 480 x 200 (2) and 384 x 160 (2.5) fit exactly.
bool h264FitScreen(const h264::SpsInfo &sps, H264Geometry &g) {
  if (!sps.frameMbsOnly || sps.width == 0 || sps.width > SCREEN_WIDTH || (sps.codedWidth & 7)) return false;
  uint32_t k = (SCREEN_WIDTH * 16u + sps.width / 2) / sps.width;  // scale x 16
  if (k < 16 || k > 255 || k * sps.width != SCREEN_WIDTH * 16u) return false;
  uint32_t bh = SCREEN_HEIGHT * 16u / k;
  if (bh * k != SCREEN_HEIGHT * 16u || (bh & 1) || bh > sps.height) return false;
  g = H264Geometry();
  g.picW = sps.codedWidth;
  g.picH = sps.codedHeight;
  g.blockW = sps.width;
  g.blockH = static_cast<uint16_t>(bh);
  g.blockX = sps.cropLeft;
  g.blockY = static_cast<uint16_t>(sps.cropTop + (((sps.height - bh) / 2) & ~1u));
  g.scale16 = static_cast<uint8_t>(k);
  g.fullRange = sps.fullRange;
  return true;
}

// Opens the current file as H.264: from its start with a new decoder (checking the SPS
// first), or, after a pause, where it stopped with the same decoder. Sets `problem`.
bool h264Open() {
  h264Rd = h264Wr = 0;
  h264Eof = false;
  if (h264Buf == nullptr) {
    h264BufSize = VIDEO_H264_BUFFER_KB * 1024;
    h264Buf = static_cast<uint8_t *>(heap_caps_malloc(h264BufSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (h264Buf == nullptr) {
      snprintf(problem, sizeof(problem), "No memory for the H.264 stream buffer");
      return false;
    }
  }
  h264SetUpConversion();
  if (avi.pos != 0 && h264Dec != nullptr) {  // resume after a pause: same decoder, same place
    h264BufPos = avi.pos;
    return true;
  }
  avi = AviPos();
  h264BufPos = 0;
  if (resumeSeconds > 0) {
    Serial.printf("Video: %s is H.264 - no seeking (test), playing from the start.\n", currentName);
    resumeSeconds = 0;
  }
  h264FreeDecoder();
  h264Width = h264Height = 0;
  // Find and check the SPS (the first NAL units, within the first read).
  if (!h264Fill()) {
    snprintf(problem, sizeof(problem), "Read error in %s", currentName);
    return false;
  }
  h264::SpsInfo sps;
  bool found = false;
  for (size_t p = h264::nalPayload(h264Buf, 0, h264Wr); p < h264Wr;
       p = h264::nalPayload(h264Buf, p, h264Wr)) {
    if ((h264Buf[p] & 0x1F) == h264::NAL_SPS) {
      size_t end = h264::findStartCode(h264Buf, p, h264Wr);
      found = h264::parseSps(h264Buf + p, end - p, sps);
      break;
    }
  }
  if (VIDEO_H264_STATS_LOG) Serial.printf("Video: %s - %u bytes read, first bytes %02x %02x %02x %02x %02x.\n", currentName,
                static_cast<unsigned>(h264Wr), h264Wr > 0 ? h264Buf[0] : 0, h264Wr > 1 ? h264Buf[1] : 0,
                h264Wr > 2 ? h264Buf[2] : 0, h264Wr > 3 ? h264Buf[3] : 0, h264Wr > 4 ? h264Buf[4] : 0);
  if (!found) {
    snprintf(problem, sizeof(problem), "%s: no H.264 stream header (SPS)", currentName);
    return false;
  }
  if (VIDEO_H264_STATS_LOG) Serial.printf("Video: SPS profile %u (constraints 0x%02x) level %u, %ux%u%s, %.3f fps, %s range.\n",
                sps.profile, sps.constraints, sps.level, sps.width, sps.height,
                sps.frameMbsOnly ? "" : " interlaced", static_cast<double>(sps.fps),
                sps.fullRange ? "full" : "video");
  if (sps.profile != 66) {
    snprintf(problem, sizeof(problem), "%s is H.264 profile %u - needs Baseline (make video H264=1)",
             currentName, sps.profile);
    return false;
  }
  if (!h264FitScreen(sps, h264Geo)) {
    snprintf(problem, sizeof(problem), "%s is %ux%u%s - needs 960x400, 768x320 or 480x200",
             currentName, sps.width, sps.height, sps.frameMbsOnly ? "" : " interlaced");
    return false;
  }
  h264GeoChecked = false;
  float fps = sps.fps > 1.0f && sps.fps <= 120.0f ? sps.fps : VIDEO_H264_DEFAULT_FPS;
  avi.usPerFrame = static_cast<uint32_t>(1e6f / fps + 0.5f);
  avi.sizeChecked = true;
  h264Geo.fullRange = sps.fullRange;

  h264bsd_cfg_t cfg = H264BSD_CFG_DEFAULT();
  cfg.dualTaskEnable = VIDEO_H264_DUAL_TASK ? 1 : 0;
  cfg.dualTaskCore = 1;
  cfg.dualTaskPriority = VIDEO_H264_DUAL_TASK_PRIORITY;
  h264Dec = h264bsdAlloc(&cfg);
  if (h264Dec == nullptr) {
    snprintf(problem, sizeof(problem), "No memory for the H.264 decoder");
    return false;
  }
  static bool versionShown = false;
  if (!versionShown) {
    versionShown = true;
    if (VIDEO_H264_STATS_LOG) Serial.printf("Video: H.264 test decoder tinyh264 %s%s.\n", esp_tinyh264_get_version(),
                  VIDEO_H264_DUAL_TASK ? ", dual task (second task on core 1)" : "");
  }
  if (VIDEO_H264_STATS_LOG) Serial.printf("Video: %s - H.264 level %u.%u, %ux%u scaled x%.4g, %.3f fps%s, %s range.\n",
                currentName, sps.level / 10, sps.level % 10, sps.width, sps.height,
                h264Geo.scale16 / 16.0, static_cast<double>(fps),
                sps.fps > 1.0f ? "" : " (not in the stream - VIDEO_H264_DEFAULT_FPS)",
                sps.fullRange ? "full" : "video");
  return true;
}

// Decodes NAL units until a picture is complete. `pic` is the decoder's I420 picture
// (valid until the next decode).
Chunk h264DecodePicture(uint8_t *&pic) {
  for (;;) {
    size_t end = 0;
    Chunk c = h264NextNal(end);
    if (c != Chunk::Frame) return c;
    u32 len = static_cast<u32>(end - h264Rd);
    u32 left = len;
    u8 *picture = nullptr;
    size_t hdr = h264::nalPayload(h264Buf, h264Rd, end);
    uint8_t nalHeader = hdr < end ? h264Buf[hdr] : 0;
    int64_t start = esp_timer_get_time();
    u32 ret = h264bsdDecode(h264Dec, h264Buf + h264Rd, &left, &picture, &h264Width, &h264Height);
    stats.decodeUs += static_cast<uint32_t>(esp_timer_get_time() - start);
    size_t used = len - left;
    // A finished picture may be reported before the NAL unit that ended it is taken: then
    // it is passed again next time. Anything else that takes nothing is skipped, so a
    // damaged unit can't stop playback.
    if (used == 0 && ret != H264BSD_PIC_RDY) used = len;
    uint8_t nalType = nalHeader & 0x1F;
    if (used > 0 && (nalType == h264::NAL_SLICE || nalType == h264::NAL_IDR)) {
      h264LastRef = (nalHeader & 0x60) != 0;
    }
    h264Rd += used;
    avi.pos = h264BufPos + h264Rd;
    switch (ret) {
      case H264BSD_PIC_RDY:
        if (picture == nullptr) break;
        if (!h264GeoChecked) {
          // The decoder hands out the whole decoded picture (whole macroblocks); should it
          // ever give just the displayed part, the block moves to its top-left.
          h264GeoChecked = true;
          if (h264Width != h264Geo.picW || h264Height != h264Geo.picH) {
            if (h264Width < static_cast<u32>(h264Geo.blockW) || h264Height < static_cast<u32>(h264Geo.blockH) ||
                (h264Width & 7) || (h264Height & 1)) {
              snprintf(problem, sizeof(problem), "%s decodes as %lux%lu - not as its header says",
                       currentName, static_cast<unsigned long>(h264Width),
                       static_cast<unsigned long>(h264Height));
              return Chunk::Bad;
            }
            h264Geo.picW = static_cast<uint16_t>(h264Width);
            h264Geo.picH = static_cast<uint16_t>(h264Height);
            h264Geo.blockX = 0;
            h264Geo.blockY = static_cast<uint16_t>(((h264Height - h264Geo.blockH) / 2) & ~1u);
          }
        }
        if (h264Width != h264Geo.picW || h264Height != h264Geo.picH) {
          snprintf(problem, sizeof(problem), "%s changes size mid-stream", currentName);
          return Chunk::Bad;
        }
        pic = picture;
        return Chunk::Frame;
      case H264BSD_ERROR:
      case H264BSD_PARAM_SET_ERROR:
        stats.decodeErrors = stats.decodeErrors + 1;
        break;
      case H264BSD_MEMALLOC_ERROR:
        snprintf(problem, sizeof(problem), "Out of memory decoding %s", currentName);
        return Chunk::Bad;
      default:
        break;
    }
  }
}

// ---- Filling the side bars (VIDEO_FILL_SIDE_BARS) -------------------------------------
// The bar on each side is constant for a file (make video pads it), but a single frame's
// measurement isn't: a dark edge in the picture reads wider, and JPEG ringing or a damaged
// frame can read narrower. Using the smallest width ever seen let one odd frame narrow the
// bar for good - the fill then copied a pixel from inside the black bar and the bar came
// back black. Instead every frame votes: the bar is the width measured most often so far
// (a histogram per side), so the occasional odd frame can't move it, and it corrects
// itself if it ever does. Rows with nothing but black near the edge don't vote.
constexpr uint16_t BAR_HALF = SCREEN_WIDTH / 2;
uint32_t barVotes[2][BAR_HALF];  // [side][width]: frames that measured that width
uint16_t barWidth[2] = {0, 0};   // current most-voted width per side (0 = none yet)
uint16_t barLogged[2] = {0, 0};  // last width written to the serial log

void resetSideBars() {
  memset(barVotes, 0, sizeof(barVotes));
  barWidth[0] = barWidth[1] = 0;
  barLogged[0] = barLogged[1] = 0;
}

// Near black in RGB565 (each channel below about 1/12 of full): padding plus JPEG noise.
inline bool nearBlack(uint16_t p) {
  return (p >> 11) <= 2 && ((p >> 5) & 0x3F) <= 5 && (p & 0x1F) <= 2;
}

void voteBar(int side, uint16_t width) {
  if (width >= BAR_HALF - VIDEO_FILL_INSET_PX) return;  // all black: no information
  uint32_t votes = ++barVotes[side][width];
  if (barWidth[side] == 0 || (width != barWidth[side] && votes > barVotes[side][barWidth[side]])) {
    barWidth[side] = width;
  }
}

// Measures the bars in a decoded frame (every 4th row), votes, and if both sides have a
// bar of at least VIDEO_FILL_MIN_BAR_PX fills them with each row's edge pixel. Task side;
// the caller keeps the cache in step. The rows the overlays use - the file name at the
// top, the remaining time and progress line at the bottom - are not measured,
// so an overlay can never be taken for picture.
constexpr int16_t BAR_MEASURE_FIRST_ROW = 32;
constexpr int16_t BAR_MEASURE_LAST_ROW = SCREEN_HEIGHT - 36;
void fillSideBars(uint16_t *frame) {
  uint16_t left = BAR_HALF, right = BAR_HALF;
  for (int16_t y = BAR_MEASURE_FIRST_ROW; y < BAR_MEASURE_LAST_ROW && (left > 0 || right > 0);
       y += 4) {
    const uint16_t *row = frame + y * SCREEN_WIDTH;
    uint16_t l = 0, r = 0;
    while (l < left && nearBlack(row[l])) l++;
    while (r < right && nearBlack(row[SCREEN_WIDTH - 1 - r])) r++;
    if (l < left) left = l;
    if (r < right) right = r;
  }
  voteBar(0, left);
  voteBar(1, right);
  for (int side = 0; side < 2; side++) {
    int diff = static_cast<int>(barWidth[side]) - static_cast<int>(barLogged[side]);
    if (diff > 2 || diff < -2) {
      // A bar that changes by more than a couple of pixels mid-film is worth seeing.
      uint32_t secs = static_cast<uint32_t>(static_cast<uint64_t>(avi.frameNo) * avi.usPerFrame / 1000000);
      Serial.printf("Video: %s bar %u px (frame %lu, %lu:%02lu).\n", side == 0 ? "left" : "right",
                    static_cast<unsigned>(barWidth[side]), static_cast<unsigned long>(avi.frameNo),
                    static_cast<unsigned long>(secs / 60), static_cast<unsigned long>(secs % 60));
      barLogged[side] = barWidth[side];
    }
  }
  if (barWidth[0] < VIDEO_FILL_MIN_BAR_PX || barWidth[1] < VIDEO_FILL_MIN_BAR_PX) return;
  const uint16_t fillL = barWidth[0] + VIDEO_FILL_INSET_PX;
  const uint16_t fillR = barWidth[1] + VIDEO_FILL_INSET_PX;
  for (int16_t y = 0; y < SCREEN_HEIGHT; y++) {
    uint16_t *row = frame + y * SCREEN_WIDTH;
    const uint16_t pl = row[fillL];
    const uint16_t pr = row[SCREEN_WIDTH - 1 - fillR];
    for (uint16_t x = 0; x < fillL; x++) row[x] = pl;
    for (uint16_t x = SCREEN_WIDTH - fillR; x < SCREEN_WIDTH; x++) row[x] = pr;
  }
}

// A file name (UTF-8) as the display's ASCII font can show it: emoji and the invisible
// characters that join or style them are left out, any other non-ASCII character
// (accented letters, other scripts) becomes '?'.
void nameForDisplay(const char *in, char *out, size_t outSize) {
  size_t n = 0;
  bool dropped = false;  // emoji left out just before: keep the words apart
  const uint8_t *p = reinterpret_cast<const uint8_t *>(in);
  while (*p != 0 && n + 1 < outSize) {
    uint8_t c = *p;
    if (c < 0x80) {
      if (c >= 0x20) {
        if (dropped && c != ' ' && n > 0 && out[n - 1] != ' ' && n + 2 < outSize) out[n++] = ' ';
        out[n++] = static_cast<char>(c);
      }
      dropped = false;
      p++;
      continue;
    }
    int len = (c >= 0xF0) ? 4 : (c >= 0xE0) ? 3 : (c >= 0xC0) ? 2 : 1;
    uint32_t cp = len == 4 ? (c & 0x07) : len == 3 ? (c & 0x0F) : (c & 0x1F);
    for (int i = 1; i < len; i++) {
      if ((p[i] & 0xC0) != 0x80) {  // broken sequence: take just the first byte
        len = 1;
        break;
      }
      cp = (cp << 6) | (p[i] & 0x3F);
    }
    bool emoji = len == 4 ||                       // emoji, flags (regional indicators)
                 (cp >= 0x2190 && cp <= 0x2BFF) ||  // arrows, symbols, dingbats
                 cp == 0x200D || cp == 0x20E3 ||    // zero-width joiner, keycap
                 (cp >= 0xFE00 && cp <= 0xFE0F);    // variation selectors
    if (emoji) {
      dropped = true;
    } else {
      out[n++] = '?';
      dropped = false;
    }
    p += len;
  }
  out[n] = 0;
}

// Opens files[fileIndex] at its saved position. Sets state on failure.
bool openCurrent() {
  if (!logger->cardPresent()) {
    state = State::NoCard;
    return false;
  }
  if (!gateHeld) {
    if (!logger->lockCardShared(0)) {  // the USB drive (or a remount) has the card
      state = State::CardBusy;
      return false;
    }
    gateHeld = true;
  }
  if (resumeLoadPending) {  // after power-on or a card change: where the card says
    resumeLoadPending = false;
    avi = AviPos();
    loadResume();
  }
  if (avi.pos == 0) scanFiles();  // fresh start of a file: pick up added/removed files
  if (files.empty()) {
    snprintf(problem, sizeof(problem), "Copy 960x400 MJPEG .avi (or H.264 .h264) files to %s", VIDEO_DIR);
    state = State::NoFiles;
    closeFile();
    return false;
  }
  snprintf(currentName, sizeof(currentName), "%s", files[fileIndex].c_str());
  nameForDisplay(currentName, shownName, sizeof(shownName));
  String path = String(VIDEO_DIR) + "/" + files[fileIndex];
  if (!openVideoFile(path)) {
    snprintf(problem, sizeof(problem), "Could not open %s", currentName);
    Serial.printf("Video: can't play - %s\n", problem);
    state = State::BadFile;
    closeFile();
    return false;
  }
  fileSize = f_size(&fil);
  resetSideBars();  // measure the bars afresh at every open (also after a page change)
  // From the full name: currentName is cut to fit its buffer, which can lose the extension.
  h264File = isH264Name(files[fileIndex].c_str());
  if (h264File) {
    if (!h264Open()) {
      Serial.printf("Video: can't play - %s\n", problem);
      state = State::BadFile;
      closeFile();
      resumeSeconds = 0;
      return false;
    }
  } else if (avi.pos == 0) {
    h264FreeDecoder();  // an H.264 file played before: give its memory back
    avi = AviPos();
    if (!parseHeader()) {
      Serial.printf("Video: can't play - %s\n", problem);
      state = State::BadFile;
      closeFile();
      resumeSeconds = 0;
      return false;
    }
    if (resumeSeconds > 0) {
      uint32_t target = static_cast<uint32_t>(static_cast<uint64_t>(resumeSeconds) * 1000000 / avi.usPerFrame);
      if (avi.totalFrames != 0 && target >= avi.totalFrames) target = 0;
      if (!seekToFrame(target)) {
        Serial.printf("Video: %s has no usable index - playing from the start.\n", currentName);
      }
      resumeSeconds = 0;
    }
  }
  fileNumber = static_cast<uint16_t>(fileIndex + 1);
  // Restart the clock from the resume point, with a little time to buffer.
  startUs = esp_timer_get_time() + 150000 - static_cast<int64_t>(avi.frameNo) * avi.usPerFrame;
  nameShownUntilMs = millis() + VIDEO_NAME_SHOW_MS;
  state = State::Starting;
  saveResume();  // which file is playing now
  Serial.printf("Video: %s %s (%u of %u, %.1f fps%s).\n", avi.frameNo ? "resuming" : "playing",
                currentName, fileNumber, fileCount, 1e6f / static_cast<float>(avi.usPerFrame),
                h264File ? ", H.264 test" : "");
  return true;
}

void advanceToNextFile() {
  closeFile();
  avi = AviPos();
  if (!files.empty()) fileIndex = (fileIndex + 1) % static_cast<int>(files.size());
}

void videoTask(void *) {
  uint32_t taskGeneration = generation;
  for (;;) {
    if (cardChangedFlag) {
      // Inserted or back from the USB host: forget the old position and file list, and
      // take the resume point from the card.
      cardChangedFlag = false;
      closeFile();
      avi = AviPos();
      files.clear();
      resumeLoadPending = true;
    }
    // A computer waiting for the card (USB drive) takes priority over playback.
    bool want = pageShown && allowed && !logger->usbWaiting();
    if (!want) {
      if (fileOpen) saveResume();  // paused or page left: remember exactly where
      closeFile();
      if (pageShown && !allowed) {
        state = State::Moving;
      } else if (pageShown && logger->usbWaiting()) {
        state = State::CardBusy;
      }
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200));
      continue;
    }
    if (nextRequested) {
      nextRequested = false;
      if (files.empty()) scanFiles();
      advanceToNextFile();
    }
    if (!fileOpen) {
      if (state == State::BadFile) {
        // Stay on the message until the user presses for the next file or leaves the page.
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
        continue;
      }
      if (!openCurrent()) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
        continue;
      }
      taskGeneration = generation;
    }
    if (taskGeneration != generation) {
      // Restarted (resume / next): re-time from the current frame.
      taskGeneration = generation;
      startUs = esp_timer_get_time() + 150000 - static_cast<int64_t>(avi.frameNo) * avi.usPerFrame;
    }

    if (millis() - lastResumeSaveMs >= VIDEO_RESUME_SAVE_MS) saveResume();

    if ((VIDEO_DEBUG_LOG || (h264File && VIDEO_H264_STATS_LOG)) &&
        static_cast<int32_t>(millis() - statsDueMs) >= 0) {
      if (statsDueMs != 0) {
        int64_t behindUs = esp_timer_get_time() - (startUs + static_cast<int64_t>(avi.frameNo) * avi.usPerFrame);
        uint32_t secs = static_cast<uint32_t>(static_cast<uint64_t>(avi.frameNo) * avi.usPerFrame / 1000000);
        Serial.printf("Video stats (5 s%s) at %lu:%02lu: decoded %lu, shown %lu, slowed %lu times (%lu ms), "
                      "repeats %lu, decode errors %lu, dropped (behind %lu, stale %lu); read "
                      "%.2f MB at %.2f MB/s, decode %.1f ms/frame, reshuffle %.1f ms/frame%s, PPA %.1f ms/frame "
                      "(%.1f fps possible); behind %ld ms; main calls %lu, longest gap %lu ms, last lag %ld ms; "
                      "free %u ready %u.\n",
                      h264File ? ", H.264" : "",
                      static_cast<unsigned long>(secs / 60), static_cast<unsigned long>(secs % 60),
                      static_cast<unsigned long>(stats.decoded), static_cast<unsigned long>(stats.shown),
                      static_cast<unsigned long>(stats.retimed), static_cast<unsigned long>(stats.retimedMs),
                      static_cast<unsigned long>(stats.repeats),
                      static_cast<unsigned long>(stats.decodeErrors),
                      static_cast<unsigned long>(stats.droppedBehind), static_cast<unsigned long>(stats.droppedStale),
                      stats.bytesRead / 1048576.0f,
                      stats.readUs ? stats.bytesRead / 1.048576f / stats.readUs : 0.0f,
                      stats.decoded ? stats.decodeUs / 1000.0f / stats.decoded : 0.0f,
                      stats.decoded ? stats.convertUs / 1000.0f / stats.decoded : 0.0f,
                      convertQ != nullptr ? " (core 1)" : "",
                      stats.decoded ? stats.ppaUs / 1000.0f / stats.decoded : 0.0f,
                      // The slowest step decides: with the converter on core 1 it runs
                      // alongside decoding, otherwise after it.
                      [] {
                        float task = static_cast<float>(stats.decodeUs) + stats.readUs;
                        float path = convertQ != nullptr ? std::max(task, static_cast<float>(stats.convertUs))
                                                         : task + stats.convertUs;
                        return path > 0 ? stats.decoded * 1e6f / path : 0.0f;
                      }(),
                      static_cast<long>(behindUs / 1000), static_cast<unsigned long>(stats.showCalls),
                      static_cast<unsigned long>(stats.maxCallGapMs), static_cast<long>(stats.lastShowLagMs),
                      static_cast<unsigned>(uxQueueMessagesWaiting(freeQ)),
                      static_cast<unsigned>(uxQueueMessagesWaiting(readyQ)));
      }
      stats.decoded = 0;
      stats.retimed = 0;
      stats.retimedMs = 0;
      stats.repeats = 0;
      stats.decodeErrors = 0;
      stats.bytesRead = 0;
      stats.readUs = 0;
      stats.decodeUs = 0;
      stats.convertUs = 0;
      stats.ppaUs = 0;
      stats.shown = 0;
      stats.droppedBehind = 0;
      stats.droppedStale = 0;
      stats.showCalls = 0;
      stats.maxCallGapMs = 0;
      statsDueMs = millis() + 5000;
    }

    int index = -1;
    if (xQueueReceive(freeQ, &index, pdMS_TO_TICKS(50)) != pdTRUE) continue;

    // Behind schedule (the card was slow for a moment): move the clock back so this frame
    // is due now, rather than skipping frames to catch up. Skipping costs nearly as much
    // card time as playing, so a file that only just fits the card's speed never caught up
    // and the picture froze. With no sound to keep in step with, running a little slow
    // for a moment is invisible.
    int64_t dueUs = startUs + static_cast<int64_t>(avi.frameNo) * avi.usPerFrame;
    int64_t nowUs = esp_timer_get_time();
    if (nowUs > dueUs + avi.usPerFrame) {
      stats.retimed = stats.retimed + 1;
      stats.retimedMs += static_cast<uint32_t>((nowUs - dueUs) / 1000);
      startUs += nowUs - dueUs;
      dueUs = nowUs;
    }
    uint32_t size = 0;
    uint8_t *pic = nullptr;  // H.264: the decoded I420 picture
    Chunk chunk;
    if (h264File) {
      chunk = h264DecodePicture(pic);  // counts its own read and decode time
    } else {
      int64_t readStart = esp_timer_get_time();
      chunk = nextVideoChunk(size);
      if (chunk == Chunk::Frame) {
        stats.bytesRead += size;
        stats.readUs += static_cast<uint32_t>(esp_timer_get_time() - readStart);
      }
    }
    if (chunk == Chunk::Bad) {
      xQueueSend(freeQ, &index, 0);
      Serial.printf("Video: %s\n", problem);
      closeFile();
      state = State::BadFile;
      continue;
    }
    if (chunk == Chunk::End) {
      xQueueSend(freeQ, &index, 0);
      advanceToNextFile();  // loops through the folder
      continue;
    }
    if (chunk == Chunk::Error) {
      xQueueSend(freeQ, &index, 0);
      snprintf(problem, sizeof(problem), "Read error in %s", currentName);
      Serial.printf("Video: read error in %s - skipping to the next file.\n", currentName);
      advanceToNextFile();
      continue;
    }

    avi.frameNo++;
    if (fileSize > 0) {
      progressPermille = static_cast<uint32_t>(static_cast<uint64_t>(avi.pos) * 1000 / fileSize);
    }
    if (chunk == Chunk::Repeat) {
      // Repeated frame: nothing new to show. Yield a tick so a run of them can't keep
      // core 0 busy (task watchdog).
      stats.repeats = stats.repeats + 1;
      xQueueSend(freeQ, &index, 0);
      vTaskDelay(1);
      continue;
    }

    if (h264File) {
      // The picture goes to the converter (core 1) while the next one is decoded - after
      // the previous reshuffle has finished, and for a non-reference picture also before
      // decoding goes on (see the H.264 notes at the top).
      ConvertJob job = {pic, index, dueUs, taskGeneration, h264Geo};
      if (convertQ != nullptr) {
        xSemaphoreTake(convertIdle, portMAX_DELAY);
        xQueueSend(convertQ, &job, portMAX_DELAY);
        if (!h264LastRef) {
          xSemaphoreTake(convertIdle, portMAX_DELAY);
          xSemaphoreGive(convertIdle);
        }
      } else {
        h264Convert(job);
      }
      stats.decoded = stats.decoded + 1;
      state = State::Playing;
      // Software decoding can keep this task busy without a break when it can't keep up:
      // give the idle task (task watchdog) a tick after each picture.
      vTaskDelay(1);
      continue;
    }
    {  // MJPEG: the hardware JPEG decoder straight into the frame buffer
      if (!avi.sizeChecked) {
        jpeg_decode_picture_info_t info = {};
        if (jpeg_decoder_get_info(inBuf, size, &info) != ESP_OK || info.width != SCREEN_WIDTH ||
            info.height != SCREEN_HEIGHT) {
          snprintf(problem, sizeof(problem), "%s is %lux%lu - needs 960x400", currentName,
                   static_cast<unsigned long>(info.width), static_cast<unsigned long>(info.height));
          Serial.printf("Video: %s\n", problem);
          xQueueSend(freeQ, &index, 0);
          closeFile();
          state = State::BadFile;
          continue;
        }
        avi.sizeChecked = true;
      }

      jpeg_decode_cfg_t cfg = {};
      cfg.output_format = JPEG_DECODE_OUT_FORMAT_RGB565;
      cfg.rgb_order = VIDEO_RGB_ORDER_BGR ? JPEG_DEC_RGB_ELEMENT_ORDER_BGR
                                          : JPEG_DEC_RGB_ELEMENT_ORDER_RGB;
      cfg.conv_std = JPEG_YUV_RGB_CONV_STD_BT601;
      uint32_t written = 0;
      int64_t decodeStart = esp_timer_get_time();
      if (jpeg_decoder_process(decoder, &cfg, inBuf, size, reinterpret_cast<uint8_t *>(frames[index]),
                               FRAME_BYTES, &written) != ESP_OK) {
        stats.decodeErrors = stats.decodeErrors + 1;
        xQueueSend(freeQ, &index, 0);  // a damaged frame: skip it
        continue;
      }
      stats.decodeUs += static_cast<uint32_t>(esp_timer_get_time() - decodeStart);
      stats.decoded = stats.decoded + 1;
    }
    if (VIDEO_FILL_SIDE_BARS) {
      // The decoder wrote the frame by DMA: drop any older cached copy before the CPU reads
      // it, and write the filled bars back before the frame is queued, so no dirty cache
      // line can land on a later decode into this buffer.
      esp_err_t inErr = esp_cache_msync(frames[index], FRAME_BYTES, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
      fillSideBars(frames[index]);
      esp_err_t outErr = esp_cache_msync(frames[index], FRAME_BYTES, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
      static bool cacheReported = false;
      if ((inErr != ESP_OK || outErr != ESP_OK) && !cacheReported) {
        cacheReported = true;  // the CPU may then be reading an older frame's pixels
        Serial.printf("Video: frame cache sync failed (%s / %s) - side bars may be wrong.\n",
                      esp_err_to_name(inErr), esp_err_to_name(outErr));
      }
    }
    ReadyFrame ready = {index, dueUs, taskGeneration, false, H264Geometry()};
    xQueueSend(readyQ, &ready, portMAX_DELAY);  // room for every buffer
    state = State::Playing;
  }
}

// Returns every queued frame to the decoder (pause / resume / next).
void dropReadyFrames() {
  ReadyFrame f;
  while (readyQ != nullptr && xQueueReceive(readyQ, &f, 0) == pdTRUE) {
    xQueueSend(freeQ, &f.index, 0);
  }
}

void restart() {
  generation = generation + 1;
  dropReadyFrames();
  if (task != nullptr) xTaskNotifyGive(task);
}

// Small overlay on a frame about to be shown: file name and number for a few seconds
// after it starts or resumes, the time left in the bottom-right corner, and a thin
// progress line along the bottom edge. Drawn through the display (into the frame, or the
// panel buffer for H.264), so it needs no access to the frame itself.
void drawOverlay() {
  if (!infoShown) return;  // "Overlays" off in the settings
  if (millis() < nameShownUntilMs) {
    // The whole name, wrapped at spaces (or anywhere, for a long word) onto as many lines
    // as it needs, each on its own black strip.
    char text[300];
    snprintf(text, sizeof(text), "%s  (%u/%u)", shownName, fileNumber, fileCount);
    constexpr int CHAR_W = 12, LINE_H = 26;  // text size 2
    constexpr int PER_LINE = (SCREEN_WIDTH - 16) / CHAR_W;
    display->setTextSize(2);
    display->setTextColor(COLOR_AMBER);
    const char *p = text;
    int16_t y = 0;
    while (*p != 0 && y + LINE_H <= SCREEN_HEIGHT / 2) {
      int len = static_cast<int>(strlen(p));
      if (len > PER_LINE) {
        len = PER_LINE;
        for (int i = PER_LINE; i > PER_LINE / 2; i--) {
          if (p[i] == ' ') {
            len = i;
            break;
          }
        }
      }
      char line[PER_LINE + 1];
      memcpy(line, p, len);
      line[len] = 0;
      display->fillRect(0, y, len * CHAR_W + 16, LINE_H, RGB565_BLACK);
      display->setCursor(8, y + 6);
      display->print(line);
      y += LINE_H;
      p += len;
      while (*p == ' ') p++;
    }
  }
  if (VIDEO_SHOW_REMAINING && avi.totalFrames > avi.frameNo) {
    // Time left, bottom right, just above the progress line: "-4:05" or "-1:02:03".
    uint32_t secs = static_cast<uint32_t>(
        static_cast<uint64_t>(avi.totalFrames - avi.frameNo) * avi.usPerFrame / 1000000);
    char text[16];
    if (secs >= 3600) {
      snprintf(text, sizeof(text), "-%lu:%02lu:%02lu", static_cast<unsigned long>(secs / 3600),
               static_cast<unsigned long>(secs / 60 % 60), static_cast<unsigned long>(secs % 60));
    } else {
      snprintf(text, sizeof(text), "-%lu:%02lu", static_cast<unsigned long>(secs / 60),
               static_cast<unsigned long>(secs % 60));
    }
    int16_t w = static_cast<int16_t>(strlen(text) * 12);  // text size 2: 12 px per character
    int16_t x = SCREEN_WIDTH - w - 16;
    int16_t y = SCREEN_HEIGHT - 3 - 26;
    display->setTextSize(2);
    display->setTextColor(COLOR_AMBER);  // no background colour: drawn over the picture
    display->setCursor(x + 8, y + 6);
    display->print(text);
  }
  if (VIDEO_SHOW_PROGRESS) {
    int16_t w = static_cast<int16_t>(static_cast<uint32_t>(SCREEN_WIDTH) * progressPermille / 1000);
    display->fillRect(0, SCREEN_HEIGHT - 3, SCREEN_WIDTH, 3, COLOR_AMBER_DIM);
    display->fillRect(0, SCREEN_HEIGHT - 3, w, 3, COLOR_AMBER);
  }
}
// main.cpp's settings overlay. It paints its own opaque box first, so its text may blend
// with what is under it (pixels just written by the CPU, not a decoder).
void drawExtraOverlay() {
  if (extraOverlay == nullptr) return;
  display->setBlendAnywhere(true);
  extraOverlay(display);
  display->setBlendAnywhere(false);
}
}  // namespace

bool VideoPlayer::begin(SdLogger &sdLogger, PanelDisplay *panel) {
  logger = &sdLogger;
  display = panel;
  state = State::Unavailable;
  if (display == nullptr || !display->ok()) return false;

  jpeg_decode_engine_cfg_t engine = {};
  engine.intr_priority = 0;
  engine.timeout_ms = 100;
  if (jpeg_new_decoder_engine(&engine, &decoder) != ESP_OK) {
    Serial.println("Video: hardware JPEG decoder unavailable - no video page.");
    return false;
  }
  jpeg_decode_memory_alloc_cfg_t inCfg = {JPEG_DEC_ALLOC_INPUT_BUFFER};
  inBuf = static_cast<uint8_t *>(
      jpeg_alloc_decoder_mem(VIDEO_MAX_FRAME_KB * 1024, &inCfg, &inBufSize));
  jpeg_decode_memory_alloc_cfg_t outCfg = {JPEG_DEC_ALLOC_OUTPUT_BUFFER};
  freeQ = xQueueCreate(VIDEO_FRAME_BUFFERS, sizeof(int));
  readyQ = xQueueCreate(VIDEO_FRAME_BUFFERS, sizeof(ReadyFrame));
  bool ok = inBuf != nullptr && freeQ != nullptr && readyQ != nullptr;
  for (int i = 0; i < VIDEO_FRAME_BUFFERS && ok; i++) {
    size_t got = 0;
    frames[i] = static_cast<uint16_t *>(jpeg_alloc_decoder_mem(FRAME_BYTES, &outCfg, &got));
    ok = frames[i] != nullptr && got >= FRAME_BYTES;
    if (ok) xQueueSend(freeQ, &i, 0);
  }
  if (!ok) {
    Serial.println("Video: could not allocate the video buffers - no video page.");
    return false;
  }
  // Core 0 (loop() runs on core 1), below the USB drive writer.
  if (xTaskCreatePinnedToCore(videoTask, "video", 8192, nullptr, 1, &task, 0) != pdPASS) {
    Serial.println("Video: could not start the video task - no video page.");
    return false;
  }
  state = State::Idle;
  return true;
}

void VideoPlayer::enter() {
  if (state == State::Unavailable) return;
  pageShown = true;
  state = State::Starting;  // the task replaces this with the real state within ~0.5 s
  restart();
}

void VideoPlayer::leave() {
  if (state == State::Unavailable) return;
  pageShown = false;
  restart();
  state = State::Idle;
}

void VideoPlayer::cardChanged() {
  if (state == State::Unavailable) return;
  cardChangedFlag = true;
  restart();
}

void VideoPlayer::next() {
  if (state == State::Unavailable) return;
  nextRequested = true;
  state = State::Starting;
  restart();
}

void VideoPlayer::setOverlay(MediaOverlayFn overlay) { extraOverlay = overlay; }

void VideoPlayer::setInfoShown(bool shown) { infoShown = shown; }

void VideoPlayer::setAllowed(bool isAllowed, const char *why) {
  if (!isAllowed) pausedWhy = why;
  if (state == State::Unavailable || isAllowed == allowed) return;
  allowed = isAllowed;
  if (!isAllowed) {
    state = State::Moving;
    Serial.printf("Video: paused - %s.\n", why != nullptr ? why : "car moving");
  } else if (pageShown) {
    state = State::Starting;
  }
  restart();
}

bool VideoPlayer::showFrameIfDue() {
  if (readyQ == nullptr || !pageShown || !allowed) return false;
  uint32_t nowMs = millis();
  if (stats.lastCallMs != 0 && nowMs - stats.lastCallMs > stats.maxCallGapMs) {
    stats.maxCallGapMs = nowMs - stats.lastCallMs;
  }
  stats.lastCallMs = nowMs;
  stats.showCalls = stats.showCalls + 1;
  ReadyFrame f;
  if (xQueuePeek(readyQ, &f, 0) != pdTRUE) return false;
  if (f.generation != generation) {  // from before a pause/next: drop it
    xQueueReceive(readyQ, &f, 0);
    xQueueSend(freeQ, &f.index, 0);
    stats.droppedStale = stats.droppedStale + 1;
    return false;
  }
  int64_t now = esp_timer_get_time();
  if (now < f.dueUs) return false;
  xQueueReceive(readyQ, &f, 0);
  // If the next one is due as well, we're behind: show the newest.
  ReadyFrame g;
  while (xQueuePeek(readyQ, &g, 0) == pdTRUE && g.generation == generation && now >= g.dueUs) {
    xQueueSend(freeQ, &f.index, 0);
    xQueueReceive(readyQ, &f, 0);
    stats.droppedBehind = stats.droppedBehind + 1;
  }
  stats.lastShowLagMs = static_cast<int32_t>((now - f.dueUs) / 1000);
  stats.shown = stats.shown + 1;
  if (f.yuv) {
    // H.264: one PPA pass converts the packed YUV420 and turns it into the panel's frame
    // buffer; the overlays are drawn there.
    int64_t ppaStart = esp_timer_get_time();
    PanelDisplay::YuvFrame yuv = {};
    yuv.data = frames[f.index];
    yuv.picW = f.geo.picW;
    yuv.picH = f.geo.picH;
    yuv.blockX = f.geo.blockX;
    yuv.blockY = f.geo.blockY;
    yuv.blockW = f.geo.blockW;
    yuv.blockH = f.geo.blockH;
    yuv.scale = f.geo.scale16 / 16.0f;
    yuv.fullRange = f.geo.fullRange;
    yuv.rgbSwap = VIDEO_H264_PPA_RGB_SWAP;
    bool direct = display->beginYuvFrame(yuv);
    stats.ppaUs += static_cast<uint32_t>(esp_timer_get_time() - ppaStart);
    if (direct) {
      drawOverlay();
      drawExtraOverlay();
      display->endDirectFrame();
    } else {
      // No PPA: the CPU converts into the display's own back buffer - 1:1 pictures only
      // (a smaller one shows black: scaling is the PPA's job).
      const H264Geometry &g = f.geo;
      if (g.scale16 == 16 && g.blockW == SCREEN_WIDTH && g.blockH == SCREEN_HEIGHT) {
        esp_cache_msync(frames[f.index], (g.bytes() + H264_DMA_ALIGN - 1) & ~(H264_DMA_ALIGN - 1),
                        ESP_CACHE_MSYNC_FLAG_DIR_M2C);
        const uint8_t *src = reinterpret_cast<const uint8_t *>(frames[f.index]) +
                             static_cast<size_t>(g.blockY) * g.stride() + g.blockX / 2 * 3;
        h264::packedYuv420ToRgb565(src, SCREEN_WIDTH, SCREEN_HEIGHT, static_cast<int>(g.stride()),
                                   display->backBuffer(), SCREEN_WIDTH, g.fullRange);
      } else {
        display->fillScreen(RGB565_BLACK);
      }
      drawOverlay();
      drawExtraOverlay();
      display->flush();
    }
    xQueueSend(freeQ, &f.index, 0);
    return true;
  }
  // MJPEG: draw the overlay into the decoded frame and show it, without copying it.
  uint16_t *previous = display->setBackBuffer(frames[f.index]);
  drawOverlay();
  drawExtraOverlay();
  display->flush();
  display->setBackBuffer(previous);
  xQueueSend(freeQ, &f.index, 0);
  return true;
}

bool VideoPlayer::playing() const {
  return pageShown && allowed && state == State::Playing;
}

void VideoPlayer::statusText(char *line1, size_t line1Size, char *line2, size_t line2Size) const {
  const char *a = "";
  const char *b = "";
  State s = (pageShown && !allowed) ? State::Moving : state;
  switch (s) {
    case State::Unavailable: a = "VIDEO UNAVAILABLE"; b = "See the serial log"; break;
    case State::Idle:
    case State::Starting:    a = "LOADING"; b = currentName; break;
    case State::NoCard:      a = "NO SD CARD"; b = "Insert a card with a /videos folder"; break;
    case State::CardBusy:    a = "SD CARD IN USE"; b = "Eject the USB drive on the computer"; break;
    case State::NoFiles:     a = "NO VIDEOS"; b = problem; break;
    case State::BadFile:     a = "CAN'T PLAY THIS FILE"; b = problem; break;
    case State::Moving:      a = "PAUSED"; b = pausedWhy != nullptr ? pausedWhy : "Video plays only while the car is stopped"; break;
    case State::Playing:     a = ""; b = ""; break;
  }
  snprintf(line1, line1Size, "%s", a);
  snprintf(line2, line2Size, "%s", b);
}
