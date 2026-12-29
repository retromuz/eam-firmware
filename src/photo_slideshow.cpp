#include "photo_slideshow.h"

#include <FS.h>
#include <string.h>
#include <strings.h>

#include <algorithm>
#include <vector>

#include "board_config.h"
#include "card_markers.h"
#include "display_panel.h"
#include "driver/jpeg_decode.h"
#include "driver/ppa.h"
#include "esp_cache.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "media_files.h"
#include "sd_logger.h"
#include "ui.h"

namespace {
constexpr const char *PHOTO_DIR = "/photos";
constexpr size_t FRAME_BYTES = static_cast<size_t>(SCREEN_WIDTH) * SCREEN_HEIGHT * sizeof(uint16_t);

enum class State : uint8_t {
  Unavailable,  // begin() failed
  Idle,         // page not shown
  NoCard,
  CardBusy,     // card shared with a computer over USB
  NoPhotos,
  AllFailed,    // there are files, but none could be shown
  Moving,       // paused: car moving
  Loading,      // first photo not ready yet
  Showing,
};

SdLogger *logger = nullptr;
PanelDisplay *display = nullptr;
jpeg_decoder_handle_t decoder = nullptr;
ppa_client_handle_t scaler = nullptr;
uint8_t *fileBuf = nullptr;  // the whole JPEG file (DMA-capable)
size_t fileBufSize = 0;
uint8_t *decodeBuf = nullptr;  // decoded photo at full size, RGB565
size_t decodeBufSize = 0;
uint16_t *frames[2] = {};  // landscape 960x400: one on screen, one being prepared
TaskHandle_t task = nullptr;

// Shared between main.cpp's calls and the task (each field has one writer).
volatile bool pageShown = false;
volatile bool allowed = true;
const char *volatile pausedWhy = nullptr;  // setAllowed(false, why); nullptr = car moving
volatile bool nextRequested = false;
volatile State state = State::Unavailable;
volatile int readyFrame = -1;  // prepared, not yet shown (task writes, main clears)
int shownFrame = -1;           // on screen (main only)
volatile bool redisplay = false;
uint32_t shownAtMs = 0;
// Logging dot (main only). The dot is drawn into the shown photo's own frame buffer, so
// the pixels it covers are kept here and put back when logging stops.
bool logging = false;
MediaOverlayFn extraOverlay = nullptr;  // main.cpp's settings overlay
uint32_t overlayDrawnAtMs = 0;
uint32_t dotDrawnAtMs = 0;
int patchFrame = -1;  // frame whose pixels are in patch (-1: none saved)
uint16_t patch[MEDIA_LOG_DOT_BOX_W * MEDIA_LOG_DOT_BOX_H];
char readyName[96] = "";
char problem[128] = "";
volatile uint16_t fileCount = 0;

// Task-side.
std::vector<String> files;
int fileIndex = 0;
uint32_t lastScanMs = 0;
// Resume point kept on the card ("<file>.photo", card_markers.h).
volatile bool cardChangedFlag = false;  // set by cardChanged(); the task reloads
bool resumeLoadPending = true;          // read the card's marker at the next listing

bool isPhotoName(const char *name) {
  const char *dot = strrchr(name, '.');
  return dot != nullptr && name[0] != '.' &&
         (strcasecmp(dot, ".jpg") == 0 || strcasecmp(dot, ".jpeg") == 0);
}

void scanFiles() {
  listMediaFiles(logger->cardFs(), PHOTO_DIR, isPhotoName, files);  // subfolders included
  fileCount = static_cast<uint16_t>(files.size());
  if (fileIndex >= static_cast<int>(files.size())) fileIndex = 0;
  lastScanMs = millis();
}

uint32_t alignUp(uint32_t v, uint32_t a) { return (v + a - 1) / a * a; }

// Fits the decoded w x h photo (rows `stride` pixels apart) into `out`, centred on black.
void fitInto(uint16_t *out, uint32_t w, uint32_t h, uint32_t stride, uint32_t rows) {
  // Black background. The frame is in cached PSRAM and the PPA writes the photo into it by
  // DMA: the cleared lines must be written back to PSRAM first. Otherwise they sit dirty in
  // the cache - the PPA driver then discards them, leaving the previous photo in the black
  // borders, or they get written back later on top of the new photo as stray specks.
  memset(out, 0, FRAME_BYTES);
  esp_cache_msync(out, FRAME_BYTES, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
  float s = std::min(static_cast<float>(SCREEN_WIDTH) / w, static_cast<float>(SCREEN_HEIGHT) / h);
  // The PPA scales in steps of 1/16; round down so the result always fits.
  float q = static_cast<float>(static_cast<int>(s * 16.0f)) / 16.0f;
  if (PHOTO_SCALE_WITH_PPA && scaler != nullptr && q >= 1.0f / 16.0f && q < 16.0f) {
    uint32_t outW = static_cast<uint32_t>(w * q);
    uint32_t outH = static_cast<uint32_t>(h * q);
    ppa_srm_oper_config_t op = {};
    op.in.buffer = decodeBuf;
    op.in.pic_w = stride;
    op.in.pic_h = rows;
    op.in.block_w = w;
    op.in.block_h = h;
    op.in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    op.out.buffer = out;
    op.out.buffer_size = FRAME_BYTES;
    op.out.pic_w = SCREEN_WIDTH;
    op.out.pic_h = SCREEN_HEIGHT;
    op.out.block_offset_x = (SCREEN_WIDTH - outW) / 2;
    op.out.block_offset_y = (SCREEN_HEIGHT - outH) / 2;
    op.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    op.rotation_angle = PPA_SRM_ROTATION_ANGLE_0;
    op.scale_x = q;
    op.scale_y = q;
    op.mode = PPA_TRANS_MODE_BLOCKING;
    if (ppa_do_scale_rotate_mirror(scaler, &op) == ESP_OK) return;
    Serial.println("Photos: PPA scaling failed - scaling with the CPU instead.");
  }
  // CPU fallback: nearest neighbour. The decoder wrote decodeBuf by DMA - drop any stale
  // cached copy before the CPU reads it.
  esp_cache_msync(decodeBuf, decodeBufSize, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
  uint32_t outW = std::min<uint32_t>(SCREEN_WIDTH, static_cast<uint32_t>(w * s));
  uint32_t outH = std::min<uint32_t>(SCREEN_HEIGHT, static_cast<uint32_t>(h * s));
  uint32_t x0 = (SCREEN_WIDTH - outW) / 2, y0 = (SCREEN_HEIGHT - outH) / 2;
  const uint16_t *src = reinterpret_cast<const uint16_t *>(decodeBuf);
  for (uint32_t y = 0; y < outH; y++) {
    const uint16_t *row = src + static_cast<uint32_t>(y / s) * stride;
    uint16_t *dst = out + (y0 + y) * SCREEN_WIDTH + x0;
    for (uint32_t x = 0; x < outW; x++) dst[x] = row[static_cast<uint32_t>(x / s)];
  }
  esp_cache_msync(out, FRAME_BYTES, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
}

// Reads, decodes and scales files[fileIndex] into frames[target]. Returns false if this
// file can't be shown (logged; the caller moves on).
bool preparePhoto(int target) {
  const String &name = files[fileIndex];
  String path = String(PHOTO_DIR) + "/" + name;
  fs::File f = logger->cardFs().open(path, FILE_READ);
  if (f) f.setBufferSize(MEDIA_FILE_BUFFER_KB * 1024);  // fewer, larger card reads
  if (!f) {
    Serial.printf("Photos: could not open %s.\n", name.c_str());
    return false;
  }
  size_t size = f.size();
  if (size == 0 || size > fileBufSize) {
    Serial.printf("Photos: %s is %u KB - over PHOTO_MAX_FILE_KB, skipped (make photos).\n",
                  name.c_str(), static_cast<unsigned>(size / 1024));
    f.close();
    return false;
  }
  bool readOk = f.read(fileBuf, size) == size;
  f.close();
  // Copied in by the CPU (cached); the decoder reads PSRAM by DMA - write it back first.
  if (readOk) esp_cache_msync(fileBuf, size, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
  if (!readOk) {
    Serial.printf("Photos: read error in %s.\n", name.c_str());
    return false;
  }

  jpeg_decode_picture_info_t info = {};
  if (jpeg_decoder_get_info(fileBuf, size, &info) != ESP_OK || info.width == 0 ||
      info.height == 0) {
    Serial.printf("Photos: %s is not a baseline JPEG the decoder can read, skipped "
                  "(make photos converts it).\n", name.c_str());
    return false;
  }
  // The decoder writes whole MCUs: 16x16 pixels for 4:2:0, 16x8 for 4:2:2, 8x8 otherwise.
  bool wide = info.sample_method == JPEG_DOWN_SAMPLING_YUV420 ||
              info.sample_method == JPEG_DOWN_SAMPLING_YUV422;
  bool tall = info.sample_method == JPEG_DOWN_SAMPLING_YUV420;
  uint32_t stride = alignUp(info.width, wide ? 16 : 8);
  uint32_t rows = alignUp(info.height, tall ? 16 : 8);
  if (static_cast<size_t>(stride) * rows * 2 > decodeBufSize) {
    Serial.printf("Photos: %s is %lux%lu - too large to decode, skipped (make photos "
                  "shrinks it).\n", name.c_str(), static_cast<unsigned long>(info.width),
                  static_cast<unsigned long>(info.height));
    return false;
  }
  jpeg_decode_cfg_t cfg = {};
  cfg.output_format = JPEG_DECODE_OUT_FORMAT_RGB565;
  cfg.rgb_order = VIDEO_RGB_ORDER_BGR ? JPEG_DEC_RGB_ELEMENT_ORDER_BGR
                                      : JPEG_DEC_RGB_ELEMENT_ORDER_RGB;
  cfg.conv_std = JPEG_YUV_RGB_CONV_STD_BT601;
  uint32_t written = 0;
  if (jpeg_decoder_process(decoder, &cfg, fileBuf, size, decodeBuf, decodeBufSize, &written) !=
      ESP_OK) {
    Serial.printf("Photos: could not decode %s (progressive JPEG?), skipped.\n", name.c_str());
    return false;
  }
  if (PHOTO_DEBUG_LOG) {
    Serial.printf("Photos: %s %lux%lu, %s, decoded %lu bytes, scaled with the %s.\n",
                  name.c_str(), static_cast<unsigned long>(info.width),
                  static_cast<unsigned long>(info.height),
                  info.sample_method == JPEG_DOWN_SAMPLING_YUV420   ? "4:2:0"
                  : info.sample_method == JPEG_DOWN_SAMPLING_YUV422 ? "4:2:2"
                  : info.sample_method == JPEG_DOWN_SAMPLING_YUV444 ? "4:4:4"
                                                                    : "grey",
                  static_cast<unsigned long>(written), PHOTO_SCALE_WITH_PPA ? "PPA" : "CPU");
  }
  fitInto(frames[target], info.width, info.height, stride, rows);
  snprintf(readyName, sizeof(readyName), "%s", name.c_str());
  return true;
}

void photoTask(void *) {
  for (;;) {
    if (cardChangedFlag) {
      // Inserted or back from the USB host: list again and continue where the card says.
      cardChangedFlag = false;
      files.clear();
      fileIndex = 0;
      resumeLoadPending = true;
    }
    bool want = pageShown && allowed;
    // Prepare one photo ahead; wait while it is waiting to be shown.
    if (!want || readyFrame >= 0) {
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(want ? 100 : 300));
      continue;
    }
    if (!logger->cardPresent()) {
      state = State::NoCard;
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
      continue;
    }
    // The card gate is held only while files are listed and read.
    if (!logger->lockCardShared(0)) {
      if (shownFrame < 0) state = State::CardBusy;
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
      continue;
    }
    if (files.empty() || millis() - lastScanMs > 60000) scanFiles();  // pick up new files
    if (resumeLoadPending && !files.empty()) {
      resumeLoadPending = false;
      if (MEDIA_RESUME_ON_SD) {
        String name = card_markers::get(logger->cardFs(), card_markers::PHOTO);
        for (size_t i = 0; i < files.size(); i++) {
          if (files[i] == name) {
            fileIndex = static_cast<int>(i);
            break;
          }
        }
      }
    }
    if (files.empty()) {
      logger->unlockCardShared();
      snprintf(problem, sizeof(problem), "Copy .jpg photos to %s (make photos converts them)",
               PHOTO_DIR);
      state = State::NoPhotos;
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
      continue;
    }
    // Try each file at most once per round, so a folder of unreadable files doesn't spin.
    int target = (shownFrame == 0) ? 1 : 0;
    bool ok = false;
    int prepared = fileIndex;
    for (size_t tries = 0; tries < files.size() && !ok; tries++) {
      prepared = fileIndex;
      ok = preparePhoto(target);
      fileIndex = (fileIndex + 1) % static_cast<int>(files.size());
    }
    // Remember the photo about to be shown (once per photo, PHOTO_INTERVAL_MS apart).
    if (ok && MEDIA_RESUME_ON_SD) card_markers::set(logger->cardFs(), card_markers::PHOTO, files[prepared]);
    logger->unlockCardShared();
    if (!ok) {
      snprintf(problem, sizeof(problem), "None of the %u files in %s could be shown",
               static_cast<unsigned>(files.size()), PHOTO_DIR);
      state = State::AllFailed;
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000));
      continue;
    }
    readyFrame = target;
  }
}
}  // namespace

bool PhotoSlideshow::begin(SdLogger &sdLogger, PanelDisplay *panel) {
  logger = &sdLogger;
  display = panel;
  state = State::Unavailable;
  if (display == nullptr || !display->ok()) return false;

  jpeg_decode_engine_cfg_t engine = {};
  engine.timeout_ms = 1000;  // large photos take longer than video frames
  if (jpeg_new_decoder_engine(&engine, &decoder) != ESP_OK) {
    Serial.println("Photos: hardware JPEG decoder unavailable - no photo page.");
    return false;
  }
  ppa_client_config_t ppaConfig = {};
  ppaConfig.oper_type = PPA_OPERATION_SRM;
  ppaConfig.max_pending_trans_num = 1;
  if (ppa_register_client(&ppaConfig, &scaler) != ESP_OK) {
    scaler = nullptr;  // CPU scaling instead
    Serial.println("Photos: PPA unavailable - scaling with the CPU.");
  }
  jpeg_decode_memory_alloc_cfg_t inCfg = {JPEG_DEC_ALLOC_INPUT_BUFFER};
  fileBuf = static_cast<uint8_t *>(jpeg_alloc_decoder_mem(PHOTO_MAX_FILE_KB * 1024, &inCfg, &fileBufSize));
  jpeg_decode_memory_alloc_cfg_t outCfg = {JPEG_DEC_ALLOC_OUTPUT_BUFFER};
  decodeBuf = static_cast<uint8_t *>(
      jpeg_alloc_decoder_mem(static_cast<size_t>(PHOTO_MAX_DECODE_MB) * 1024 * 1024, &outCfg, &decodeBufSize));
  bool ok = fileBuf != nullptr && decodeBuf != nullptr;
  for (int i = 0; i < 2 && ok; i++) {
    size_t got = 0;
    frames[i] = static_cast<uint16_t *>(jpeg_alloc_decoder_mem(FRAME_BYTES, &outCfg, &got));
    ok = frames[i] != nullptr;
  }
  if (!ok) {
    Serial.println("Photos: could not allocate the photo buffers - no photo page.");
    return false;
  }
  if (xTaskCreatePinnedToCore(photoTask, "photos", 8192, nullptr, 1, &task, 0) != pdPASS) {
    Serial.println("Photos: could not start the photo task - no photo page.");
    return false;
  }
  state = State::Idle;
  return true;
}

void PhotoSlideshow::enter() {
  if (state == State::Unavailable) return;
  pageShown = true;
  if (shownFrame >= 0) {
    redisplay = true;  // show the last photo again straight away, then carry on
    state = State::Showing;
  } else {
    state = State::Loading;
  }
  if (task != nullptr) xTaskNotifyGive(task);
}

void PhotoSlideshow::leave() {
  if (state == State::Unavailable) return;
  pageShown = false;
}

void PhotoSlideshow::cardChanged() {
  if (state == State::Unavailable) return;
  cardChangedFlag = true;
  if (task != nullptr) xTaskNotifyGive(task);
}

void PhotoSlideshow::next() {
  if (state == State::Unavailable) return;
  nextRequested = true;
  if (task != nullptr) xTaskNotifyGive(task);
}

void PhotoSlideshow::setAllowed(bool isAllowed, const char *why) {
  if (!isAllowed) pausedWhy = why;
  if (state == State::Unavailable || isAllowed == allowed) return;
  allowed = isAllowed;
  if (!isAllowed) {
    Serial.printf("Photos: paused - %s.\n", why != nullptr ? why : "car moving");
  } else if (pageShown && shownFrame >= 0) {
    redisplay = true;
  }
  if (task != nullptr) xTaskNotifyGive(task);
}

static void savePatch(int frame) {
  for (int16_t y = 0; y < MEDIA_LOG_DOT_BOX_H; y++) {
    memcpy(patch + y * MEDIA_LOG_DOT_BOX_W,
           frames[frame] + (MEDIA_LOG_DOT_BOX_Y + y) * SCREEN_WIDTH + MEDIA_LOG_DOT_BOX_X,
           MEDIA_LOG_DOT_BOX_W * sizeof(uint16_t));
  }
  patchFrame = frame;
}

static void restorePatch() {
  if (patchFrame < 0) return;
  for (int16_t y = 0; y < MEDIA_LOG_DOT_BOX_H; y++) {
    memcpy(frames[patchFrame] + (MEDIA_LOG_DOT_BOX_Y + y) * SCREEN_WIDTH + MEDIA_LOG_DOT_BOX_X,
           patch + y * MEDIA_LOG_DOT_BOX_W, MEDIA_LOG_DOT_BOX_W * sizeof(uint16_t));
  }
  patchFrame = -1;
}

void PhotoSlideshow::setLogging(bool isLogging) { logging = isLogging; }

void PhotoSlideshow::setOverlay(MediaOverlayFn overlay) {
  if (overlay == nullptr && extraOverlay != nullptr) redisplay = true;  // show it without
  extraOverlay = overlay;
}

bool PhotoSlideshow::showIfDue() {
  if (!pageShown || !allowed || display == nullptr) return false;
  uint32_t now = millis();
  int ready = readyFrame;
  bool timeForNext = shownFrame < 0 || nextRequested || now - shownAtMs >= PHOTO_INTERVAL_MS;
  int show = -1;
  if (ready >= 0 && timeForNext) {
    // The photo going off screen is handed to the task to prepare the next one, which
    // redraws it completely: nothing to put back.
    patchFrame = -1;
    show = ready;
    nextRequested = false;
    shownFrame = ready;
    shownAtMs = now;
    readyFrame = -1;  // the task prepares the one after into the other buffer
    redisplay = false;
    if (task != nullptr) xTaskNotifyGive(task);
  } else if (redisplay && shownFrame >= 0) {
    show = shownFrame;
    redisplay = false;
  } else if (shownFrame >= 0 && ((logging && now - dotDrawnAtMs >= DISPLAY_FRAME_INTERVAL_MS) ||
                                 (!logging && patchFrame >= 0))) {
    show = shownFrame;  // breathe the dot, or take it away after logging stopped
  }
  if (show < 0 && extraOverlay != nullptr && shownFrame >= 0 &&
      now - overlayDrawnAtMs >= DISPLAY_FRAME_INTERVAL_MS) {
    show = shownFrame;  // keep the overlay moving (hold-to-fill)
  }
  if (show < 0) return false;
  if (extraOverlay != nullptr) {
    // Photo, dot and overlay in the display's own back buffer: the photo buffer stays
    // clean, so nothing has to be put back when the overlay closes.
    uint16_t *own = display->backBuffer();
    memcpy(own, frames[show], FRAME_BYTES);
    if (logging) drawMediaLoggingDot(display, now);
    extraOverlay(display);
    display->flush();
    overlayDrawnAtMs = now;
    dotDrawnAtMs = now;
    state = State::Showing;
    return true;
  }
  if (logging) {
    if (patchFrame != show) savePatch(show);
    dotDrawnAtMs = now;
  } else {
    restorePatch();
  }
  uint16_t *previous = display->setBackBuffer(frames[show]);
  if (logging) drawMediaLoggingDot(display, now);
  display->flush();
  display->setBackBuffer(previous);
  state = State::Showing;
  return true;
}

bool PhotoSlideshow::showing() const {
  return pageShown && allowed && shownFrame >= 0 && state == State::Showing;
}

void PhotoSlideshow::statusText(char *line1, size_t line1Size, char *line2, size_t line2Size) const {
  const char *a = "";
  const char *b = "";
  State s = (pageShown && !allowed) ? State::Moving : state;
  switch (s) {
    case State::Unavailable: a = "PHOTOS UNAVAILABLE"; b = "See the serial log"; break;
    case State::Idle:
    case State::Loading:     a = "LOADING"; b = ""; break;
    case State::NoCard:      a = "NO SD CARD"; b = "Insert a card with a /photos folder"; break;
    case State::CardBusy:    a = "SD CARD IN USE"; b = "Eject the USB drive on the computer"; break;
    case State::NoPhotos:    a = "NO PHOTOS"; b = problem; break;
    case State::AllFailed:   a = "CAN'T SHOW THESE PHOTOS"; b = problem; break;
    case State::Moving:      a = "PAUSED"; b = pausedWhy != nullptr ? pausedWhy : "Photos show only while the car is stopped"; break;
    case State::Showing:     a = ""; b = ""; break;
  }
  snprintf(line1, line1Size, "%s", a);
  snprintf(line2, line2Size, "%s", b);
}
