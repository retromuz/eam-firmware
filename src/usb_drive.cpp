#include "usb_drive.h"

#if !defined(ARDUINO_USB_MODE) || ARDUINO_USB_MODE != 0
#error "USB drive mode needs the USB-OTG stack: build with -DARDUINO_USB_MODE=0"
#endif

#include <USB.h>

#include <string.h>

#include "board_config.h"
#include "diskio.h"  // FatFs low-level disk interface (disk_read/disk_write)
#include "esp32-hal-tinyusb.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sd_card.h"
#include "sd_logger.h"
#include "tusb.h"

// sdmmc_send_app_cmd() for the pre-erase hint (USB_DRIVE_PRE_ERASE). It is ESP-IDF's own
// internal call, so it is only used if the header is there.
#if __has_include("esp_private/sdmmc_common.h")
#include "esp_private/sdmmc_common.h"
#define USB_DRIVE_HAVE_APP_CMD 1
#else
#define USB_DRIVE_HAVE_APP_CMD 0
#endif

namespace {
// ---------------------------------------------------------------------------------------
// The mass-storage interface is this file's own (the TinyUSB callbacks at the end), not
// the Arduino core's USBMSC class. USBMSC answers a READ10/WRITE10 that arrives while its
// medium is "not present" with 0, which TinyUSB treats as "busy, call again" - and calls
// again at once, forever, in the USB task (the highest priority there is). A read the
// host sent just as the card went back to the dashboard (eject, unmount) then kept core 0
// busy until the task watchdog restarted the chip. Here every command gets an answer:
// with no card, "not ready - medium not present"; when the card comes back, "medium
// changed" once, so the host reads it afresh.
// ---------------------------------------------------------------------------------------
volatile bool mediaReady = false;     // the card is handed to the host
volatile bool mediaChanged = false;   // report UNIT ATTENTION once on the next command
volatile uint32_t mscBlockCount = 0;
volatile uint16_t mscBlockSize = 512;

SdLogger *logger = nullptr;
// Guards card access between the USB task, the background writer and loop().
SemaphoreHandle_t cardMutex = nullptr;
uint32_t sectorSize = 512;
uint32_t cardSectors = 0;
constexpr uint8_t NO_DRIVE = 0xFF;
uint8_t cardDrive = NO_DRIVE;  // the card's FatFs drive number, set in startSharing()

volatile bool sharingNow = false;
volatile bool acceptWrites = false;  // cleared first when sharing stops
volatile bool ejected = false;  // host ejected the drive during the current connection

// ---------------------------------------------------------------------------------------
// Speed. The host sends and asks for at most 4 KB (8 sectors) per call, one call at a
// time. Three things keep the card busy for longer stretches:
//  1. Card transfers go to the card's FatFs disk driver with the whole sector count, so
//     the card gets multi-block read/write commands (CMD18/CMD25) instead of one command
//     per 512-byte sector. If the drive number can't be confirmed, sectors go one at a time.
//  2. Writes are collected in two PSRAM buffers (USB_DRIVE_WRITE_BUFFER_KB each). A full
//     buffer, or one followed by a write somewhere else on the card, is handed to a
//     background task that writes it as one long multi-block write, while USB fills the
//     other buffer. Buffers are written in the order they were filled.
//  3. Sequential reads are read ahead USB_DRIVE_READ_AHEAD_KB at a time, double-buffered:
//     while USB sends the host one read-ahead buffer, a background task already reads
//     the next block of the card into the other, so card and USB work at the same time.
// Buffered data is written after USB_DRIVE_WRITE_FLUSH_MS without new writes, before any
// read (so reads always see the latest data), on eject, and before the card goes back
// to the dashboard. A failed background write makes every later request fail, so the
// host reports an error instead of believing the copy worked.
// ---------------------------------------------------------------------------------------

// The card's FatFs drive (sd_card.*), checked by reading sector 0 through it. Called with
// the card mutex held.
uint8_t findCardDrive() {
  uint8_t drive = SDCARD.drive();
  if (drive >= FF_VOLUMES || sectorSize != 512) return NO_DRIVE;
  alignas(64) static uint8_t sector0[512];
  return disk_read(drive, sector0, 0, 1) == RES_OK ? drive : NO_DRIVE;
}

// Card access, card mutex held by the caller.
bool readFromCard(uint32_t lba, uint8_t *dst, uint32_t count) {
  if (cardDrive != NO_DRIVE) return disk_read(cardDrive, dst, lba, count) == RES_OK;
  for (uint32_t i = 0; i < count; i++) {
    if (!SDCARD.readRAW(dst + i * sectorSize, lba + i)) return false;
  }
  return true;
}

// Pre-erase hint: SD ACMD23 (SET_WR_BLK_ERASE_COUNT) tells the card how many blocks the
// next multi-block write will have. Only a hint - a card that rejects it is simply not
// sent it again.
volatile bool preEraseRejected = false;
volatile uint32_t preEraseSent = 0;

void preErase(uint32_t count) {
#if USB_DRIVE_HAVE_APP_CMD
  if (!USB_DRIVE_PRE_ERASE || preEraseRejected || count < 2) return;
  sdmmc_card_t *card = SDCARD.card();
  if (card == nullptr) return;
  sdmmc_command_t cmd = {};
  cmd.opcode = 23;  // ACMD23
  cmd.arg = count & 0x7FFFFF;
  cmd.flags = SCF_CMD_AC | SCF_RSP_R1;
  if (sdmmc_send_app_cmd(card, &cmd) == ESP_OK) {
    preEraseSent = preEraseSent + 1;  // (++ on a volatile is deprecated in C++20)
  } else {
    preEraseRejected = true;
  }
#else
  (void)count;
#endif
}

bool writeToCard(uint32_t lba, const uint8_t *src, uint32_t count) {
  if (cardDrive != NO_DRIVE) {
    preErase(count);
    return disk_write(cardDrive, src, lba, count) == RES_OK;
  }
  for (uint32_t i = 0; i < count; i++) {
    if (!SDCARD.writeRAW(src + i * sectorSize, lba + i)) return false;
  }
  return true;
}

// ---- Read-ahead (double-buffered) -------------------------------------------------------
// Two PSRAM buffers of readAheadSectors. A buffer is Empty, Loading (the reader task is
// filling it - nobody else touches its data) or Ready (holds sectors lba..lba+count-1).
// Only the USB task copies out of Ready buffers, and it never asks the reader task to
// load the buffer it is serving from, so a buffer is never read and written at once.
// Any write, a bus speed change and the start/end of sharing bump readAheadGen: Ready
// buffers are emptied, and a load still in flight is thrown away when it finishes.
enum class AheadState : uint8_t { Empty, Loading, Ready };
struct AheadBuffer {
  uint8_t *data = nullptr;
  uint32_t lba = 0;
  uint32_t count = 0;
  uint32_t gen = 0;
  AheadState state = AheadState::Empty;
};
constexpr int AHEAD_BUFFERS = 2;
AheadBuffer ahead[AHEAD_BUFFERS];
uint32_t readAheadSectors = 0;  // capacity of each; 0: read-ahead unavailable
volatile uint32_t readAheadGen = 0;
SemaphoreHandle_t aheadLock = nullptr;  // guards the buffer headers and readAheadGen
SemaphoreHandle_t aheadDone = nullptr;  // given by the reader task after every load
QueueHandle_t aheadQueue = nullptr;     // buffer indices for the reader task
uint32_t nextSequentialLba = UINT32_MAX;

// Lock order: cardMutex before aheadLock.
void invalidateReadAhead() {
  if (aheadLock == nullptr) return;
  xSemaphoreTake(aheadLock, portMAX_DELAY);
  readAheadGen = readAheadGen + 1;  // (++ on a volatile is deprecated in C++20)
  for (int i = 0; i < AHEAD_BUFFERS; i++) {
    if (ahead[i].state == AheadState::Ready) ahead[i].state = AheadState::Empty;
  }
  xSemaphoreGive(aheadLock);
}

// ---- Error recovery ---------------------------------------------------------------------
// The mount-time read test (SdLogger) can't catch a clock that is marginal for writes or
// for long transfers. A failed transfer is retried at the same clock, then the card is
// stepped down to the next slower bus clock (SdLogger::slowDown(), logged on serial) and
// tried again. Writing the same data again is harmless. Card mutex held by the caller.
constexpr int SAME_CLOCK_RETRIES = 2;

void cardChangedSpeed() {
  cardDrive = findCardDrive();
  invalidateReadAhead();
}

bool transferWithRecovery(bool write, uint32_t lba, uint8_t *data, uint32_t count) {
  auto attempt = [&]() {
    return write ? writeToCard(lba, data, count) : readFromCard(lba, data, count);
  };
  if (attempt()) return true;
  for (int i = 0; i < SAME_CLOCK_RETRIES; i++) {
    vTaskDelay(1);  // let core 0's idle task run between long transfers (task watchdog)
    Serial.printf("USB drive: %s of %lu sectors at %lu failed at %lu MHz - retrying.\n",
                  write ? "write" : "read", static_cast<unsigned long>(count),
                  static_cast<unsigned long>(lba),
                  static_cast<unsigned long>(logger->busKhz() / 1000));
    if (attempt()) return true;
  }
  while (logger->slowDown()) {
    vTaskDelay(1);
    cardChangedSpeed();
    if (attempt()) {
      Serial.printf("USB drive: %s succeeded at %lu MHz.\n", write ? "write" : "read",
                    static_cast<unsigned long>(logger->busKhz() / 1000));
      return true;
    }
  }
  return false;
}

// ---- Write buffers ----------------------------------------------------------------------
enum class BufferState : uint8_t { Free, Filling, Queued };
struct WriteBuffer {
  uint8_t *data = nullptr;
  uint32_t lba = 0;
  uint32_t count = 0;  // sectors
  BufferState state = BufferState::Free;
};
constexpr int WRITE_BUFFERS = 2;
WriteBuffer writeBuffers[WRITE_BUFFERS];
uint32_t writeBufferSectors = 0;  // 0: buffering unavailable, write straight through
uint32_t alignSectors = 0;        // write a buffer at each multiple of this (0: off)
uint32_t sideNextLba = UINT32_MAX;  // side writes: where the current run continues
uint32_t sideRunSectors = 0;        // ...and how long it is so far
int fillingIndex = -1;            // buffer USB is filling, or -1
uint32_t lastWriteMs = 0;
SemaphoreHandle_t bufferLock = nullptr;   // guards the buffer headers and fillingIndex
SemaphoreHandle_t freeBuffers = nullptr;  // counts buffers in the Free state
SemaphoreHandle_t flushLock = nullptr;    // one flushWrites() at a time (USB task, loop())
QueueHandle_t writeQueue = nullptr;       // buffer indices for the writer task, in order
volatile bool writeFailed = false;

// ---- Throughput statistics (USB_DRIVE_STATS) ----------------------------------------------
// Updated by the USB task and the writer task, reported from loop(). A report may see a
// counter mid-update; it only affects that one line of numbers.
struct DriveStats {
  uint64_t bytesFromHost = 0;  // written by the host (into the buffers)
  uint64_t bytesWritten = 0;   // written to the card by the writer task
  uint64_t writeUs = 0;        // time spent in those card writes
  uint32_t writes = 0;
  uint32_t submitFull = 0, submitJump = 0, submitIdle = 0, submitForced = 0;
  uint64_t usbWaitUs = 0;      // USB task waiting for a free buffer
  uint64_t bytesToHost = 0;    // read by the host
  uint64_t bytesRead = 0;      // read from the card (read-ahead included)
  uint64_t readUs = 0;
  uint32_t readAheadHits = 0;
  uint32_t sideWrites = 0;      // small writes elsewhere written straight through
  uint64_t sideBytes = 0;
  uint32_t submitAligned = 0;   // buffers written at an alignment boundary
  uint32_t prefetches = 0;      // blocks read by the background reader
  uint64_t usbReadWaitUs = 0;   // USB task waiting for a block still being read
};
DriveStats stats;
DriveStats reported;  // totals at the last report
uint32_t lastReportMs = 0;

enum class SubmitReason { Full, Aligned, Jump, Idle, Forced };

// Hands the buffer USB is filling to the writer task. bufferLock held.
void submitFilling(SubmitReason reason) {
  if (fillingIndex < 0) return;
  int index = fillingIndex;
  fillingIndex = -1;
  if (writeBuffers[index].count == 0) {
    writeBuffers[index].state = BufferState::Free;
    xSemaphoreGive(freeBuffers);
    return;
  }
  switch (reason) {
    case SubmitReason::Full:   stats.submitFull++; break;
    case SubmitReason::Aligned: stats.submitAligned++; break;
    case SubmitReason::Jump:   stats.submitJump++; break;
    case SubmitReason::Idle:   stats.submitIdle++; break;
    case SubmitReason::Forced: stats.submitForced++; break;
  }
  writeBuffers[index].state = BufferState::Queued;
  xQueueSend(writeQueue, &index, portMAX_DELAY);  // never blocks: room for every buffer
}

// Writes everything still buffered and waits until it is on the card. Must not be called
// with cardMutex held (the writer task needs it) or from the writer task.
void flushWrites() {
  if (writeBufferSectors == 0) return;
  xSemaphoreTake(flushLock, portMAX_DELAY);
  xSemaphoreTake(bufferLock, portMAX_DELAY);
  submitFilling(SubmitReason::Forced);
  xSemaphoreGive(bufferLock);
  // Every buffer free again = everything written.
  for (int i = 0; i < WRITE_BUFFERS; i++) xSemaphoreTake(freeBuffers, portMAX_DELAY);
  for (int i = 0; i < WRITE_BUFFERS; i++) xSemaphoreGive(freeBuffers);
  xSemaphoreGive(flushLock);
}

// A buffer that is filling or queued has taken its count from freeBuffers.
bool writesPending() {
  if (writeBufferSectors == 0) return false;
  return uxSemaphoreGetCount(freeBuffers) < WRITE_BUFFERS;
}

void writerTask(void *) {
  for (;;) {
    int index = -1;
    if (xQueueReceive(writeQueue, &index, pdMS_TO_TICKS(20)) == pdTRUE) {
      WriteBuffer &buffer = writeBuffers[index];
      bool ok = false;
      if (!writeFailed) {
        xSemaphoreTake(cardMutex, portMAX_DELAY);
        // Never write once the card is back with the dashboard (stopSharing() flushes
        // first, so this only drops a write that raced with the hand-back).
        bool sharing = sharingNow;
        if (sharing) {
          uint64_t startUs = esp_timer_get_time();
          ok = transferWithRecovery(true, buffer.lba, buffer.data, buffer.count);
          stats.writeUs += esp_timer_get_time() - startUs;
          if (ok) {
            stats.bytesWritten += static_cast<uint64_t>(buffer.count) * sectorSize;
            stats.writes++;
          }
        }
        xSemaphoreGive(cardMutex);
        if (!sharing) {
          Serial.println("USB drive: write arrived after the card was handed back - dropped.");
          ok = true;
        }
        if (!ok) {
          writeFailed = true;
          Serial.printf("USB drive: write of %lu sectors at %lu failed - further requests "
                        "will report errors until the drive is reconnected.\n",
                        static_cast<unsigned long>(buffer.count),
                        static_cast<unsigned long>(buffer.lba));
        }
      }
      xSemaphoreTake(bufferLock, portMAX_DELAY);
      buffer.count = 0;
      buffer.state = BufferState::Free;
      xSemaphoreGive(bufferLock);
      xSemaphoreGive(freeBuffers);
      // The SPI driver busy-waits for the whole card transfer. During a long copy the
      // queue is never empty, so without this pause the task would keep core 0 busy and
      // its idle task would never run - the task watchdog then restarts the chip after
      // 5 s. One tick per buffer costs well under 1 % of the speed.
      vTaskDelay(1);
    } else {
      // Nothing queued: write out a partly filled buffer once the host has paused.
      xSemaphoreTake(bufferLock, portMAX_DELAY);
      if (fillingIndex >= 0 && millis() - lastWriteMs >= USB_DRIVE_WRITE_FLUSH_MS) {
        submitFilling(SubmitReason::Idle);
      }
      xSemaphoreGive(bufferLock);
    }
  }
}

bool overlaps(uint32_t a, uint32_t aCount, uint32_t b, uint32_t bCount) {
  return a < b + bCount && b < a + aCount;
}

// A buffer handed to the writer task but not written yet holds any of these sectors.
// bufferLock held.
bool overlapsQueued(uint32_t lba, uint32_t count) {
  for (int i = 0; i < WRITE_BUFFERS; i++) {
    const WriteBuffer &b = writeBuffers[i];
    if (b.state == BufferState::Queued && overlaps(lba, count, b.lba, b.count)) return true;
  }
  return false;
}

// A small write elsewhere, straight to the card while the buffer keeps filling. Only
// called for sectors that no buffer holds, so the order against buffered data doesn't
// matter. USB task.
bool sideWrite(uint32_t lba, const uint8_t *src, uint32_t count) {
  bool ok = false;
  xSemaphoreTake(cardMutex, portMAX_DELAY);
  bool sharing = sharingNow;
  if (sharing && !writeFailed) {
    ok = transferWithRecovery(true, lba, const_cast<uint8_t *>(src), count);
  }
  xSemaphoreGive(cardMutex);
  if (ok) {
    // Counted on their own, not in the card write rate (that covers the buffers).
    stats.sideWrites++;
    stats.sideBytes += static_cast<uint64_t>(count) * sectorSize;
    stats.bytesFromHost += static_cast<uint64_t>(count) * sectorSize;
  } else if (sharing) {
    writeFailed = true;
  }
  return ok;
}

// Called from the USB task only.
bool bufferWrite(uint32_t lba, const uint8_t *src, uint32_t count) {
  xSemaphoreTake(bufferLock, portMAX_DELAY);
  if (fillingIndex >= 0) {
    WriteBuffer &current = writeBuffers[fillingIndex];
    uint32_t end = current.lba + current.count;
    if (lba == end) {
      // Continues the buffer.
      if (current.count + count > writeBufferSectors) submitFilling(SubmitReason::Full);
    } else if (lba >= current.lba && lba + count <= end) {
      // Rewrites sectors still in the buffer: update them there.
      memcpy(current.data + (lba - current.lba) * sectorSize, src, count * sectorSize);
      lastWriteMs = millis();
      stats.bytesFromHost += static_cast<uint64_t>(count) * sectorSize;
      xSemaphoreGive(bufferLock);
      return true;
    } else {
      // Somewhere else. A short run that no buffer holds goes to the card on its own and
      // the buffer keeps filling; anything else ends the buffer here.
      bool side = USB_DRIVE_SIDE_WRITES && !overlaps(lba, count, current.lba, current.count) &&
                  !overlapsQueued(lba, count);
      if (side) {
        sideRunSectors = (lba == sideNextLba) ? sideRunSectors + count : count;
        sideNextLba = lba + count;
        side = sideRunSectors * sectorSize <= USB_DRIVE_SIDE_WRITE_MAX_KB * 1024;
      }
      if (side) {
        xSemaphoreGive(bufferLock);
        return sideWrite(lba, src, count);
      }
      submitFilling(SubmitReason::Jump);
      sideNextLba = UINT32_MAX;
      sideRunSectors = 0;
    }
  }
  if (fillingIndex < 0) {
    // Wait for a free buffer without holding the lock - the writer task needs it to
    // release one.
    xSemaphoreGive(bufferLock);
    uint64_t waitStartUs = esp_timer_get_time();
    xSemaphoreTake(freeBuffers, portMAX_DELAY);
    stats.usbWaitUs += esp_timer_get_time() - waitStartUs;
    xSemaphoreTake(bufferLock, portMAX_DELAY);
    for (int i = 0; i < WRITE_BUFFERS; i++) {
      if (writeBuffers[i].state == BufferState::Free) {
        fillingIndex = i;
        break;
      }
    }
    WriteBuffer &fresh = writeBuffers[fillingIndex];
    fresh.state = BufferState::Filling;
    fresh.lba = lba;
    fresh.count = 0;
  }
  WriteBuffer &current = writeBuffers[fillingIndex];
  memcpy(current.data + current.count * sectorSize, src, count * sectorSize);
  current.count += count;
  lastWriteMs = millis();
  stats.bytesFromHost += static_cast<uint64_t>(count) * sectorSize;
  uint32_t end = current.lba + current.count;
  if (current.count >= writeBufferSectors) {
    submitFilling(SubmitReason::Full);
  } else if (alignSectors > 0 && end / alignSectors != current.lba / alignSectors) {
    // Reached (or passed) an alignment boundary: from here on the card gets whole,
    // aligned blocks.
    submitFilling(SubmitReason::Aligned);
  }
  xSemaphoreGive(bufferLock);
  return true;
}

// ---- Background reader ---------------------------------------------------------------------
void readerTask(void *) {
  for (;;) {
    int index = -1;
    if (xQueueReceive(aheadQueue, &index, portMAX_DELAY) != pdTRUE) continue;
    AheadBuffer &buffer = ahead[index];
    xSemaphoreTake(aheadLock, portMAX_DELAY);
    uint32_t lba = buffer.lba, count = buffer.count, gen = buffer.gen;
    bool current = gen == readAheadGen;
    xSemaphoreGive(aheadLock);

    bool ok = false;
    if (current) {
      xSemaphoreTake(cardMutex, portMAX_DELAY);
      if (sharingNow && !writeFailed) {
        uint64_t startUs = esp_timer_get_time();
        ok = transferWithRecovery(false, lba, buffer.data, count);
        stats.readUs += esp_timer_get_time() - startUs;
        if (ok) {
          stats.bytesRead += static_cast<uint64_t>(count) * sectorSize;
          stats.prefetches++;
        }
      }
      xSemaphoreGive(cardMutex);
    }
    xSemaphoreTake(aheadLock, portMAX_DELAY);
    // Stale (a write or speed change came in meanwhile) or failed: just drop it - the USB
    // task then reads those sectors itself and reports any error properly.
    buffer.state = (ok && buffer.gen == readAheadGen) ? AheadState::Ready : AheadState::Empty;
    xSemaphoreGive(aheadLock);
    xSemaphoreGive(aheadDone);
    vTaskDelay(1);  // let core 0's idle task run during a long copy (task watchdog)
  }
}

// Starts loading the block at `lba` into a buffer other than `serving`, unless a buffer
// already holds or is loading it. Called from the USB task.
void requestPrefetch(uint32_t lba, int serving) {
  if (aheadQueue == nullptr || lba >= cardSectors) return;
  xSemaphoreTake(aheadLock, portMAX_DELAY);
  int target = -1;
  for (int i = 0; i < AHEAD_BUFFERS; i++) {
    const AheadBuffer &b = ahead[i];
    if (b.state != AheadState::Empty && b.gen == readAheadGen && lba >= b.lba &&
        lba < b.lba + b.count) {
      xSemaphoreGive(aheadLock);
      return;  // already there or on its way
    }
  }
  for (int i = 0; i < AHEAD_BUFFERS; i++) {
    if (i != serving && ahead[i].state != AheadState::Loading) {
      target = i;
      break;
    }
  }
  if (target >= 0) {
    AheadBuffer &b = ahead[target];
    b.lba = lba;
    b.count = (lba + readAheadSectors > cardSectors) ? cardSectors - lba : readAheadSectors;
    b.gen = readAheadGen;
    b.state = AheadState::Loading;
  }
  xSemaphoreGive(aheadLock);
  if (target >= 0) xQueueSend(aheadQueue, &target, 0);  // room for every buffer
}

// Copies sectors lba..lba+count-1 out of a read-ahead buffer if one holds them, waiting
// for a load in progress that covers them. Returns the buffer used, or -1.
int readFromAhead(uint32_t lba, uint32_t count, uint8_t *dst) {
  if (readAheadSectors == 0) return -1;
  uint64_t waitStartUs = 0;
  uint32_t waitedMs = 0;
  for (;;) {
    int loading = -1;
    xSemaphoreTake(aheadLock, portMAX_DELAY);
    for (int i = 0; i < AHEAD_BUFFERS; i++) {
      AheadBuffer &b = ahead[i];
      if (b.gen != readAheadGen || lba < b.lba || lba + count > b.lba + b.count) continue;
      if (b.state == AheadState::Ready) {
        memcpy(dst, b.data + (lba - b.lba) * sectorSize, count * sectorSize);
        xSemaphoreGive(aheadLock);
        if (waitStartUs) stats.usbReadWaitUs += esp_timer_get_time() - waitStartUs;
        return i;
      }
      if (b.state == AheadState::Loading) loading = i;
    }
    xSemaphoreGive(aheadLock);
    if (loading < 0 || waitedMs >= 5000) return -1;
    if (!waitStartUs) waitStartUs = esp_timer_get_time();
    if (xSemaphoreTake(aheadDone, pdMS_TO_TICKS(50)) != pdTRUE) waitedMs += 50;
  }
}

// ---- USB mass-storage callbacks (USB task) ------------------------------------------------
int32_t onRead(uint32_t lba, uint32_t offset, void *buffer, uint32_t bufsize) {
  if (cardMutex == nullptr || offset != 0 || bufsize % sectorSize != 0) return -1;
  if (writeFailed) return -1;
  // Reads must see everything the host has written so far.
  if (writesPending()) flushWrites();
  if (writeFailed || !sharingNow) return -1;

  uint8_t *dst = static_cast<uint8_t *>(buffer);
  uint32_t count = bufsize / sectorSize;

  // Already read ahead (or being read): serve it, and have the reader task fetch the
  // block after it while the host takes this one.
  int served = readFromAhead(lba, count, dst);
  if (served >= 0) {
    stats.readAheadHits++;
    stats.bytesToHost += bufsize;
    nextSequentialLba = lba + count;
    requestPrefetch(ahead[served].lba + ahead[served].count, served);
    return static_cast<int32_t>(bufsize);
  }

  int32_t result = -1;
  int loaded = -1;  // read-ahead buffer filled here, if any
  xSemaphoreTake(cardMutex, portMAX_DELAY);
  if (sharingNow) {
    bool ok = false;
    bool sequential = readAheadSectors > 0 && sectorSize == 512 && lba == nextSequentialLba &&
                      count <= readAheadSectors;
    if (sequential) {
      // Start of a sequential run: read a whole block into a free buffer and serve from it.
      xSemaphoreTake(aheadLock, portMAX_DELAY);
      for (int i = 0; i < AHEAD_BUFFERS; i++) {
        if (ahead[i].state != AheadState::Loading) {
          loaded = i;
          break;
        }
      }
      uint32_t fetch = readAheadSectors;
      if (lba + fetch > cardSectors) fetch = cardSectors - lba;
      if (fetch < count) fetch = count;
      uint32_t gen = readAheadGen;
      if (loaded >= 0) ahead[loaded].state = AheadState::Loading;  // keep the reader off it
      xSemaphoreGive(aheadLock);
      if (loaded >= 0) {
        AheadBuffer &b = ahead[loaded];
        uint64_t startUs = esp_timer_get_time();
        ok = transferWithRecovery(false, lba, b.data, fetch);
        stats.readUs += esp_timer_get_time() - startUs;
        if (ok) {
          stats.bytesRead += static_cast<uint64_t>(fetch) * sectorSize;
          memcpy(dst, b.data, bufsize);
        }
        xSemaphoreTake(aheadLock, portMAX_DELAY);
        b.lba = lba;
        b.count = fetch;
        b.gen = gen;
        b.state = (ok && gen == readAheadGen) ? AheadState::Ready : AheadState::Empty;
        if (b.state != AheadState::Ready) loaded = -1;
        xSemaphoreGive(aheadLock);
      }
    }
    if (!ok && !(sequential && loaded >= 0)) {
      uint64_t startUs = esp_timer_get_time();
      ok = transferWithRecovery(false, lba, dst, count);
      stats.readUs += esp_timer_get_time() - startUs;
      if (ok) stats.bytesRead += bufsize;
    }
    nextSequentialLba = lba + count;
    if (ok) {
      result = static_cast<int32_t>(bufsize);
      stats.bytesToHost += bufsize;
    }
  }
  xSemaphoreGive(cardMutex);
  // Outside the card mutex: the reader task needs it.
  if (result > 0 && loaded >= 0) requestPrefetch(ahead[loaded].lba + ahead[loaded].count, loaded);
  return result;
}

int32_t onWrite(uint32_t lba, uint32_t offset, uint8_t *buffer, uint32_t bufsize) {
  if (cardMutex == nullptr || offset != 0 || bufsize % sectorSize != 0) return -1;
  if (writeFailed || !acceptWrites) return -1;
  uint32_t count = bufsize / sectorSize;
  invalidateReadAhead();  // the read-ahead copies may now be out of date
  nextSequentialLba = UINT32_MAX;

  if (writeBufferSectors > 0 && sectorSize == 512 && count <= writeBufferSectors) {
    return bufferWrite(lba, buffer, count) ? static_cast<int32_t>(bufsize) : -1;
  }
  // No buffers (or an oversized request): write straight through, after anything buffered.
  flushWrites();
  int32_t result = -1;
  xSemaphoreTake(cardMutex, portMAX_DELAY);
  if (sharingNow && !writeFailed && transferWithRecovery(true, lba, buffer, count)) {
    result = static_cast<int32_t>(bufsize);
  }
  xSemaphoreGive(cardMutex);
  return result;
}

// The host's "eject" / "safely remove" arrives as a SCSI START STOP UNIT with
// load_eject set and start cleared. Everything buffered is written before it returns.
// The medium is reported "not present" from here on, before the answer goes back: the
// host checks the drive (TEST UNIT READY) right after ejecting it, and if that still saw
// "ready" - loop() hands the card back a little later, in stopSharing() - macOS took it
// for a newly inserted card, read the partition table, then failed to mount it once the
// card was back with the dashboard ("The disk you attached was not readable").
bool onStartStop(uint8_t /*powerCondition*/, bool start, bool loadEject) {
  if (loadEject && !start) {
    acceptWrites = false;
    flushWrites();
    mediaReady = false;
    mediaChanged = false;
    ejected = true;
  }
  return true;
}

// Registers the mass-storage interface during static initialisation: the Arduino core
// starts USB (ARDUINO_USB_CDC_ON_BOOT) before setup() runs, and an interface added later
// would be missing from the USB descriptor.
extern "C" uint16_t e46MscDescriptor(uint8_t *dst, uint8_t *itf) {
  uint8_t strIndex = tinyusb_add_string_descriptor("E46 Log drive");
  uint8_t ep = tinyusb_get_free_duplex_endpoint();
  TU_VERIFY(ep != 0);
  uint8_t descriptor[TUD_MSC_DESC_LEN] = {
      TUD_MSC_DESCRIPTOR(*itf, strIndex, ep, static_cast<uint8_t>(0x80 | ep), CFG_TUD_ENDPOINT_SIZE)};
  *itf += 1;
  memcpy(dst, descriptor, TUD_MSC_DESC_LEN);
  return TUD_MSC_DESC_LEN;
}

struct MscSetup {
  MscSetup() { tinyusb_enable_interface(USB_INTERFACE_MSC, TUD_MSC_DESC_LEN, e46MscDescriptor); }
} mscSetup;

void setMedia(bool ready, uint32_t blocks, uint16_t blockSize) {
  mscBlockCount = blocks;
  mscBlockSize = blockSize;
  if (ready && !mediaReady) mediaChanged = true;
  mediaReady = ready;
}

bool hostConnected() { return tud_mounted() && !tud_suspended(); }

void startSharing() {
  // Wait for the Wi-Fi download page to finish with the card first (it holds the gate
  // for the length of each request); loop() simply retries on its next pass.
  if (!logger->lockCard(0)) return;

  xSemaphoreTake(cardMutex, portMAX_DELAY);
  size_t sectors = SDCARD.numSectors();
  size_t size = SDCARD.sectorSize();
  if (sectors == 0 || size == 0) {
    xSemaphoreGive(cardMutex);
    logger->unlockCard();
    Serial.println("USB drive: card not available, not sharing.");
    return;
  }
  sectorSize = static_cast<uint32_t>(size);
  cardSectors = static_cast<uint32_t>(sectors);
  cardDrive = findCardDrive();
  if (cardDrive == NO_DRIVE) {
    Serial.println("USB drive: multi-block transfers unavailable, using single sectors (slow).");
  }
  writeFailed = false;
  preEraseRejected = false;
  sideNextLba = UINT32_MAX;
  sideRunSectors = 0;
  invalidateReadAhead();
  nextSequentialLba = UINT32_MAX;
  logger->setUsbShared(true);
  setMedia(true, static_cast<uint32_t>(sectors), static_cast<uint16_t>(size));
  sharingNow = true;
  reported = stats;  // the first report covers this session only
  lastReportMs = millis();
  acceptWrites = true;
  xSemaphoreGive(cardMutex);
  Serial.printf("USB drive: card shared with the USB host (%u sectors, %lu KB write buffers, "
                "2 x %lu KB read-ahead).\n",
                static_cast<unsigned>(sectors),
                static_cast<unsigned long>(writeBufferSectors * sectorSize / 1024),
                static_cast<unsigned long>(readAheadSectors * sectorSize / 1024));
}

void stopSharing() {
  // No new writes from here on; anything the host wrote that is still in RAM goes to the
  // card first - also when the cable was pulled, since the data is still here.
  acceptWrites = false;
  flushWrites();

  // Once sharingNow is false (set under the mutex), the USB callbacks no longer touch
  // the card, so it is safe to remount it afterwards.
  xSemaphoreTake(cardMutex, portMAX_DELAY);
  sharingNow = false;
  invalidateReadAhead();
  setMedia(false, 0, 512);
  xSemaphoreGive(cardMutex);

  // The host may have added, changed or deleted files; remount so the local file system
  // does not work from stale cached directory/FAT data.
  logger->remount();
  logger->setUsbShared(false);
  logger->unlockCard();  // taken in startSharing(); the Wi-Fi page may use the card again
  Serial.println("USB drive: card returned to the dashboard.");
}

// Cache-line aligned and DMA-capable, so the SDMMC host reads and writes these buffers
// directly instead of bouncing them through a small internal buffer.
void *allocPsram(size_t bytes) {
  return heap_caps_aligned_alloc(64, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
}
}  // namespace

void UsbDrive::begin(SdLogger &sdLogger) {
  logger = &sdLogger;
  cardMutex = xSemaphoreCreateMutex();

  // Buffers sized for 512-byte sectors (every SD card); requests for other sizes simply
  // bypass them (bufferWrite/read-ahead are skipped when the counts don't fit).
  uint32_t bufferSectors = USB_DRIVE_WRITE_BUFFER_KB * 1024 / 512;
  bool buffersOk = bufferSectors > 0;
  for (int i = 0; i < WRITE_BUFFERS && buffersOk; i++) {
    writeBuffers[i].data = static_cast<uint8_t *>(allocPsram(bufferSectors * 512));
    buffersOk = writeBuffers[i].data != nullptr;
  }
  bufferLock = xSemaphoreCreateMutex();
  freeBuffers = xSemaphoreCreateCounting(WRITE_BUFFERS, WRITE_BUFFERS);
  flushLock = xSemaphoreCreateMutex();
  writeQueue = xQueueCreate(WRITE_BUFFERS, sizeof(int));
  buffersOk = buffersOk && bufferLock != nullptr && freeBuffers != nullptr &&
              flushLock != nullptr && writeQueue != nullptr;
  // Core 0: loop() (display, buses) runs on core 1. The SPI driver keeps the CPU busy for
  // the length of each card transfer.
  if (buffersOk && xTaskCreatePinnedToCore(writerTask, "usb_drive_wr", 6144, nullptr, 2,
                                           nullptr, 0) == pdPASS) {
    writeBufferSectors = bufferSectors;
    uint32_t align = USB_DRIVE_WRITE_ALIGN_KB * 1024 / 512;
    alignSectors = align < bufferSectors ? align : bufferSectors;
  } else {
    Serial.println("USB drive: write buffers unavailable, writing straight through (slower).");
  }

  uint32_t aheadSectors = USB_DRIVE_READ_AHEAD_KB * 1024 / 512;
  bool aheadOk = aheadSectors > 0;
  for (int i = 0; i < AHEAD_BUFFERS && aheadOk; i++) {
    ahead[i].data = static_cast<uint8_t *>(allocPsram(aheadSectors * 512));
    aheadOk = ahead[i].data != nullptr;
  }
  aheadLock = xSemaphoreCreateMutex();
  aheadDone = xSemaphoreCreateBinary();
  aheadQueue = xQueueCreate(AHEAD_BUFFERS, sizeof(int));
  aheadOk = aheadOk && aheadLock != nullptr && aheadDone != nullptr && aheadQueue != nullptr;
  // Same core and priority as the writer; card reads only run while the USB task waits
  // for the host anyway.
  if (aheadOk && xTaskCreatePinnedToCore(readerTask, "usb_drive_rd", 6144, nullptr, 2,
                                         nullptr, 0) == pdPASS) {
    readAheadSectors = aheadSectors;
  } else {
    aheadQueue = nullptr;  // requestPrefetch() does nothing
    Serial.println("USB drive: read-ahead unavailable, reading 4 KB at a time (slower).");
  }
}

namespace {
float megabytes(uint64_t bytes) { return static_cast<float>(bytes) / (1024.0f * 1024.0f); }

// One report per USB_DRIVE_STATS_INTERVAL_MS while data moved; silent when idle.
void reportStats() {
  if (!USB_DRIVE_STATS) return;
  uint32_t now = millis();
  if (now - lastReportMs < USB_DRIVE_STATS_INTERVAL_MS) return;
  float secs = static_cast<float>(now - lastReportMs) / 1000.0f;
  lastReportMs = now;
  DriveStats s = stats;
  DriveStats d;
  d.bytesFromHost = s.bytesFromHost - reported.bytesFromHost;
  d.bytesWritten = s.bytesWritten - reported.bytesWritten;
  d.writeUs = s.writeUs - reported.writeUs;
  d.writes = s.writes - reported.writes;
  d.submitFull = s.submitFull - reported.submitFull;
  d.submitJump = s.submitJump - reported.submitJump;
  d.submitIdle = s.submitIdle - reported.submitIdle;
  d.submitForced = s.submitForced - reported.submitForced;
  d.usbWaitUs = s.usbWaitUs - reported.usbWaitUs;
  d.bytesToHost = s.bytesToHost - reported.bytesToHost;
  d.bytesRead = s.bytesRead - reported.bytesRead;
  d.readUs = s.readUs - reported.readUs;
  d.readAheadHits = s.readAheadHits - reported.readAheadHits;
  d.sideWrites = s.sideWrites - reported.sideWrites;
  d.sideBytes = s.sideBytes - reported.sideBytes;
  d.submitAligned = s.submitAligned - reported.submitAligned;
  d.prefetches = s.prefetches - reported.prefetches;
  d.usbReadWaitUs = s.usbReadWaitUs - reported.usbReadWaitUs;
  reported = s;
  if (d.bytesFromHost == 0 && d.bytesWritten == 0 && d.bytesToHost == 0) return;

  // 4 data lines: half a byte per clock.
  float spiBytesPerSec = static_cast<float>(logger->busKhz()) * 1000.0f / 2.0f;
  if (d.bytesFromHost > 0 || d.bytesWritten > 0) {
    float writeSecs = static_cast<float>(d.writeUs) / 1e6f;
    float busSecs = spiBytesPerSec > 0 ? static_cast<float>(d.bytesWritten) / spiBytesPerSec : 0;
    Serial.printf("USB drive stats (%.1f s): host wrote %.2f MB (%.2f MB/s). Card: %lu writes, "
                  "avg %.0f KB, %.2f MB/s while writing, busy %.0f %% of the time; data on the "
                  "SD bus is %.0f %% of the write time (4-bit, %lu MHz, bus limit %.1f MB/s).\n",
                  secs, megabytes(d.bytesFromHost), megabytes(d.bytesFromHost) / secs,
                  static_cast<unsigned long>(d.writes),
                  d.writes ? static_cast<float>(d.bytesWritten) / d.writes / 1024.0f : 0.0f,
                  writeSecs > 0 ? megabytes(d.bytesWritten) / writeSecs : 0.0f,
                  100.0f * writeSecs / secs, writeSecs > 0 ? 100.0f * busSecs / writeSecs : 0.0f,
                  static_cast<unsigned long>(logger->busKhz() / 1000),
                  spiBytesPerSec / (1024.0f * 1024.0f));
    Serial.printf("USB drive stats: buffers written when full %lu, at an aligned boundary %lu, "
                  "on a jump %lu, idle %lu, forced %lu; USB waited %.1f s for a free buffer; "
                  "%lu side writes (%.0f KB); pre-erase hints %s, %lu sent so far.\n",
                  static_cast<unsigned long>(d.submitFull),
                  static_cast<unsigned long>(d.submitAligned),
                  static_cast<unsigned long>(d.submitJump), static_cast<unsigned long>(d.submitIdle),
                  static_cast<unsigned long>(d.submitForced), static_cast<float>(d.usbWaitUs) / 1e6f,
                  static_cast<unsigned long>(d.sideWrites), static_cast<float>(d.sideBytes) / 1024.0f,
                  !USB_DRIVE_PRE_ERASE || !USB_DRIVE_HAVE_APP_CMD ? "off"
                  : preEraseRejected                             ? "rejected by the card"
                                                                 : "on",
                  static_cast<unsigned long>(preEraseSent));
  }
  if (d.bytesToHost > 0) {
    float readSecs = static_cast<float>(d.readUs) / 1e6f;
    Serial.printf("USB drive stats (%.1f s): host read %.2f MB (%.2f MB/s). Card: read %.2f MB "
                  "at %.2f MB/s, busy %.0f %% of the time; %lu requests served from read-ahead, "
                  "%lu blocks read in the background, USB waited %.1f s for them.\n",
                  secs, megabytes(d.bytesToHost), megabytes(d.bytesToHost) / secs,
                  megabytes(d.bytesRead), readSecs > 0 ? megabytes(d.bytesRead) / readSecs : 0.0f,
                  100.0f * readSecs / secs, static_cast<unsigned long>(d.readAheadHits),
                  static_cast<unsigned long>(d.prefetches),
                  static_cast<float>(d.usbReadWaitUs) / 1e6f);
  }
}
}  // namespace

void UsbDrive::update() {
  if (logger == nullptr || cardMutex == nullptr) return;
  if (sharingNow) reportStats();

  bool connected = hostConnected();
  if (!connected) ejected = false;  // a fresh connection may share again

  bool want = connected && !ejected && logger->cardPresent() && !logger->isLogging();
  if (want && !sharingNow) {
    startSharing();  // fails while the video page holds the card...
  } else if (!want && sharingNow) {
    // Logged here, not in the USB callback: printing to the USB console from the USB
    // task could wait on itself.
    if (ejected) Serial.println("USB drive: ejected by the host.");
    stopSharing();
  }
  logger->setUsbWaiting(want && !sharingNow);  // ...which then lets go of it (video_player)
}

bool UsbDrive::sharing() const { return sharingNow; }

bool UsbDrive::hostPresent() const { return hostConnected(); }

// ---- TinyUSB mass-storage callbacks (USB task) -------------------------------------------
// Every command gets a definite answer; none returns "busy" (see the note at the top).
namespace {
// "Not ready": medium not present, or (once, after the card comes back) medium changed.
bool notReady(uint8_t lun) {
  if (!mediaReady) {
    tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3A, 0x00);  // MEDIUM NOT PRESENT
    return true;
  }
  if (mediaChanged) {
    mediaChanged = false;
    tud_msc_set_sense(lun, SCSI_SENSE_UNIT_ATTENTION, 0x28, 0x00);  // MEDIUM MAY HAVE CHANGED
    return true;
  }
  return false;
}

void copyField(uint8_t *dst, const char *src, size_t len) {
  memset(dst, ' ', len);
  memcpy(dst, src, strnlen(src, len));
}
}  // namespace

extern "C" {
uint8_t tud_msc_get_maxlun_cb(void) { return 1; }

void tud_msc_inquiry_cb(uint8_t, uint8_t vendorId[8], uint8_t productId[16], uint8_t productRev[4]) {
  copyField(vendorId, "E46DASH", 8);
  copyField(productId, "Log drive", 16);
  copyField(productRev, "2.0", 4);
}

bool tud_msc_test_unit_ready_cb(uint8_t lun) { return !notReady(lun); }

void tud_msc_capacity_cb(uint8_t, uint32_t *blockCount, uint16_t *blockSize) {
  *blockCount = mediaReady ? mscBlockCount : 0;
  *blockSize = mscBlockSize;
}

bool tud_msc_start_stop_cb(uint8_t, uint8_t powerCondition, bool start, bool loadEject) {
  return onStartStop(powerCondition, start, loadEject);
}

int32_t tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset, void *buffer, uint32_t bufsize) {
  if (notReady(lun)) return -1;
  int32_t n = onRead(lba, offset, buffer, bufsize);
  if (n < 0 && mediaReady) tud_msc_set_sense(lun, SCSI_SENSE_MEDIUM_ERROR, 0x11, 0x00);  // read error
  if (n < 0 && !mediaReady) tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3A, 0x00);
  return n < 0 ? -1 : n;
}

int32_t tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset, uint8_t *buffer, uint32_t bufsize) {
  if (notReady(lun)) return -1;
  int32_t n = onWrite(lba, offset, buffer, bufsize);
  if (n < 0 && mediaReady) tud_msc_set_sense(lun, SCSI_SENSE_MEDIUM_ERROR, 0x0C, 0x00);  // write error
  if (n < 0 && !mediaReady) tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3A, 0x00);
  return n < 0 ? -1 : n;
}

bool tud_msc_is_writable_cb(uint8_t) { return true; }

int32_t tud_msc_scsi_cb(uint8_t lun, uint8_t const scsiCmd[16], void *, uint16_t) {
  if (scsiCmd[0] == SCSI_CMD_PREVENT_ALLOW_MEDIUM_REMOVAL) return 0;  // nothing to lock
  if (notReady(lun)) return -1;
  tud_msc_set_sense(lun, SCSI_SENSE_ILLEGAL_REQUEST, 0x20, 0x00);  // invalid command
  return -1;
}
}  // extern "C"
