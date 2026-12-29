#include "firmware_update.h"

#include <Update.h>

#include "esp_heap_caps.h"
#include <string.h>

#include "fw_signing_key.h"
#include "mbedtls/pk.h"
#include "mbedtls/sha256.h"
#if defined(MBEDTLS_PSA_CRYPTO_C)
#include "psa/crypto.h"
#endif
#include "sd_logger.h"

#if __has_include("git_version.h")
#include "git_version.h"
#endif
#ifndef EAM_VERSION_STR
#define EAM_VERSION_STR "0.0.0-unknown"
#endif
#ifndef EAM_VERSION_NUM
#define EAM_VERSION_NUM 0UL
#endif
#ifndef EAM_OFFICIAL_BUILD
#define EAM_OFFICIAL_BUILD 0
#endif
#ifndef EAM_PIOENV
#define EAM_PIOENV "unknown"
#endif

FirmwareUpdate firmwareUpdate;

namespace {

constexpr const char *FIRMWARE_DIR = "/firmware";
constexpr uint8_t MAGIC[8] = {'E', 'A', 'M', 'F', 'W', 0, 1, 0};
constexpr size_t HEAD_SIZE = 60;   // magic, header length, number, version, git, count
constexpr size_t ENTRY_SIZE = 64;  // environment, offset, size, SHA-256
constexpr uint32_t MAX_IMAGES = 16;
constexpr uint32_t MAX_SIG = 80;   // DER ECDSA P-256 is at most 72 bytes
constexpr uint32_t CARD_LOCK_MS = 3000;
constexpr size_t CHUNK = 16 * 1024;
static_assert(FIRMWARE_HEADER_MAX >= HEAD_SIZE + ENTRY_SIZE * MAX_IMAGES + 4 + MAX_SIG, "header buffer");

uint32_t le32(const uint8_t *p) {
  return static_cast<uint32_t>(p[0]) | static_cast<uint32_t>(p[1]) << 8 |
         static_cast<uint32_t>(p[2]) << 16 | static_cast<uint32_t>(p[3]) << 24;
}

bool endsWithNoCase(const char *s, const char *suffix) {
  size_t n = strlen(s), m = strlen(suffix);
  return n >= m && strcasecmp(s + n - m, suffix) == 0;
}

// The signature over the header, with the public key built into the firmware.
bool signatureOk(const uint8_t *header, size_t headerLen, const uint8_t *sig, size_t sigLen) {
  if (FW_SIGNING_PUBLIC_KEY[0] == '\0') return false;  // no key yet (make keygen)
#if defined(MBEDTLS_PSA_CRYPTO_C)
  psa_crypto_init();  // needed by mbedtls 3.x where PSA backs the legacy API; harmless otherwise
#endif
  uint8_t hash[32];
  if (mbedtls_sha256(header, headerLen, hash, 0) != 0) return false;
  mbedtls_pk_context pk;
  mbedtls_pk_init(&pk);
  bool ok = mbedtls_pk_parse_public_key(&pk, reinterpret_cast<const unsigned char *>(FW_SIGNING_PUBLIC_KEY),
                                        sizeof(FW_SIGNING_PUBLIC_KEY)) == 0 &&
            mbedtls_pk_verify(&pk, MBEDTLS_MD_SHA256, hash, sizeof(hash), sig, sigLen) == 0;
  mbedtls_pk_free(&pk);
  return ok;
}

// Holds a shared use of the card for one scan (SdLogger::lockCardShared()).
struct SharedCard {
  SdLogger &card;
  bool ok;
  explicit SharedCard(SdLogger &c) : card(c), ok(c.lockCardShared(CARD_LOCK_MS)) {}
  ~SharedCard() {
    if (ok) card.unlockCardShared();
  }
};

}  // namespace

const char *FirmwareUpdate::runningVersion() { return EAM_VERSION_STR; }
uint32_t FirmwareUpdate::runningNumber() { return EAM_VERSION_NUM; }
const char *FirmwareUpdate::variant() { return EAM_PIOENV; }
bool FirmwareUpdate::officialBuild() { return EAM_OFFICIAL_BUILD != 0; }

// Checks a release's signed header held in memory: the file's first `len` bytes, exactly up
// to the end of the signature. Format, signature, then the entry for this unit's environment.
// Fills the version and the image's place, size and SHA-256; `why` says what's wrong.
bool FirmwareUpdate::checkHeader(const uint8_t *buf, size_t len, uint32_t &number, char *version,
                                 uint32_t &offset, uint32_t &size, uint8_t sha[32],
                                 const char *&why) {
  if (len < HEAD_SIZE + 4 || memcmp(buf, MAGIC, sizeof(MAGIC)) != 0) {
    why = "not an EAM firmware file";
    return false;
  }
  uint32_t headerLen = le32(buf + 8);
  uint32_t count = le32(buf + 56);
  if (count == 0 || count > MAX_IMAGES || headerLen != HEAD_SIZE + ENTRY_SIZE * count) {
    why = "unknown file format";
    return false;
  }
  if (len < headerLen + 4) {
    why = "file too short";
    return false;
  }
  uint32_t sigLen = le32(buf + headerLen);
  if (sigLen == 0 || sigLen > MAX_SIG || len != headerLen + 4 + sigLen) {
    why = "no signature";
    return false;
  }
  if (FW_SIGNING_PUBLIC_KEY[0] == '\0') {
    why = "this firmware has no update key (make keygen)";
    return false;
  }
  if (!signatureOk(buf, headerLen, buf + headerLen + 4, sigLen)) {
    why = "signature doesn't match - not an official CNEST file, or damaged";
    return false;
  }
  number = le32(buf + 12);
  memcpy(version, buf + 16, 23);
  version[23] = '\0';
  for (uint32_t i = 0; i < count; i++) {
    const uint8_t *e = buf + HEAD_SIZE + i * ENTRY_SIZE;
    char name[25];
    memcpy(name, e, 24);
    name[24] = '\0';
    if (strcmp(name, variant()) != 0) continue;
    offset = le32(e + 24);
    size = le32(e + 28);
    memcpy(sha, e + 32, 32);
    if (size == 0 || offset < len) {
      why = "file damaged";
      return false;
    }
    return true;
  }
  why = "no image for this unit's board / display";
  return false;
}

// Reads one file's signed header and checks it (checkHeader), and that the image fits in
// the file.
bool FirmwareUpdate::check(fs::File &f, uint32_t &number, char *version, uint32_t &offset,
                           uint32_t &size, uint8_t sha[32], const char *&why) {
  static uint8_t header[FIRMWARE_HEADER_MAX];
  const size_t fileSize = f.size();
  if (f.read(header, HEAD_SIZE) != HEAD_SIZE || memcmp(header, MAGIC, sizeof(MAGIC)) != 0) {
    why = "not an EAM firmware file";
    return false;
  }
  uint32_t headerLen = le32(header + 8);
  uint32_t count = le32(header + 56);
  if (count == 0 || count > MAX_IMAGES || headerLen != HEAD_SIZE + ENTRY_SIZE * count) {
    why = "unknown file format";
    return false;
  }
  if (f.read(header + HEAD_SIZE, headerLen - HEAD_SIZE + 4) != headerLen - HEAD_SIZE + 4) {
    why = "file too short";
    return false;
  }
  uint32_t sigLen = le32(header + headerLen);
  if (sigLen == 0 || sigLen > MAX_SIG || f.read(header + headerLen + 4, sigLen) != sigLen) {
    why = "no signature";
    return false;
  }
  if (!checkHeader(header, headerLen + 4 + sigLen, number, version, offset, size, sha, why)) {
    return false;
  }
  if (offset > fileSize || size > fileSize - offset) {
    why = "file truncated";
    return false;
  }
  return true;
}

bool FirmwareUpdate::scan(SdLogger &card, bool includeSkipped) {
  _available = false;
  if (!card.cardPresent()) return false;
  SharedCard lock(card);
  if (!lock.ok) return false;
  fs::File dir = card.cardFs().open(FIRMWARE_DIR);
  if (!dir || !dir.isDirectory()) return false;
  uint32_t best = 0;
  for (fs::File f = dir.openNextFile(); f; f = dir.openNextFile()) {
    if (f.isDirectory() || !endsWithNoCase(f.name(), ".eamfw")) continue;
    uint32_t number = 0, offset = 0, size = 0;
    char version[24];
    uint8_t sha[32];
    const char *why = "";
    String path = String(FIRMWARE_DIR) + "/" + f.name();
    if (!check(f, number, version, offset, size, sha, why)) {
      Serial.printf("Update: %s skipped - %s.\n", path.c_str(), why);
      continue;
    }
    if (number <= runningNumber()) {
      Serial.printf("Update: %s is version %s - not newer than %s.\n", path.c_str(), version,
                    runningVersion());
      continue;
    }
    if (!includeSkipped && skipped(number)) {
      Serial.printf("Update: %s (version %s) - \"Not now\" chosen, not offered again.\n",
                    path.c_str(), version);
      continue;
    }
    if (number <= best) continue;
    best = number;
    _number = number;
    _offset = offset;
    _size = size;
    memcpy(_sha, sha, sizeof(_sha));
    strlcpy(_version, version, sizeof(_version));
    strlcpy(_path, path.c_str(), sizeof(_path));
    _available = true;
  }
  if (_available) {
    Serial.printf("Update: %s - version %s for %s (running %s).\n", _path, _version, variant(),
                  runningVersion());
  }
  return _available;
}

bool FirmwareUpdate::install(SdLogger &card, void (*progress)(uint8_t percent)) {
  _error = "";
  if (!_available) {
    _error = "No update file";
    return false;
  }
  if (!card.lockCard(CARD_LOCK_MS)) {
    _error = "SD card busy";
    return false;
  }
  bool ok = false;
  fs::File f = card.cardFs().open(_path, FILE_READ);
  // Check the file again: it may have been swapped since the scan.
  uint32_t number = 0, offset = 0, size = 0;
  char version[24];
  uint8_t sha[32];
  const char *why = "";
  if (!f) {
    _error = "Can't open the update file";
  } else if (!check(f, number, version, offset, size, sha, why) || number != _number ||
             offset != _offset || size != _size || memcmp(sha, _sha, sizeof(sha)) != 0) {
    _error = "Update file changed - check the card";
  } else if (!f.seek(offset)) {
    _error = "Can't read the update file";
  } else if (!Update.begin(size, U_FLASH)) {
    _error = "Not enough room for the update";
    Serial.printf("Update: begin failed - %s\n", Update.errorString());
  } else {
    // Taken only for the install: internal RAM is tight (the H.264 decoder needs it).
    size_t chunk = CHUNK;
    uint8_t *buf = static_cast<uint8_t *>(heap_caps_malloc(chunk, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (buf == nullptr) {
      chunk = 4096;
      buf = static_cast<uint8_t *>(heap_caps_malloc(chunk, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    if (buf == nullptr) {
      Update.abort();
      _error = "Not enough memory - restart the unit and try again";
      card.unlockCard();
      f.close();
      return false;
    }
    mbedtls_sha256_context ctx;
    mbedtls_sha256_init(&ctx);
    mbedtls_sha256_starts(&ctx, 0);
    uint32_t done = 0;
    uint8_t shown = 255;
    while (done < size) {
      size_t want = size - done < chunk ? size - done : chunk;
      size_t got = f.read(buf, want);
      if (got != want) {
        _error = "SD card read error";
        break;
      }
      mbedtls_sha256_update(&ctx, buf, got);
      if (Update.write(buf, got) != got) {
        _error = "Flash write error";
        Serial.printf("Update: write failed - %s\n", Update.errorString());
        break;
      }
      done += got;
      uint8_t percent = static_cast<uint8_t>(static_cast<uint64_t>(done) * 100 / size);
      if (progress != nullptr && percent != shown) {
        shown = percent;
        progress(percent);
      }
      vTaskDelay(1);  // let the idle task (watchdog) and Wi-Fi/Bluetooth run
    }
    uint8_t got[32];
    mbedtls_sha256_finish(&ctx, got);
    mbedtls_sha256_free(&ctx);
    heap_caps_free(buf);
    if (done != size) {
      Update.abort();
    } else if (memcmp(got, _sha, sizeof(got)) != 0) {
      _error = "Image check failed - copy the file again";
      Update.abort();
    } else if (!Update.end()) {  // ESP-IDF's image check, then switches the boot slot
      _error = "Image rejected by the bootloader check";
      Serial.printf("Update: end failed - %s\n", Update.errorString());
    } else {
      ok = true;
    }
  }
  if (f) f.close();
  if (ok) {
    // Mark the file used so it isn't offered again (and the card shows what happened).
    String done = String(_path) + ".installed";
    card.cardFs().remove(done);
    if (!card.cardFs().rename(_path, done)) Serial.println("Update: couldn't rename the file.");
    Serial.printf("Update: version %s installed - restarting.\n", _version);
    _available = false;
  } else {
    Serial.printf("Update: %s failed - %s.\n", _path, _error);
  }
  card.unlockCard();
  return ok;
}

// --- Over Bluetooth (FirmwareStream) ------------------------------------------------------

bool FirmwareStream::begin(uint32_t headerLen, uint32_t imageSize, const char *&why) {
  abort();
  if (headerLen < HEAD_SIZE + 4 || headerLen > FIRMWARE_HEADER_MAX || imageSize == 0) {
    why = "Not an EAM firmware file";
    return false;
  }
  if (Update.isRunning()) {
    why = "Another update is running";
    return false;
  }
  _header = static_cast<uint8_t *>(heap_caps_malloc(FIRMWARE_HEADER_MAX, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  _block = static_cast<uint8_t *>(heap_caps_malloc(BLOCK, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (_header == nullptr || _block == nullptr) {
    release();
    why = "Not enough memory - restart the unit and try again";
    return false;
  }
  _headerLen = headerLen;
  _imageSize = imageSize;
  _received = 0;
  _blockLen = 0;
  _version[0] = '\0';
  _running = true;
  _flashing = false;
  return true;
}

bool FirmwareStream::write(const uint8_t *data, size_t len, const char *&why) {
  if (!_running) {
    why = "No update started";
    return false;
  }
  if (len > total() - _received) {
    why = "More data than announced";
    abort();
    return false;
  }
  // The signed header first: collected, then checked before anything goes to flash.
  if (_received < _headerLen) {
    size_t n = _headerLen - _received < len ? _headerLen - _received : len;
    memcpy(_header + _received, data, n);
    _received += n;
    data += n;
    len -= n;
    if (_received == _headerLen && !startImage(why)) {
      abort();
      return false;
    }
  }
  // The image: collected into blocks, each hashed and written whole (as from the card).
  while (len > 0) {
    size_t n = BLOCK - _blockLen < len ? BLOCK - _blockLen : len;
    memcpy(_block + _blockLen, data, n);
    _blockLen += n;
    _received += n;
    data += n;
    len -= n;
    if ((_blockLen == BLOCK || _received == total()) && !flushBlock(why)) {
      abort();
      return false;
    }
  }
  return true;
}

bool FirmwareStream::flushBlock(const char *&why) {
  if (_blockLen == 0) return true;
  mbedtls_sha256_update(static_cast<mbedtls_sha256_context *>(_sha), _block, _blockLen);
  if (Update.write(_block, _blockLen) != _blockLen) {
    Serial.printf("Update: write failed - %s\n", Update.errorString());
    why = "Flash write error";
    return false;
  }
  _blockLen = 0;
  return true;
}

bool FirmwareStream::startImage(const char *&why) {
  uint32_t number = 0, offset = 0, size = 0;
  if (!FirmwareUpdate::checkHeader(_header, _headerLen, number, _version, offset, size, _want,
                                   why)) {
    return false;
  }
  if (size != _imageSize) {
    why = "Image is not this unit's";
    return false;
  }
  if (number <= FirmwareUpdate::runningNumber()) {
    why = "Not newer than the running firmware";
    return false;
  }
  if (!Update.begin(size, U_FLASH)) {
    Serial.printf("Update: begin failed - %s\n", Update.errorString());
    why = "Not enough room for the update";
    return false;
  }
  static mbedtls_sha256_context ctx;
  mbedtls_sha256_init(&ctx);
  mbedtls_sha256_starts(&ctx, 0);
  _sha = &ctx;
  _flashing = true;
  Serial.printf("Update: receiving version %s for %s over Bluetooth (%lu bytes).\n", _version,
                FirmwareUpdate::variant(), static_cast<unsigned long>(size));
  return true;
}

bool FirmwareStream::end(const char *&why) {
  if (!_running || !_flashing || _received != total()) {
    why = "Update incomplete";
    abort();
    return false;
  }
  uint8_t got[32];
  auto *ctx = static_cast<mbedtls_sha256_context *>(_sha);
  mbedtls_sha256_finish(ctx, got);
  mbedtls_sha256_free(ctx);
  _sha = nullptr;
  _flashing = false;
  _running = false;
  release();
  if (memcmp(got, _want, sizeof(got)) != 0) {
    char a[65], b[65];
    for (int i = 0; i < 32; i++) {
      snprintf(a + 2 * i, 3, "%02x", _want[i]);
      snprintf(b + 2 * i, 3, "%02x", got[i]);
    }
    Serial.printf("Update: image SHA-256 mismatch\n  expected %s\n  received %s\n", a, b);
    Update.abort();
    why = "Image check failed - try again";
    return false;
  }
  if (!Update.end()) {  // ESP-IDF's image check, then switches the boot slot
    Serial.printf("Update: end failed - %s\n", Update.errorString());
    why = "Image rejected by the bootloader check";
    return false;
  }
  Serial.printf("Update: version %s installed over Bluetooth.\n", _version);
  return true;
}

void FirmwareStream::abort() {
  if (_flashing) {
    Update.abort();
    if (_sha != nullptr) mbedtls_sha256_free(static_cast<mbedtls_sha256_context *>(_sha));
  }
  _sha = nullptr;
  _flashing = false;
  _running = false;
  _blockLen = 0;
  release();
}

void FirmwareStream::release() {
  heap_caps_free(_header);  // null is fine
  heap_caps_free(_block);
  _header = nullptr;
  _block = nullptr;
}
