// Firmware updates from the SD card.
//
// A release (`make release`, scripts/make_release.py) is one signed .eamfw file holding an
// app image for every PlatformIO environment (chip revision x display panel). Copied into
// the card's /firmware folder, it is found at boot or when the card is inserted; the unit
// asks before installing (Settings > FIRMWARE UPDATE) and then:
//   1. checks the file's signature (ECDSA P-256, public key in fw_signing_key.h) over the
//      header, which lists each image's size and SHA-256;
//   2. picks the image for its own environment (EAM_PIOENV) - only if the version number is
//      higher than the running firmware's;
//   3. writes it to the spare app slot (app0/app1 in default_16MB.csv) while hashing it,
//      and switches to that slot only if the hash matches and ESP-IDF's own image check
//      passes. The running firmware stays untouched until then, so power lost part-way just
//      leaves the old version, and the update can run again;
//   4. renames the file to *.installed and restarts.
#pragma once

#include <Arduino.h>
#include <FS.h>

// The signed header of a release: up to 16 images, plus the signature.
constexpr size_t FIRMWARE_HEADER_MAX = 60 + 64 * 16 + 4 + 80;

class SdLogger;

class FirmwareUpdate {
 public:
  // Looks in /firmware on the mounted card for the newest valid file for this unit that is
  // newer than the running firmware. Returns true if there is one (see version()). Files
  // that are corrupt, unsigned, for another unit or not newer are skipped (serial log).
  // A version the driver chose "Not now" for is left out unless includeSkipped (the
  // "Check SD card for update" option asks for it on purpose).
  bool scan(SdLogger &card, bool includeSkipped = false);

  bool available() const { return _available; }
  const char *version() const { return _version; }  // "2.1.0" of the file found
  const char *path() const { return _path; }

  // "Not now": don't offer this version again by itself until the card is taken out and
  // put back (clearSkip()) or the next power-on.
  void skip() { _skippedNumber = _number; _available = false; }
  void clearSkip() { _skippedNumber = 0; }
  bool skipped(uint32_t number) const { return number != 0 && number == _skippedNumber; }

  // Installs the file scan() found. progress(percent) is called as it goes (0-100). On
  // success the file is renamed and true returned: the caller restarts. On failure, false
  // with a short reason in error(); the running firmware is unchanged.
  bool install(SdLogger &card, void (*progress)(uint8_t percent));
  const char *error() const { return _error; }

  // Running firmware: version text and number (git_version.h) and environment.
  static const char *runningVersion();
  static uint32_t runningNumber();
  static const char *variant();
  // CNEST's release (`make release`), not a build of someone's own: only releases take
  // updates from the phone app (the app leaves custom builds alone).
  static bool officialBuild();

  // Checks a release's signed header in memory: the file's first `len` bytes, up to the end
  // of the signature. Fills this unit's image's place in the file, size and SHA-256.
  static bool checkHeader(const uint8_t *buf, size_t len, uint32_t &number, char *version,
                          uint32_t &offset, uint32_t &size, uint8_t sha[32], const char *&why);

 private:
  bool check(fs::File &f, uint32_t &number, char *version, uint32_t &offset, uint32_t &size,
             uint8_t sha[32], const char *&why);

  bool _available = false;
  char _path[96] = "";
  char _version[24] = "";
  uint32_t _number = 0;
  uint32_t _offset = 0;
  uint32_t _size = 0;
  uint8_t _sha[32] = {};
  uint32_t _skippedNumber = 0;
  const char *_error = "";
};

extern FirmwareUpdate firmwareUpdate;

// An update arriving piece by piece - from the phone app over Bluetooth (nav_ble.cpp): the
// release's signed header (exactly as at the start of the .eamfw file), then the image for
// this unit. Nothing is written to flash until the header's signature checks out and names
// a newer version with an image of the announced size for this unit; the image goes to the
// spare app slot while it is hashed, and end() switches to it only if the hash matches -
// the same checks as an update from the SD card.
class FirmwareStream {
 public:
  // Starts a transfer of headerLen + imageSize bytes (any earlier one is abandoned).
  bool begin(uint32_t headerLen, uint32_t imageSize, const char *&why);
  // The next bytes, in order. False (with why) on failure: the transfer is over.
  bool write(const uint8_t *data, size_t len, const char *&why);
  // Once all bytes are in: checks the image and switches the boot slot. The caller restarts.
  bool end(const char *&why);
  void abort();

  bool running() const { return _running; }
  bool complete() const { return _running && _received == total(); }
  uint32_t received() const { return _received; }
  uint32_t total() const { return _headerLen + _imageSize; }
  const char *version() const { return _version; }  // "" until the header is checked

 private:
  bool startImage(const char *&why);
  bool flushBlock(const char *&why);
  void release();  // gives the buffers back

  bool _running = false;
  bool _flashing = false;
  uint32_t _headerLen = 0;
  uint32_t _imageSize = 0;
  uint32_t _received = 0;
  // Internal RAM, only while a transfer runs (it's tight: the H.264 decoder needs it).
  static constexpr size_t BLOCK = 4096;
  uint8_t *_header = nullptr;  // FIRMWARE_HEADER_MAX
  uint8_t *_block = nullptr;   // BLOCK: image bytes waiting to be hashed and written
  size_t _blockLen = 0;
  uint8_t _want[32] = {};
  char _version[24] = "";
  void *_sha = nullptr;  // mbedtls_sha256_context while flashing
};
