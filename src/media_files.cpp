#include "media_files.h"

#include <string.h>
#include <strings.h>

#include <algorithm>

#include "board_config.h"
#include "esp_heap_caps.h"
#include "sd_card.h"

namespace {
bool byName(const String &a, const String &b) { return strcasecmp(a.c_str(), b.c_str()) < 0; }

// `dirPath` is the folder's full path ("/photos/Trip"), `relative` its path below root
// ("Trip/", or "" for root itself).
void listFolder(fs::FS &fs, const String &dirPath, const String &relative,
                bool (*accept)(const char *), std::vector<String> &out, uint8_t depth) {
  fs::File dir = fs.open(dirPath);
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    return;
  }
  std::vector<String> files;
  std::vector<String> folders;
  fs::File f = dir.openNextFile();
  while (f) {
    const char *name = f.name();
    const char *slash = strrchr(name, '/');
    if (slash != nullptr) name = slash + 1;
    if (name[0] != '.') {
      if (f.isDirectory()) {
        folders.push_back(String(name));
      } else if (accept(name)) {
        files.push_back(String(name));
      }
    }
    f.close();
    f = dir.openNextFile();
  }
  dir.close();

  std::sort(files.begin(), files.end(), byName);
  for (const String &name : files) {
    if (out.size() >= MEDIA_MAX_FILES) return;
    out.push_back(relative + name);
  }
  if (depth >= MEDIA_MAX_DEPTH) return;
  std::sort(folders.begin(), folders.end(), byName);
  for (const String &name : folders) {
    if (out.size() >= MEDIA_MAX_FILES) return;
    listFolder(fs, dirPath + "/" + name, relative + name + "/", accept, out, depth + 1);
  }
}
// An empty listing shows "NO VIDEOS" / no photos. Says why on the serial log - once,
// when it starts - so a folder that can't be read (card not answering, out of memory)
// isn't mistaken for one with no files. Callers hold the card gate.
void reportListing(fs::FS &fs, const char *root, bool empty) {
  static const char *failedRoots[4] = {};
  int slot = -1, freeSlot = -1;
  for (int i = 0; i < 4; i++) {
    if (failedRoots[i] != nullptr && strcmp(failedRoots[i], root) == 0) slot = i;
    if (failedRoots[i] == nullptr && freeSlot < 0) freeSlot = i;
  }
  if (!empty) {
    if (slot >= 0) {
      failedRoots[slot] = nullptr;
      Serial.printf("Media: %s can be listed again.\n", root);
    }
    return;
  }
  if (slot >= 0 || freeSlot < 0) return;  // already reported
  failedRoots[freeSlot] = root;
  fs::File dir = fs.open(root);
  bool opens = dir && dir.isDirectory();
  if (dir) dir.close();
  alignas(64) static uint8_t sector[512];  // DMA target for the SDMMC host
  bool cardAnswers = SDCARD.sectorSize() == sizeof(sector) && SDCARD.readRAW(sector, 0);
  Serial.printf("Media: nothing listed in %s - folder %s, card %s (sector 0), free heap %u "
                "(largest block %u), PSRAM %u.\n",
                root, opens ? "opens (no matching files)" : "does not open",
                cardAnswers ? "answers" : "does NOT answer",
                static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)),
                static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
}
}  // namespace

void listMediaFiles(fs::FS &fs, const char *root, bool (*accept)(const char *name),
                    std::vector<String> &out) {
  out.clear();
  listFolder(fs, String(root), String(""), accept, out, 0);
  reportListing(fs, root, out.empty());
}
