// Settings kept on the SD card as empty files in its root, the value in the file name.
// The leading dot hides them in Finder (Cmd-Shift-. shows them):
//
//   .<page>.page    the page shown, e.g. ".4.page" - no longer written: the page is kept
//                   in flash now (main.cpp); an old one is read once at the first boot
//   .<seconds>.time how far into the video, e.g. ".754.time" (12:34)
//   .<file>.video   the video playing, path below /videos, e.g. ".Trip%2Fclip.avi.video"
//   .<file>.photo   the photo shown, path below /photos, e.g. ".IMG_0012.jpg.photo"
//
// A '/' in a path is written as "%2F" and a '%' as "%25" (a file name can't hold '/').
// The root is listed once (scan()) after boot, a card insert or a return from the USB
// host; after that each set() just deletes the old file and creates the new one.
//
// Every call must be made with the card gate held (SdLogger::lockCard()), which also
// keeps the tasks that use these (main loop, video, photos) from overlapping.
#pragma once

#include <Arduino.h>
#include <FS.h>

namespace card_markers {

enum Kind : uint8_t { PAGE = 0, TIME, VIDEO, PHOTO, KIND_COUNT };

// Lists the root and remembers the first marker of each kind; extra ones are deleted.
void scan(fs::FS &fs);
// True once scan() has run for the card in the slot.
bool known();
// The card changed (inserted, or back from the USB host): scan() again before use.
void forget();
// The value of a marker ("" if there is none). Scans first if needed.
String get(fs::FS &fs, Kind kind);
// Replaces the marker of that kind (no-op if it already holds `value`). Returns false
// if the new file could not be created.
bool set(fs::FS &fs, Kind kind, const String &value);

}  // namespace card_markers
