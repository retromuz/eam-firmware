// Lists the media files under a folder on the SD card, subfolders included - shared by the
// VIDEO page (/videos) and the PHOTOS page (/photos).
#pragma once

#include <Arduino.h>
#include <FS.h>

#include <vector>

// Fills `out` with every file under `root` (e.g. "/videos") whose name passes `accept`,
// as paths relative to root ("clip.avi", "Trip/clip.avi", "Trip/Day 2/clip.avi").
// Order: a folder's own files first (by name, case-insensitive), then each subfolder (by
// name) the same way - so "/photos/a.jpg" comes before "/photos/2025 Trip/001.jpg", which
// comes before "/photos/2026 Track day/001.jpg". Hidden entries (names starting with '.',
// e.g. macOS "._" files) are skipped. Goes at most MEDIA_MAX_DEPTH folders below root and
// stops at MEDIA_MAX_FILES files (board_config.h).
void listMediaFiles(fs::FS &fs, const char *root, bool (*accept)(const char *name),
                    std::vector<String> &out);
