#include "card_markers.h"

#include <string.h>

namespace card_markers {
namespace {
const char *const SUFFIX[KIND_COUNT] = {".page", ".time", ".video", ".photo"};

bool scanned = false;
String current[KIND_COUNT];  // value part of the marker on the card ("" = none)
bool present[KIND_COUNT] = {};

String encode(const String &value) {
  String out;
  for (size_t i = 0; i < value.length(); i++) {
    char c = value[i];
    if (c == '%') {
      out += "%25";
    } else if (c == '/') {
      out += "%2F";
    } else {
      out += c;
    }
  }
  return out;
}

String decode(const String &name) {
  String out;
  for (size_t i = 0; i < name.length(); i++) {
    if (name[i] == '%' && i + 2 < name.length()) {
      String hex = name.substring(i + 1, i + 3);
      if (hex.equalsIgnoreCase("2F")) {
        out += '/';
        i += 2;
        continue;
      }
      if (hex == "25") {
        out += '%';
        i += 2;
        continue;
      }
    }
    out += name[i];
  }
  return out;
}

// Hidden from Finder by the leading dot: "/.754.time".
String pathFor(Kind kind, const String &value) { return "/." + encode(value) + SUFFIX[kind]; }

// ".754.time" -> TIME, value "754", hidden = true. "754.time" (no dot: an earlier
// version's name) parses too, with hidden = false, so scan() can delete it. macOS's
// "._" metadata files are ignored.
bool parse(const char *name, Kind &kind, String &value, bool &hidden) {
  const char *slash = strrchr(name, '/');
  if (slash != nullptr) name = slash + 1;
  if (strncmp(name, "._", 2) == 0) return false;
  hidden = name[0] == '.';
  if (hidden) name++;
  if (name[0] == '\0') return false;
  size_t len = strlen(name);
  for (uint8_t k = 0; k < KIND_COUNT; k++) {
    size_t sl = strlen(SUFFIX[k]);
    if (len > sl && strcasecmp(name + len - sl, SUFFIX[k]) == 0) {
      kind = static_cast<Kind>(k);
      value = decode(String(name).substring(0, len - sl));
      return true;
    }
  }
  return false;
}
}  // namespace

void scan(fs::FS &fs) {
  for (uint8_t k = 0; k < KIND_COUNT; k++) {
    current[k] = "";
    present[k] = false;
  }
  scanned = true;
  fs::File root = fs.open("/");
  if (!root || !root.isDirectory()) return;
  String stale[8];
  uint8_t staleCount = 0;
  for (fs::File entry = root.openNextFile(); entry; entry = root.openNextFile()) {
    if (entry.isDirectory()) continue;
    Kind kind;
    String value;
    bool hidden = false;
    if (!parse(entry.name(), kind, value, hidden)) continue;
    if (!hidden) {
      // An earlier version's marker without the dot: remove it.
      String name = entry.name();
      if (staleCount < 8) stale[staleCount++] = "/" + name.substring(name.lastIndexOf('/') + 1);
      continue;
    }
    if (!present[kind]) {
      present[kind] = true;
      current[kind] = value;
    } else if (staleCount < 8) {
      stale[staleCount++] = pathFor(kind, value);
    }
  }
  root.close();
  for (uint8_t i = 0; i < staleCount; i++) fs.remove(stale[i]);
}

bool known() { return scanned; }

void forget() { scanned = false; }

String get(fs::FS &fs, Kind kind) {
  if (!scanned) scan(fs);
  return present[kind] ? current[kind] : String();
}

bool set(fs::FS &fs, Kind kind, const String &value) {
  if (!scanned) scan(fs);
  if (present[kind] && current[kind] == value) return true;
  if (present[kind]) fs.remove(pathFor(kind, current[kind]));
  present[kind] = false;
  fs::File f = fs.open(pathFor(kind, value), FILE_WRITE);
  if (!f) return false;
  f.close();
  present[kind] = true;
  current[kind] = value;
  return true;
}

}  // namespace card_markers
