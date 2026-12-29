#include "nav_ble.h"

#include <BLEDevice.h>
#include <BLESecurity.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <host/ble_gap.h>
#include <host/ble_hs.h>
#include <host/ble_store.h>
#include <string.h>

#include "board_config.h"
#include "esp32-hal-hosted.h"
#include "esp_heap_caps.h"
#include "esp_random.h"
#include "firmware_update.h"

namespace {
constexpr const char *SERVICE_UUID = "e46a0001-5b1f-4c3a-9d7e-2f8b6c1a9e40";
constexpr const char *STATE_UUID = "e46a0002-5b1f-4c3a-9d7e-2f8b6c1a9e40";
constexpr const char *ICON_UUID = "e46a0003-5b1f-4c3a-9d7e-2f8b6c1a9e40";
constexpr const char *INFO_UUID = "e46a0004-5b1f-4c3a-9d7e-2f8b6c1a9e40";
constexpr const char *FW_CTRL_UUID = "e46a0005-5b1f-4c3a-9d7e-2f8b6c1a9e40";
constexpr const char *FW_DATA_UUID = "e46a0006-5b1f-4c3a-9d7e-2f8b6c1a9e40";
constexpr const char *CLOCK_UUID = "e46a0007-5b1f-4c3a-9d7e-2f8b6c1a9e40";
constexpr const char *DIAG_UUID = "e46a0008-5b1f-4c3a-9d7e-2f8b6c1a9e40";
constexpr uint8_t PROTOCOL_VERSION = 2;
constexpr uint8_t FLAG_ACTIVE = 0x01;
constexpr uint8_t FLAG_ICON = 0x02;
constexpr uint16_t NO_CONN = 0xFFFF;

SemaphoreHandle_t lock = nullptr;
NavState state;               // guarded by `lock`
bool startedFlag = false;     // inactive -> active seen, not yet taken (guarded)
NavPhoneClock phoneTime;      // the phone's last CLOCK write (guarded)
// DIAG: the phone's K-Line request waiting for the K-Line task (guarded).
NavDiagRequest diagRequest;
bool diagPending = false;
bool diagTaken = false;  // being worked on (K-Line task or loop())
uint8_t *icon = nullptr;  // NAV_ICON_BYTES: the complete arrow, id `iconId` (guarded); PSRAM
uint16_t iconId = 0;
bool iconValid = false;
// The arrow being received. Only the NimBLE host task touches these.
uint8_t *pending = nullptr;  // NAV_ICON_BYTES, PSRAM
uint16_t pendingId = 0;
size_t pendingBytes = 0;
bool pendingOk = false;

// Connection and pairing (guarded).
uint16_t connHandle = NO_CONN;
// A connection to drop from update(): a pairing that can't succeed (window closed), or one
// to start afresh when the window opens.
uint16_t dropForPairing = NO_CONN;
// The connected phone was paired here when it connected; and a request from the BLE
// callbacks to open the pairing window (update() does it): that phone has lost the pairing.
bool connWasPaired = false;
bool autoPairing = false;
uint32_t connectedAtMs = 0;
bool pairingWindow = false;
uint32_t pairingUntilMs = 0;
bool bleUp = false;

// Firmware update from the phone (FW_CTRL / FW_DATA). `fw` is public (guarded); the
// transfer itself only runs in the NimBLE host task.
constexpr uint8_t FW_OP_BEGIN = 1;
constexpr uint8_t FW_OP_ABORT = 2;
constexpr uint8_t FW_FLAG_RESEND = 0x01;
constexpr uint32_t FW_ACK_EVERY = 2048;     // bytes between progress notifications
constexpr uint32_t FW_STALL_MS = 20000;     // no data for this long: the transfer is dropped
NavFirmware fw;                             // guarded
uint32_t fwLastDataMs = 0;                  // guarded
FirmwareStream fwStream;
uint32_t fwLastAck = 0;
bool fwResendAsked = false;
uint32_t fwBadPieces = 0;  // pieces whose checksum didn't match (asked for again)

// CRC-32 (IEEE 802.3, as zlib and java.util.zip.CRC32) over a piece.
uint32_t crc32(const uint8_t *p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  while (n--) {
    c ^= *p++;
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}
BLECharacteristic *fwCtrlChr = nullptr;
BLECharacteristic *diagChr = nullptr;  // DIAG replies (notify)

struct Guard {
  Guard() { xSemaphoreTake(lock, portMAX_DELAY); }
  ~Guard() { xSemaphoreGive(lock); }
};

uint32_t randomPasskey() {
  uint32_t k;
  do {
    k = esp_random() % 1000000;
  } while (k == BLE_SM_DEFAULT_PASSKEY || k < 100000);  // six digits, not the default
  return k;
}

uint8_t countBonds() {
  int count = 0;
  if (ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &count) != 0) return 0;
  return static_cast<uint8_t>(count < 0 ? 0 : count > 255 ? 255 : count);
}

bool isBonded(const ble_addr_t &addr) {
  ble_store_key_sec key = {};
  key.peer_addr = addr;
  ble_store_value_sec value;
  return ble_store_read_peer_sec(&key, &value) == 0;
}

// New pairings are allowed (and remembered) only while the window is open. Outside it
// the passkey is a random number nobody sees, so a pairing attempt can't succeed, and
// bonding is off, so it can't push a paired phone out of the store either.
void setPairingAllowed(bool allowed) {
  ble_hs_cfg.sm_bonding = allowed ? 1 : 0;
  BLESecurity::setPassKey(true, randomPasskey());
}

// Reads one u8-length-prefixed string into `out` (printable ASCII only). Returns false if
// the message ends early.
bool readText(const uint8_t *&p, const uint8_t *end, char *out, size_t cap) {
  if (p >= end) return false;
  size_t len = *p++;
  if (static_cast<size_t>(end - p) < len) return false;
  size_t n = 0;
  for (size_t i = 0; i < len; i++) {
    char c = static_cast<char>(p[i]);
    if (c < 0x20 || c > 0x7E) c = '?';
    if (n + 1 < cap) out[n++] = c;
  }
  out[n] = '\0';
  p += len;
  return true;
}

uint16_t rgb565(const uint8_t *p) {
  return static_cast<uint16_t>(((p[0] & 0xF8) << 8) | ((p[1] & 0xFC) << 3) | (p[2] >> 3));
}

uint16_t readU16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }

// The optional route block after the texts (docs/nav_ble_protocol.md). Returns false if
// it is malformed (the rest of the message still counts; the bar is then left out).
// NAV_ROUTE_LOG: the route block as received, when it differs from the last one.
void logRoute(const uint8_t *block, const uint8_t *end) {
  static char last[400] = "";
  char buf[400];
  int n = 0;
  auto add = [&](const char *fmt, auto... args) {
    if (n < static_cast<int>(sizeof(buf))) n += snprintf(buf + n, sizeof(buf) - n, fmt, args...);
  };
  const uint8_t *p = block + 1;
  add("progress %u/1000, segments:", readU16(p));
  p += 2;
  uint8_t segs = *p++;
  for (uint8_t i = 0; i < segs && p + 5 <= end; i++, p += 5) {
    add(" %u#%02X%02X%02X", readU16(p), p[2], p[3], p[4]);
  }
  if (p < end) {
    uint8_t points = *p++;
    add(", points:");
    for (uint8_t i = 0; i < points && p + 5 <= end; i++, p += 5) {
      add(" %u#%02X%02X%02X", readU16(p), p[2], p[3], p[4]);
    }
  }
  if (strcmp(buf, last) == 0) return;
  memcpy(last, buf, sizeof(last));
  Serial.printf("Nav route: %s\n", buf);
}

bool readRoute(const uint8_t *p, const uint8_t *end, NavState &out) {
  if (p >= end) {
    static bool said = false;
    if (NAV_ROUTE_LOG && !said) Serial.println("Nav route: none in this message");
    said = true;
    return true;  // no route block
  }
  if (NAV_ROUTE_LOG && *p == 1 && end - p >= 4) logRoute(p, end);
  if (*p++ != 1) return true;  // block absent (0) or a kind this firmware doesn't know
  if (end - p < 3) return false;
  uint16_t progress = readU16(p);
  p += 2;
  uint8_t segs = *p++;
  if (segs > NAV_ROUTE_MAX_SEGMENTS || end - p < segs * 5 + 1) return false;
  uint16_t last = 0;
  for (uint8_t i = 0; i < segs; i++, p += 5) {
    uint16_t pos = readU16(p);
    if (pos < last || pos > NAV_ROUTE_SCALE) return false;
    out.segment[i] = {pos, rgb565(p + 2)};
    last = pos;
  }
  uint8_t points = *p++;
  if (points > NAV_ROUTE_MAX_POINTS || end - p < points * 5) return false;
  for (uint8_t i = 0; i < points; i++, p += 5) {
    uint16_t pos = readU16(p);
    out.point[i] = {pos > NAV_ROUTE_SCALE ? NAV_ROUTE_SCALE : pos, rgb565(p + 2)};
  }
  out.routeProgress = progress > NAV_ROUTE_SCALE ? NAV_ROUTE_SCALE : progress;
  out.routeSegments = segs;
  out.routePoints = points;
  out.hasRoute = true;
  return true;
}

// CLOCK: version 1, year (u16), month, day, hour, minute, second - the phone's local time.
void handleClock(const uint8_t *data, size_t len) {
  if (len < 8 || data[0] != 1) {
    Serial.printf("Nav: ignoring a clock message (%u bytes)\n", static_cast<unsigned>(len));
    return;
  }
  NavPhoneClock c;
  c.year = static_cast<uint16_t>(data[1] | (data[2] << 8));
  c.month = data[3];
  c.day = data[4];
  c.hour = data[5];
  c.minute = data[6];
  c.second = data[7];
  if (c.year < 2024 || c.year > 2099 || c.month < 1 || c.month > 12 || c.day < 1 || c.day > 31 ||
      c.hour > 23 || c.minute > 59 || c.second > 59) {
    Serial.println("Nav: clock message out of range - ignored");
    return;
  }
  c.valid = true;
  c.receivedMs = millis();
  {
    Guard g;
    c.seq = phoneTime.seq + 1;
    phoneTime = c;
  }
  if (NAV_BLE_LOG) {
    Serial.printf("Nav: phone clock %04u-%02u-%02u %02u:%02u:%02u\n", c.year, c.month, c.day, c.hour,
                  c.minute, c.second);
  }
}

// DIAG: version 1: sequence, control unit address, DS2 request (1-2 bytes); version 2:
// sequence, address, protocol (DS2 / KWP2000), request (1-4 bytes). Only the requests
// diag_kline.cpp lets through are ever sent; that is checked there.
void handleDiag(const uint8_t *data, size_t len) {
  bool v1 = len >= 4 && len <= 5 && data[0] == 1;
  bool v2 = len >= 5 && len <= 4u + NAV_DIAG_MAX_REQUEST && data[0] == 2 && data[3] <= NAV_DIAG_KWP;
  if (!v1 && !v2) {
    Serial.printf("Nav: ignoring a diagnosis request (%u bytes)\n", static_cast<unsigned>(len));
    return;
  }
  size_t head = v1 ? 3 : 4;
  bool busy;
  {
    Guard g;
    busy = diagPending;
    if (!busy) {
      diagRequest.seq = data[1];
      diagRequest.address = data[2];
      diagRequest.protocol = v1 ? NAV_DIAG_DS2 : data[3];
      diagRequest.length = static_cast<uint8_t>(len - head);
      memcpy(diagRequest.request, data + head, diagRequest.length);
      diagPending = true;
      diagTaken = false;
    }
  }
  if (busy) NavBle().sendDiagReply(data[1], NAV_DIAG_BUSY, nullptr, 0);
}

void handleState(const uint8_t *data, size_t len) {
  if (len < 4 || data[0] != PROTOCOL_VERSION) {
    Serial.printf("Nav: ignoring a state message (%u bytes, version %u) - update the app?\n",
                  static_cast<unsigned>(len), len > 0 ? data[0] : 0);
    return;
  }
  NavState next;
  uint8_t flags = data[1];
  next.active = (flags & FLAG_ACTIVE) != 0;
  next.iconId = static_cast<uint16_t>(data[2] | (data[3] << 8));
  const uint8_t *p = data + 4;
  const uint8_t *end = data + len;
  if (!readText(p, end, next.distance, sizeof(next.distance)) ||
      !readText(p, end, next.instruction, sizeof(next.instruction)) ||
      !readText(p, end, next.trip, sizeof(next.trip))) {
    Serial.println("Nav: state message cut short - ignored");
    return;
  }
  if (!readRoute(p, end, next)) {
    next.hasRoute = false;
    Serial.println("Nav: route bar malformed - left out");
  }
  Guard g;
  bool wasActive = state.active;
  state.active = next.active;
  state.iconId = next.iconId;
  state.hasIcon = (flags & FLAG_ICON) != 0 && iconValid && iconId == next.iconId;
  memcpy(state.distance, next.distance, sizeof(state.distance));
  memcpy(state.instruction, next.instruction, sizeof(state.instruction));
  memcpy(state.trip, next.trip, sizeof(state.trip));
  state.hasRoute = next.hasRoute;
  state.routeProgress = next.routeProgress;
  state.routeSegments = next.routeSegments;
  state.routePoints = next.routePoints;
  memcpy(state.segment, next.segment, sizeof(state.segment));
  memcpy(state.point, next.point, sizeof(state.point));
  state.updatedMs = millis();
  if (state.updatedMs == 0) state.updatedMs = 1;
  state.version++;
  if (!wasActive && state.active) startedFlag = true;
  if (NAV_BLE_LOG) {
    Serial.printf("Nav: %s | %s | %s | %s\n", state.active ? "active" : "ended",
                  state.distance, state.instruction, state.trip);
  }
}

void handleIconChunk(const uint8_t *data, size_t len) {
  if (len < 5 || icon == nullptr || pending == nullptr) return;
  uint16_t id = static_cast<uint16_t>(data[0] | (data[1] << 8));
  size_t offset = static_cast<size_t>(data[2] | (data[3] << 8));
  const uint8_t *bytes = data + 4;
  size_t n = len - 4;
  if (offset == 0) {
    pendingId = id;
    pendingBytes = 0;
    pendingOk = true;
  }
  if (!pendingOk || id != pendingId || offset != pendingBytes || offset + n > NAV_ICON_BYTES) {
    pendingOk = false;  // out of order: wait for the next offset-0 chunk
    return;
  }
  memcpy(pending + offset, bytes, n);
  pendingBytes += n;
  if (pendingBytes < NAV_ICON_BYTES) return;
  pendingOk = false;
  Guard g;
  memcpy(icon, pending, NAV_ICON_BYTES);
  iconId = pendingId;
  iconValid = true;
  // A state that already named this icon can show it now.
  if (state.iconId == iconId && !state.hasIcon) {
    state.hasIcon = true;
    state.version++;
  }
  if (NAV_BLE_LOG) Serial.printf("Nav: icon %u received\n", iconId);
}

// --- Firmware update from the phone -------------------------------------------------------

// Tells the phone how the transfer stands: phase, flags, percent, the next byte offset the
// dashboard expects, and a reason when it failed.
void fwNotify(uint8_t flags = 0) {
  if (fwCtrlChr == nullptr) return;
  NavFirmware f;
  {
    Guard g;
    f = fw;
  }
  uint8_t buf[7 + sizeof(f.error)];
  uint32_t next = fwStream.received();
  buf[0] = static_cast<uint8_t>(f.phase);
  buf[1] = flags;
  buf[2] = f.percent;
  buf[3] = next & 0xFF;
  buf[4] = (next >> 8) & 0xFF;
  buf[5] = (next >> 16) & 0xFF;
  buf[6] = (next >> 24) & 0xFF;
  size_t n = f.phase == NavFwPhase::Failed ? strlen(f.error) : 0;
  memcpy(buf + 7, f.error, n);
  fwCtrlChr->setValue(buf, 7 + n);
  fwCtrlChr->notify();
}

void fwSet(NavFwPhase phase, const char *error = "") {
  Guard g;
  fw.phase = phase;
  strlcpy(fw.error, error, sizeof(fw.error));
  strlcpy(fw.version, fwStream.version(), sizeof(fw.version));
  uint32_t total = fwStream.total();
  fw.percent = total == 0 ? 0 : static_cast<uint8_t>(static_cast<uint64_t>(fwStream.received()) * 100 / total);
  fw.serial++;
  fwLastDataMs = millis();
}

void fwFail(const char *why) {
  fwStream.abort();
  fwSet(NavFwPhase::Failed, why);
  Serial.printf("Update: from the phone failed - %s.\n", why);
  fwNotify();
}

void handleFwControl(const uint8_t *data, size_t len) {
  if (len < 1) return;
  if (data[0] == FW_OP_ABORT) {
    if (fwStream.running()) {
      fwStream.abort();
      Serial.println("Update: the phone cancelled the transfer.");
    }
    fwSet(NavFwPhase::Idle);
    fwNotify();
    return;
  }
  if (data[0] != FW_OP_BEGIN || len < 7) {
    Serial.printf("Update: unknown command from the phone (%u, %u bytes).\n", data[0],
                  static_cast<unsigned>(len));
    return;
  }
  if (!FirmwareUpdate::officialBuild()) {
    fwFail("custom firmware");
    return;
  }
  uint32_t headerLen = readU16(data + 1);
  uint32_t imageSize = static_cast<uint32_t>(data[3]) | static_cast<uint32_t>(data[4]) << 8 |
                       static_cast<uint32_t>(data[5]) << 16 | static_cast<uint32_t>(data[6]) << 24;
  const char *why = "";
  if (!fwStream.begin(headerLen, imageSize, why)) {
    fwFail(why);
    return;
  }
  fwLastAck = 0;
  fwResendAsked = false;
  fwBadPieces = 0;
  Serial.printf("Update: the phone is sending firmware (%lu bytes).\n",
                static_cast<unsigned long>(fwStream.total()));
  fwSet(NavFwPhase::Receiving);
  fwNotify();
}

// One piece: u32 offset in the stream, the bytes, then a CRC-32 of both. Pieces come in
// order; one at another offset, or with a checksum that doesn't match, is dropped and the
// phone asked (once) to go back to the offset expected.
void handleFwData(const uint8_t *data, size_t len) {
  if (len < 9 || !fwStream.running()) return;
  uint32_t offset = static_cast<uint32_t>(data[0]) | static_cast<uint32_t>(data[1]) << 8 |
                    static_cast<uint32_t>(data[2]) << 16 | static_cast<uint32_t>(data[3]) << 24;
  const uint8_t *c = data + len - 4;
  uint32_t check = static_cast<uint32_t>(c[0]) | static_cast<uint32_t>(c[1]) << 8 |
                   static_cast<uint32_t>(c[2]) << 16 | static_cast<uint32_t>(c[3]) << 24;
  uint32_t expected = fwStream.received();
  len -= 4;
  if (crc32(data, len) != check) {
    fwBadPieces++;
    if (!fwResendAsked) {
      fwResendAsked = true;
      fwNotify(FW_FLAG_RESEND);
    }
    return;
  }
  if (offset != expected) {
    if (offset > expected && !fwResendAsked) {
      fwResendAsked = true;
      fwNotify(FW_FLAG_RESEND);
    }
    return;  // behind (a resend overlapping what's in) or ahead (a gap): drop it
  }
  fwResendAsked = false;
  const char *why = "";
  if (!fwStream.write(data + 4, len - 4, why)) {
    fwFail(why);
    return;
  }
  uint32_t got = fwStream.received();
  if (!fwStream.complete()) {
    if (got - fwLastAck >= FW_ACK_EVERY) {
      fwLastAck = got;
      fwSet(NavFwPhase::Receiving);
      fwNotify();
    }
    return;
  }
  // Everything is in: check it and switch the boot slot (a second or two).
  fwSet(NavFwPhase::Receiving);
  fwNotify();
  Serial.printf("Update: all %lu bytes in (%lu pieces asked for again after a bad checksum) - "
                "checking the image.\n",
                static_cast<unsigned long>(got), static_cast<unsigned long>(fwBadPieces));
  if (!fwStream.end(why)) {
    fwFail(why);
    return;
  }
  fwSet(NavFwPhase::Done);
  fwNotify();  // main.cpp restarts once it sees Done
}

class FwControlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override { handleFwControl(c->getData(), c->getLength()); }
  void onSubscribe(BLECharacteristic *, ble_gap_conn_desc *, uint16_t subValue) override {
    Serial.printf("Update: the phone %s update status.\n",
                  subValue ? "follows" : "no longer follows");
  }
};

class FwDataCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override { handleFwData(c->getData(), c->getLength()); }
};

class StateCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override { handleState(c->getData(), c->getLength()); }
};

class DiagCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override { handleDiag(c->getData(), c->getLength()); }
};

class ClockCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override { handleClock(c->getData(), c->getLength()); }
};

class IconCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override { handleIconChunk(c->getData(), c->getLength()); }
};

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *, ble_gap_conn_desc *desc) override {
    bool bonded = isBonded(desc->peer_id_addr);
    bool window;
    {
      Guard g;
      connHandle = desc->conn_handle;
      connWasPaired = bonded;
      connectedAtMs = millis();
      state.connected = true;
      state.authenticated = false;
      state.version++;
      window = pairingWindow;
    }
    Serial.printf("Nav: phone connected (%s)\n",
                  bonded ? "paired" : window ? "not paired - pairing" : "not paired");
    // A paired phone: ask it to encrypt the link with its saved keys, silently. A new
    // phone while pairing is open: this makes it show its pairing dialog. A new phone
    // otherwise: leave it be (it can't write anything, and is dropped after a while).
    if (bonded || window) BLESecurity::startSecurity(desc->conn_handle);
  }
  void onDisconnect(BLEServer *, ble_gap_conn_desc *) override {
    {
      Guard g;
      connHandle = NO_CONN;
      dropForPairing = NO_CONN;
      state.connected = false;
      state.authenticated = false;
      state.version++;
    }
    Serial.println("Nav: phone disconnected");
    if (fwStream.running()) {
      fwStream.abort();
      fwSet(NavFwPhase::Failed, "Phone disconnected");
      Serial.println("Update: the phone disconnected - transfer dropped.");
    }
    // advertiseOnDisconnect() restarts advertising for the next connection.
  }
};

class SecurityCallbacks : public BLESecurityCallbacks {
  void onPassKeyNotify(uint32_t passkey) override {
    Guard g;
    if (!pairingWindow) {
      // The passkey isn't shown outside the window, so this can't succeed. End it now
      // rather than leave the phone asking for a passkey - a failed pairing makes phones
      // ignore the next attempt for a while. A phone that was paired here (it forgot the
      // dashboard) gets the window opened for it: it pairs again on a fresh connection.
      dropForPairing = connHandle;
      if (connWasPaired) autoPairing = true;
      return;
    }
    state.passkey = passkey;
    state.passkeyShown = true;
    state.version++;
    Serial.println("Nav: pairing - passkey on the screen");
  }
  void onAuthenticationComplete(ble_gap_conn_desc *desc, int status) override {
    bool ok = status == 0 && desc->sec_state.encrypted && desc->sec_state.authenticated;
    bool wasPairing;
    {
      Guard g;
      // A paired phone that no longer has the keys (it forgot the dashboard): the stale
      // bond is deleted (BLEServer), and the window opens so it can pair again.
      if (status == BLE_HS_ERR_HCI_BASE + BLE_ERR_PINKEY_MISSING && !pairingWindow) autoPairing = true;
      wasPairing = pairingWindow && state.passkeyShown;
      if (desc->conn_handle == connHandle) state.authenticated = ok;
      if (wasPairing) {
        state.passkeyShown = false;
        if (ok && desc->sec_state.bonded) {
          state.pairedAtMs = millis() | 1;
          pairingWindow = false;
          state.pairing = false;
        } else {
          state.pairFailedAtMs = millis() | 1;
        }
      }
      state.version++;
    }
    if (wasPairing && ok && desc->sec_state.bonded) {
      setPairingAllowed(false);
      uint8_t n = countBonds();
      {
        Guard g;
        state.pairedPhones = n;
      }
      Serial.printf("Nav: phone paired (%u paired in all)\n", n);
    } else if (wasPairing) {
      Serial.printf("Nav: pairing failed (%d)\n", status);
    } else if (!ok) {
      Serial.printf("Nav: the phone's link isn't secure (%d) - not paired, or forgotten here?\n",
                    status);
    }
  }
  // Display-only dashboard: these don't happen, but must not accept anything.
  uint32_t onPassKeyRequest() override { return randomPasskey(); }
  bool onConfirmPIN(uint32_t) override { return false; }
  bool onSecurityRequest() override { return true; }
};

void bleTask(void *) {
  // The SDIO pins can only be given before ESP-Hosted starts; Wi-Fi may have started it.
  if (!hostedIsInitialized()) {
    BLEDevice::setPins(WIFI_C6_SDIO_CLK, WIFI_C6_SDIO_CMD, WIFI_C6_SDIO_D0, WIFI_C6_SDIO_D1,
                       WIFI_C6_SDIO_D2, WIFI_C6_SDIO_D3, WIFI_C6_RESET);
  }
  uint32_t startMs = millis();
  if (!BLEDevice::init(NAV_BLE_NAME)) {
    Serial.println("Nav: Bluetooth did not start (ESP32-C6 firmware missing? make c6-flash).");
    Guard g;
    state.failed = true;
    state.version++;
    vTaskDelete(nullptr);
    return;
  }

  // Security: the dashboard can show a passkey but not take one in (display only), so
  // pairing is "passkey entry" - authenticated, protected against eavesdropping and
  // man-in-the-middle. LE Secure Connections, bonding (switched on only while the
  // pairing window is open), and both sides' identity keys, so the phone is recognised
  // after its random address changes.
  BLESecurity::setCapability(ESP_IO_CAP_OUT);
  BLESecurity::setAuthenticationMode(true, true, true);
  BLESecurity::setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  BLESecurity::setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  BLEDevice::setSecurityCallbacks(new SecurityCallbacks());
  setPairingAllowed(false);

  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  server->advertiseOnDisconnect(true);
  BLEService *service = server->createService(SERVICE_UUID);

  // Writes need an encrypted link with a paired phone (NimBLE refuses the rest with
  // "insufficient authentication").
  constexpr uint32_t SECURE_WRITE =
      BLECharacteristic::PROPERTY_WRITE_ENC | BLECharacteristic::PROPERTY_WRITE_AUTHEN;
  BLECharacteristic *stateChr =
      service->createCharacteristic(STATE_UUID, BLECharacteristic::PROPERTY_WRITE | SECURE_WRITE);
  stateChr->setCallbacks(new StateCallbacks());
  BLECharacteristic *iconChr = service->createCharacteristic(
      ICON_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR | SECURE_WRITE);
  iconChr->setCallbacks(new IconCallbacks());
  // INFO stays readable without pairing, so the app can tell it found a dashboard.
  BLECharacteristic *infoChr =
      service->createCharacteristic(INFO_UUID, BLECharacteristic::PROPERTY_READ);
  // Firmware update from the phone: control + status (notify), and the data.
  fwCtrlChr = service->createCharacteristic(
      FW_CTRL_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY | SECURE_WRITE);
  fwCtrlChr->setCallbacks(new FwControlCallbacks());
  BLECharacteristic *fwDataChr = service->createCharacteristic(
      FW_DATA_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR | SECURE_WRITE);
  fwDataChr->setCallbacks(new FwDataCallbacks());
  // The phone's date and time, to set the car's clock (main.cpp: syncClockFromPhone()).
  BLECharacteristic *clockChr =
      service->createCharacteristic(CLOCK_UUID, BLECharacteristic::PROPERTY_WRITE | SECURE_WRITE);
  clockChr->setCallbacks(new ClockCallbacks());
  // Fault memory over the K-Line (diag_kline.cpp): requests in, replies notified.
  diagChr = service->createCharacteristic(
      DIAG_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY | SECURE_WRITE);
  diagChr->setCallbacks(new DiagCallbacks());
  // A custom build (not `make release`) says so and offers no phone updates (fwup=0), so
  // the app - this one or an older one - doesn't replace it with CNEST's release.
  bool official = FirmwareUpdate::officialBuild();
  char info[176];
  snprintf(info, sizeof(info), "EAM-NAV %u icon=%dx%dx4 bond fw=%s fwnum=%lu var=%s fwup=%d panel=%u clock=1 diag=2%s",
           PROTOCOL_VERSION, NAV_ICON_W, NAV_ICON_H, FirmwareUpdate::runningVersion(),
           static_cast<unsigned long>(FirmwareUpdate::runningNumber()), FirmwareUpdate::variant(),
           official ? 2 : 0, static_cast<unsigned>(EAM_PANEL), official ? "" : " build=custom");
  infoChr->setValue(info);
  service->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);  // the name goes in the scan response; the UUID fills the ad
  BLEDevice::startAdvertising();
  uint8_t bonds = countBonds();
  {
    Guard g;
    bleUp = true;
    state.started = true;
    state.pairedPhones = bonds;
    state.version++;
  }
  Serial.printf("Nav: Bluetooth on as \"%s\" after %lu ms, %u phone(s) paired.\n", NAV_BLE_NAME,
                static_cast<unsigned long>(millis() - startMs), bonds);
  vTaskDelete(nullptr);
}
}  // namespace

void NavBle::begin() {
  if (!NAV_BLE_ENABLED || lock != nullptr) return;
  lock = xSemaphoreCreateMutex();
  // The arrow buffers in PSRAM: internal RAM is tight (app_health.h's logInternalRam()).
  icon = static_cast<uint8_t *>(heap_caps_malloc(NAV_ICON_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  pending = static_cast<uint8_t *>(heap_caps_malloc(NAV_ICON_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (icon == nullptr || pending == nullptr) Serial.println("Nav: no memory for the arrow - shown without it.");
  // Core 0 with the radio's own tasks; BLEDevice::init() waits for the C6, which can take
  // a second or two after power-on.
  if (xTaskCreatePinnedToCore(bleTask, "nav_ble", 6144, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("Nav: could not start the Bluetooth task.");
    state.failed = true;
  }
}

void NavBle::update(uint32_t nowMs) {
  if (lock == nullptr) return;
  bool expire = false;
  uint16_t drop = NO_CONN;
  bool stalled = false;
  bool fresh = false;
  bool autoPair = false;
  {
    Guard g;
    if (!bleUp) return;
    autoPair = autoPairing && !pairingWindow;
    autoPairing = false;
    if (pairingWindow) {
      int32_t left = static_cast<int32_t>(pairingUntilMs - nowMs);
      if (left <= 0) {
        expire = true;
      } else if (state.pairingLeftMs / 1000 != static_cast<uint32_t>(left) / 1000) {
        state.pairingLeftMs = static_cast<uint32_t>(left);
        state.version++;
      }
    }
    if (fw.phase == NavFwPhase::Receiving && connHandle != NO_CONN &&
        nowMs - fwLastDataMs > FW_STALL_MS) {
      drop = connHandle;  // a stalled transfer: dropping the link ends it (onDisconnect)
      stalled = true;
      fwLastDataMs = nowMs;
    } else if (dropForPairing != NO_CONN) {
      drop = dropForPairing;
      dropForPairing = NO_CONN;
      fresh = true;
    } else if (connHandle != NO_CONN && !state.authenticated && !pairingWindow &&
        nowMs - connectedAtMs > NAV_UNPAIRED_DROP_MS) {
      drop = connHandle;
      connectedAtMs = nowMs;  // once per period, should the drop not take
    }
  }
  if (expire) {
    Serial.println("Nav: pairing window closed (time up)");
    closePairing();
  }
  if (autoPair) {
    Serial.println("Nav: a paired phone has lost its pairing - opening pairing for it");
    openPairing();
  }
  if (drop != NO_CONN) {
    Serial.println(stalled ? "Update: no data from the phone for 20 s - dropping the link"
                   : fresh ? "Nav: dropping the link so the phone pairs on a fresh connection"
                           : "Nav: dropping a connection that isn't from a paired phone");
    ble_gap_terminate(drop, BLE_ERR_REM_USER_CONN_TERM);
  }
}

bool NavBle::openPairing() {
  if (lock == nullptr) return false;
  uint16_t conn;
  bool needsSecurity;
  {
    Guard g;
    if (!bleUp) return false;
    pairingWindow = true;
    pairingUntilMs = millis() + NAV_PAIRING_WINDOW_MS;
    state.pairing = true;
    state.pairingLeftMs = NAV_PAIRING_WINDOW_MS;
    state.passkeyShown = false;
    state.pairedAtMs = 0;
    state.pairFailedAtMs = 0;
    state.version++;
    conn = connHandle;
    needsSecurity = conn != NO_CONN && !state.authenticated;
    // The app is usually connected already. Asking for pairing on that same connection
    // is often ignored (e.g. after a failed attempt on it): drop it instead; the app
    // reconnects by itself and onConnect asks it to pair, with the window open.
    if (needsSecurity) dropForPairing = conn;
  }
  setPairingAllowed(true);
  Serial.println("Nav: pairing window open");
  return true;
}

void NavBle::closePairing() {
  if (lock == nullptr) return;
  {
    Guard g;
    if (!pairingWindow && !state.pairing) return;
    pairingWindow = false;
    state.pairing = false;
    state.passkeyShown = false;
    state.version++;
  }
  setPairingAllowed(false);
}

bool NavBle::pairingOpen() {
  if (lock == nullptr) return false;
  Guard g;
  return pairingWindow;
}

void NavBle::forgetPhones() {
  if (lock == nullptr) return;
  uint16_t conn;
  {
    Guard g;
    if (!bleUp) return;
    conn = connHandle;
  }
  closePairing();
  if (conn != NO_CONN) ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
  int rc = ble_store_clear();
  uint8_t n = countBonds();
  {
    Guard g;
    state.pairedPhones = n;
    state.version++;
  }
  Serial.printf("Nav: paired phones forgotten (rc %d, %u left)\n", rc, n);
}

NavState NavBle::snapshot() {
  if (lock == nullptr) return state;
  Guard g;
  return state;
}

bool NavBle::copyIcon(uint16_t id, uint8_t *out) {
  if (lock == nullptr) return false;
  Guard g;
  if (icon == nullptr || !iconValid || iconId != id) return false;
  memcpy(out, icon, NAV_ICON_BYTES);
  return true;
}

NavPhoneClock NavBle::phoneClock() {
  if (lock == nullptr) return NavPhoneClock();
  Guard g;
  return phoneTime;
}

NavFirmware NavBle::firmware() {
  if (lock == nullptr) return NavFirmware();
  Guard g;
  return fw;
}

bool NavBle::takeDiagRequest(NavDiagRequest &out, bool (*accept)(const NavDiagRequest &request)) {
  if (lock == nullptr) return false;
  Guard g;
  if (!diagPending || diagTaken || !accept(diagRequest)) return false;
  diagTaken = true;
  out = diagRequest;
  return true;
}

void NavBle::sendDiagReply(uint8_t seq, uint8_t result, const uint8_t *data, uint16_t len) {
  {
    if (lock == nullptr) return;
    Guard g;
    if (diagPending && diagRequest.seq == seq) diagPending = diagTaken = false;  // ready for the next one
  }
  if (diagChr == nullptr) return;
  // Small pieces, so they fit whatever MTU the link has: seq, result, part, parts, data.
  uint8_t parts = len == 0 ? 1 : static_cast<uint8_t>((len + NAV_DIAG_PART_BYTES - 1) / NAV_DIAG_PART_BYTES);
  for (uint8_t part = 0; part < parts; part++) {
    uint8_t buf[4 + NAV_DIAG_PART_BYTES];
    uint16_t off = static_cast<uint16_t>(part) * NAV_DIAG_PART_BYTES;
    uint16_t n = len - off < NAV_DIAG_PART_BYTES ? len - off : NAV_DIAG_PART_BYTES;
    if (len == 0) n = 0;
    buf[0] = seq;
    buf[1] = result;
    buf[2] = part;
    buf[3] = parts;
    if (n > 0) memcpy(buf + 4, data + off, n);
    diagChr->setValue(buf, 4 + n);
    diagChr->notify();
  }
}

bool NavBle::takeStarted() {
  if (lock == nullptr) return false;
  Guard g;
  bool s = startedFlag;
  startedFlag = false;
  return s;
}
