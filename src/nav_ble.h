// Turn-by-turn navigation from the phone over Bluetooth LE (NAV page).
//
// The phone app (eam-app) reads Google Maps' navigation notification
// and writes the next manoeuvre - distance, instruction, trip summary and the arrow
// icon - to a GATT service here. The protocol is in docs/nav_ble_protocol.md.
//
// Bluetooth goes through the module's ESP32-C6, like Wi-Fi: the C6's ESP-Hosted firmware
// (make c6-flash) carries the BLE controller, and the Arduino core's BLE library runs the
// NimBLE host on the P4 and talks to it over the same SDIO link. Wi-Fi and BLE can be on
// together. begin() brings the link up in a background task, so a C6 without its firmware
// only costs a log line.
//
// Pairing: the navigation writes are only accepted from a bonded phone over an encrypted,
// authenticated link. openPairing() (settings overlay "Pair phone" on the NAV page) lets
// a new phone pair for NAV_PAIRING_WINDOW_MS: the dashboard shows a 6-digit passkey,
// typed in on the phone. The bonds are kept in the internal flash (NimBLE's store, up to
// 3 phones); forgetPhones() clears them. Outside the window nothing new can pair, and a
// connection that isn't from a paired phone is dropped after NAV_UNPAIRED_DROP_MS.
//
// The BLE callbacks run in the NimBLE host task; everything they write is behind a mutex,
// and the page reads a copy with snapshot() / copyIcon().
#pragma once

#include <Arduino.h>

constexpr int16_t NAV_ICON_W = 96;
constexpr int16_t NAV_ICON_H = 96;
constexpr size_t NAV_ICON_BYTES = NAV_ICON_W * NAV_ICON_H / 2;  // 4-bit alpha

// The route bar (Android 16+ Google Maps): the trip as coloured traffic segments, how far
// along it the car is, and points (e.g. stops). Positions are 0..NAV_ROUTE_SCALE.
constexpr uint16_t NAV_ROUTE_SCALE = 1000;
constexpr uint8_t NAV_ROUTE_MAX_SEGMENTS = 12;
constexpr uint8_t NAV_ROUTE_MAX_POINTS = 6;
struct NavRouteMark {
  uint16_t pos;    // a segment's end, or a point's position
  uint16_t color;  // RGB565
};

struct NavState {
  bool started = false;        // BLE is up and advertising
  bool failed = false;         // BLE could not start (no C6 firmware?)
  bool connected = false;      // a phone is connected
  bool authenticated = false;  // ... over an encrypted link with a paired phone
  bool active = false;         // the phone says a route is being followed
  bool hasIcon = false;        // copyIcon() has the arrow for this manoeuvre
  uint32_t updatedMs = 0;      // millis() of the last NAV_STATE write (0 = never)
  uint32_t version = 0;        // goes up with every change, for "redraw?" checks
  uint16_t iconId = 0;
  char distance[25] = "";
  char instruction[121] = "";
  char trip[61] = "";
  bool hasRoute = false;   // the phone sent a route bar
  uint16_t routeProgress = 0;
  uint8_t routeSegments = 0;
  uint8_t routePoints = 0;
  NavRouteMark segment[NAV_ROUTE_MAX_SEGMENTS];  // in order; the last ends at the scale
  NavRouteMark point[NAV_ROUTE_MAX_POINTS];

  // Pairing
  uint8_t pairedPhones = 0;     // bonds in flash
  bool pairing = false;         // the pairing window is open
  uint32_t pairingLeftMs = 0;   // ... for this much longer
  uint32_t passkey = 0;         // shown while pairing; valid when passkeyShown
  bool passkeyShown = false;
  uint32_t pairedAtMs = 0;      // millis() of the last successful pairing (0 = none)
  uint32_t pairFailedAtMs = 0;  // millis() of the last failed one (0 = none)
};

// The phone's local date and time (CLOCK, docs/nav_ble_protocol.md), as last written.
struct NavPhoneClock {
  bool valid = false;        // one has arrived since power-on
  uint16_t year = 0;
  uint8_t month = 0, day = 0, hour = 0, minute = 0, second = 0;
  uint32_t receivedMs = 0;   // millis() when it arrived
  uint32_t seq = 0;          // +1 for every write
};

// Fault memory from the phone (DIAG, docs/nav_ble_protocol.md): one DS2 request to a
// control unit on the K-Line, run by the K-Line task (diag_kline.h).
constexpr uint8_t NAV_DIAG_MAX_REQUEST = 4;
constexpr uint8_t NAV_DIAG_DS2 = 0;  // request protocol: BMW DS2
constexpr uint8_t NAV_DIAG_KWP = 1;  // ... BMW KWP2000 (the DSC MK60)
constexpr uint8_t NAV_DIAG_PART_BYTES = 16;
// Reply results (byte 1 of every DIAG notification).
constexpr uint8_t NAV_DIAG_OK = 0;            // data: the whole DS2 reply
constexpr uint8_t NAV_DIAG_TIMEOUT = 1;       // nothing answered at that address
constexpr uint8_t NAV_DIAG_ECHO = 2;          // our own request didn't come back (wiring?)
constexpr uint8_t NAV_DIAG_BAD_LENGTH = 3;
constexpr uint8_t NAV_DIAG_CHECKSUM = 4;      // data: the reply as it came
constexpr uint8_t NAV_DIAG_REJECTED = 5;      // data: the reply (its status byte says why)
constexpr uint8_t NAV_DIAG_BUSY = 0x10;       // a request is still being worked on
constexpr uint8_t NAV_DIAG_NOT_ALLOWED = 0x11;  // not one of the requests let through
constexpr uint8_t NAV_DIAG_ENGINE_RUNNING = 0x12;  // clearing needs the engine stopped
constexpr uint8_t NAV_DIAG_LINK_OFF = 0x13;   // Settings: DME link off
struct NavDiagRequest {
  uint8_t seq = 0;
  uint8_t protocol = NAV_DIAG_DS2;
  uint8_t address = 0;
  uint8_t length = 0;
  uint8_t request[NAV_DIAG_MAX_REQUEST] = {};
};

// A firmware update sent by the phone app (docs/nav_ble_protocol.md, "Firmware update").
enum class NavFwPhase : uint8_t { Idle = 0, Receiving = 1, Done = 2, Failed = 3 };
struct NavFirmware {
  NavFwPhase phase = NavFwPhase::Idle;
  uint8_t percent = 0;
  char version[24] = "";  // known once the signed header has checked out
  char error[48] = "";    // why it failed
  uint32_t serial = 0;    // goes up with every change
};

class NavBle {
 public:
  // Starts Bluetooth in a background task (returns at once). Call once from setup().
  void begin();
  // From loop(): ends the pairing window when its time is up, drops unpaired connections.
  void update(uint32_t nowMs);
  NavState snapshot();
  // Copies the current arrow (NAV_ICON_BYTES) into `out` if it is icon `id`. Returns
  // false if that icon has not (fully) arrived.
  bool copyIcon(uint16_t id, uint8_t *out);
  // True once per start of navigation (inactive -> active), for switching to the page.
  bool takeStarted();

  // Lets a new phone pair for NAV_PAIRING_WINDOW_MS (a phone already connected is asked
  // to pair straight away). Returns false if Bluetooth isn't running.
  bool openPairing();
  void closePairing();
  bool pairingOpen();
  // The phone's clock, as last written (valid = false until one arrives).
  NavPhoneClock phoneClock();
  // The firmware update from the phone, if any. Done: installed - the caller restarts.
  NavFirmware firmware();

  // The phone's diagnosis request, if one is waiting and `accept` takes its address (the
  // K-Line or the I-Bus). Taken once; the next can only come after sendDiagReply().
  bool takeDiagRequest(NavDiagRequest &out, bool (*accept)(const NavDiagRequest &request));
  // Answers request `seq` (DIAG notify) and makes room for the next one.
  void sendDiagReply(uint8_t seq, uint8_t result, const uint8_t *data, uint16_t len);

  // Deletes every bond (and drops the connection); each phone has to pair again.
  void forgetPhones();
};
