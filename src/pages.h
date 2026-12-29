// Dashboard page layouts for the single 960x400 landscape screen.
//
// Every page shares the same frame: a status row along the top (page name on the left,
// DME / CAN / IBUS / O2 bus indicators and "REC" on the right), the page's own content
// in the middle - gauges in the left half, a scrolling graph in the right half - and a
// USB-C power strip along the bottom showing the charging port's voltage, current and
// power. The button cycles the page index (see button.h).
//
// The four vehicle data sources are independent - any combination can be connected.
// The status row shows which are live, and the torque page falls back to "NO SIGNAL"
// rather than showing stale data when its bus is down.
#pragma once

#include <Arduino_GFX_Library.h>

#include "can_client.h"
#include "dme_signals.h"
#include "ibus_client.h"
#include "nav_ble.h"
#include "pd_source.h"
#include "ui.h"

// Snapshot of which buses are currently live - passed to every page.
struct BusStatus {
  bool dme = false;
  bool dmeOff = false;          // K-Line switched off in settings (OBD diagnostics)
  bool dmeMs43 = false;         // the DME is an MS43 (M54 engine), not the M3's MSS54
  // Fresh PT-CAN readings from the DME's broadcasts, NAN when not available.
  float canCoolantC = NAN;
  float canOilC = NAN;
  float canPedalPercent = NAN;
  bool canBus = false;
  bool ibus = false;
  bool wideband = false;       // wideband O2 (14point7 Spartan 3) CAN bus
  bool widebandSeen = false;   // a frame has come on its bus since boot (else "O2" is hidden)
  bool sdLogging = false;      // SD card CSV logging active
  bool sdCardPresent = false;  // SD card mounted (regardless of whether logging is on)
  bool usbDrive = false;       // SD card shared with a computer/phone over USB (usb_drive.h)
  bool wifiOn = false;         // the dashboard's Wi-Fi network is up (wifi_portal.h)
  bool wifiClient = false;     // a phone/laptop is joined to it
  const char *wifiSsid = "";      // the dashboard's Wi-Fi network name
  const char *wifiPassword = "";  // the Wi-Fi password (kept in flash), shown until a device joins
  const char *wifiAddress = "";   // the web page's IP address, shown once a device has joined
  const char *clockText = "";     // car clock for the status row, e.g. "17:49"; "" if unknown
  const char *dateText = "";      // car date after the clock, e.g. "25.12.2026"; "" if unknown
  const char *batteryText = "";   // battery voltage next to the clock, e.g. "12.7V"; "" if unknown
  bool batteryAlarm = false;      // battery below/above BATTERY_LOW_V/HIGH_V: shown in red
  int8_t fwUpdatePercent = -1;    // a firmware update arriving from the phone: 0..100, else -1
  // The phone link (nav_ble.h), shown as PHONE in the status row like the buses: green when
  // a paired phone is connected, amber when a phone is connected but not paired, red when
  // none is (or Bluetooth is off). PhoneLink::Hidden leaves it out (NAV_BLE_ENABLED false).
  enum class PhoneLink : uint8_t { Hidden, None, NotPaired, Connected };
  PhoneLink phone = PhoneLink::Hidden;
};

// The firmware-update indicator: a ring that fills clockwise from 12 o'clock with `percent`,
// around a down arrow (it's downloading). 26 px across, centred on (cx, cy). The status row
// draws it in its middle while an update arrives from the phone; over a video or photo,
// main.cpp draws it at the same place.
void drawFirmwareRing(Arduino_GFX *gfx, int16_t cx, int16_t cy, uint8_t percent);
constexpr int16_t FIRMWARE_RING_R = 13;
constexpr int16_t STATUS_ROW_CENTER_Y = 15;

// Page 0 "ENGINE": RPM and MAP gauges, coolant/oil/intake/ambient temperatures (ambient
// from the I-Bus), knock retard per cylinder graph + average knock adaptation. RPM falls
// back to the I-Bus broadcast if the DME K-Line is down (see main.cpp's resolveRpm()).
void renderPage0(Arduino_GFX *gfx, const float signals[SIG_COUNT], const BusStatus &bus,
                 const IkeTelemetry &ike, float resolvedRpm, bool rpmFromIbus,
                 const LineGraph &knockGraph, float knockAdaptAvgDeg, const PdStatus &pd);

// Page 1 "DRIVELINE": speed, throttle/pedal/lambda-integrator bars, an I-Bus speed/RPM
// cross-check line, VANOS actual-vs-target graph.
void renderPage1(Arduino_GFX *gfx, const float signals[SIG_COUNT], const BusStatus &bus,
                 const IkeTelemetry &ike, const LineGraph &vanosGraph, const PdStatus &pd);

// Page 2 "TORQUE": engine torque (Nm, PT-CAN) and derived power (PS) - staircase gauge,
// big numbers and a history graph. "NO SIGNAL" until CAN_TORQUE_ID is confirmed and the
// bus is connected.
void renderPage2(Arduino_GFX *gfx, const BusStatus &bus, const CanTorque &torque, float powerPs,
                 const LineGraph &torquePowerGraph, const PdStatus &pd);

// Page 4 "USB-C POWER" (PAGE_USB_C; renderPage3 for historical reasons): the charging port in large type - voltage, current, power, what
// the connected device negotiated and any converter fault.
void renderPage3(Arduino_GFX *gfx, const BusStatus &bus, const PdStatus &pd);

// Pages 5 "VIDEO" and 6 "PHOTOS" while nothing is on screen: the status row and a
// message saying why (no card, no files, car moving, ...). While a video plays or a photo
// is shown, VideoPlayer / PhotoSlideshow draw full-screen instead and this isn't drawn.
void renderMediaPage(Arduino_GFX *gfx, const BusStatus &bus, const char *title,
                     const char *line1, const char *line2, const char *hint);

// Page 3 "NAV": the phone's next turn (nav_ble.h) - the Google Maps arrow on the left
// (`icon`, NAV_ICON_BYTES of 4-bit alpha, or null), the distance to it in large type, the
// instruction under it and the trip summary (time / distance left, arrival) at the
// bottom. Without a phone or a route it says what is missing.
void renderNavPage(Arduino_GFX *gfx, const BusStatus &bus, const NavState &nav,
                   const uint8_t *icon, uint32_t nowMs, const PdStatus &pd);

// Settings overlay, drawn over whatever page is on screen: a framed box with a title
// ("SETTINGS", or e.g. "SETTINGS > WI-FI" in a sub-menu), one
// row per option (label on the left, optional value such as "ON"/"OFF" on the right), the
// highlighted row outlined in amber, plus a hint line. While the button is held the
// outline fills from left to right: `holdProgress` 0..1, full once the press is long
// enough to select the option on release. `busyText`, if not null, replaces
// the hint while an option is being carried out (e.g. "Starting Wi-Fi...").
// `timeLeft` (1..0): the time left before the overlay closes by itself, drawn as a thin bar
// along the bottom that empties as it runs out; below 0 = no bar.
struct SettingsRow {
  const char *label;
  const char *value;  // "" for none
};
void drawSettingsOverlay(Arduino_GFX *gfx, const char *title, const SettingsRow *rows,
                         uint8_t count, uint8_t selected, float holdProgress,
                         const char *busyText, float timeLeft = -1.0f);

// "SD logging" indicator in the bottom-right corner: nothing when no card is present, a
// steady unfilled amber circle when a card is present but idle, a filled amber circle at
// `breatheBrightness` (0..1) while logging. Every page draws it once at full brightness;
// main.cpp redraws just this spot between page renders for the breathing effect.
void drawSdIndicator(Arduino_GFX *gfx, const BusStatus &bus, float breatheBrightness);

// Screen rectangle drawSdIndicator() touches, for PanelDisplay::flushRect().
constexpr int16_t SD_INDICATOR_RADIUS = 10;
constexpr int16_t SD_INDICATOR_CX = 960 - 22;
constexpr int16_t SD_INDICATOR_CY = 400 - 18;
constexpr int16_t SD_INDICATOR_RECT_X = SD_INDICATOR_CX - SD_INDICATOR_RADIUS - 1;
constexpr int16_t SD_INDICATOR_RECT_Y = SD_INDICATOR_CY - SD_INDICATOR_RADIUS - 1;
constexpr int16_t SD_INDICATOR_RECT_SIZE = SD_INDICATOR_RADIUS * 2 + 3;
