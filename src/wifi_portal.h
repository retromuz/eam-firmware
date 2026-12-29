// Wi-Fi log download: the dashboard runs its own Wi-Fi network (access point) and a small
// web page at http://192.168.4.1 that lists the files on the SD card, downloads them and
// deletes old logs. No app or cable needed - any phone or laptop browser works.
//
// Wi-Fi goes through the module's ESP32-C6 co-processor (ESP-Hosted over SDIO, set up by
// the Arduino core). That needs the C6 to be running ESP-Hosted's firmware, which these
// modules normally ship with; begin() reports whether the C6 answered.
//
// Sharing the card with other users of it:
//   - The web server runs in its own FreeRTOS task, so a long download never stalls the
//     display, the buses or the logger.
//   - Each request takes SdLogger::lockCardShared() for its duration, so it works while a
//     video or slideshow is playing. While the card is handed to a computer as a USB
//     drive, the gate is held by UsbDrive and the page says so instead of touching it.
//   - The log file being written right now can't be downloaded or deleted; stop logging
//     (settings overlay) first. All other files can be downloaded while logging continues.
//   - Only .csv files can be deleted from the page.
//
// Wi-Fi is off at power-on (unless WIFI_START_ON_BOOT) and is switched on/off from the
// settings overlay (long press, then "Wi-Fi"; main.cpp). The password is a random
// 8-digit hex number made once and kept in the internal flash (NVS), so phones that have
// joined before rejoin by themselves; "New Wi-Fi password" in the settings overlay makes
// a new one (newPassword()). The status row shows the network name and password while
// Wi-Fi is on, until a device joins. Network name and channel are in board_config.h
// (WIFI_AP_*).
#pragma once

#include <Arduino.h>

class SdLogger;

class WifiPortal {
 public:
  // Loads the saved password (makes and saves one the first time) and starts the (idle)
  // web server task. Wi-Fi itself
  // stays off. Call once in setup(), after the SD card has been mounted. Returns false
  // if Wi-Fi is disabled (WIFI_PORTAL_ENABLED) or the task could not be created.
  bool begin(SdLogger &logger);

  // Brings up the access point and the web page. Blocks for a second or two while the
  // ESP32-C6 starts. Returns false (and leaves Wi-Fi off) if the C6 did not respond or
  // the access point could not be started.
  bool start();

  // Takes the access point down and stops the web page.
  void stop();

  // start() if off, stop() if on. Returns running().
  bool toggle();

  // True while the access point is up.
  bool running() const;

  // Number of phones/laptops currently joined. Cheap enough to poll about once a second
  // from loop(); 0 when not running.
  uint8_t clientCount() const;

  // The Wi-Fi password (8 hex digits), or "" before begin(). The pointer stays the same
  // when newPassword() changes it.
  const char *password() const;
  // Replaces the password with a new random one and saves it. If Wi-Fi is on it is
  // restarted with the new password (joined devices drop off; blocks like start()).
  // Returns false if the new password could not be saved to flash.
  bool newPassword();

  // The web page's address (the access point's IP, normally "192.168.4.1"), or "" before
  // the first start().
  const char *address() const;
};
