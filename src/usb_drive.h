// USB drive mode: shares the SD card with a computer or phone plugged into the
// programming USB-C port (U14), so log files can be copied off without removing the
// card. The port then shows up as a USB drive alongside the existing USB serial port,
// so uploading firmware works exactly as before.
//
// The card is never used by both sides at once:
//   - It is only shared while SD logging is off. If a host connects while logging is
//     running, sharing starts as soon as logging is stopped (settings overlay).
//   - While it is shared, SdLogger::start() refuses to start logging.
//   - When the host ejects the drive, or the cable is unplugged, sharing stops and the
//     card is remounted locally so the firmware sees any files the host changed or
//     deleted. After an eject the drive stays away until the cable is reconnected.
//   - Sharing waits while the Wi-Fi download page is using the card, and the page
//     refuses requests while the card is shared (SdLogger::lockCard()).
//
// Requires the USB-OTG stack (ARDUINO_USB_MODE=0 in platformio.ini).
#pragma once

#include <Arduino.h>

class SdLogger;

class UsbDrive {
 public:
  // Call once in setup(), after the SD card has been mounted.
  void begin(SdLogger &logger);

  // Call from loop(). Starts or stops sharing as the host, logging and eject state change.
  void update();

  // True while the card is handed to the USB host.
  bool sharing() const;

  // True while a computer/phone has the USB drive open (mounted and not suspended).
  bool hostPresent() const;
};
