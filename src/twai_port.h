// One CAN bus on one of the ESP32-P4's built-in TWAI controllers, through a TCAN1044
// transceiver. The V2.2 board has two of these (PT-CAN and the wideband O2 bus), so the
// bring-up, receive and sniff-logging code that used to be duplicated between
// can_client.* and the MCP2515-based wideband_client.* lives here once.
//
// Receive-only: nothing in this firmware ever queues a frame for transmission. In
// listen-only mode the controller does not even acknowledge frames.
#pragma once

#include <Arduino.h>

#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#include "driver/twai.h"

class TwaiPort {
 public:
  // Drives stbPin low (TCAN1044 standby control, pulled high on the board) and starts
  // TWAI controller `controllerId` on the given pins. `tag` prefixes this bus's serial
  // log lines. Returns false if the driver failed to start.
  bool begin(uint8_t controllerId, int txPin, int rxPin, int stbPin, uint32_t bitrate,
             bool listenOnly, const char *tag);

  // Non-blocking: fetches the next queued frame, if any.
  bool receive(twai_message_t &message);

  // Logs a frame the first time its ID is seen, then at most once a second per ID.
  void logForSniffing(const twai_message_t &message);

  bool ok() const { return _handle != nullptr; }

 private:
  twai_handle_t _handle = nullptr;
  const char *_tag = "CAN";

  static constexpr uint8_t MAX_TRACKED_IDS = 32;
  uint32_t _trackedIds[MAX_TRACKED_IDS]{};
  uint32_t _trackedLastLogMs[MAX_TRACKED_IDS]{};
  uint8_t _trackedCount = 0;
};
