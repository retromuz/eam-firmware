// Wideband O2/lambda client for a 14point7 Spartan 3 on CAN bus 2 (ESP32-P4 TWAI
// controller 1 + TCAN1044 transceiver U4). The earlier ESP32-S3 board needed an external
// MCP2515 for this second bus; the ESP32-P4 has three TWAI controllers of its own.
//
// Decodes the Spartan 3's factory-default CAN profile (SETCANFORMAT0) - see
// board_config.h's WIDEBAND_* constants and README "Wideband O2". Never transmits; see
// WIDEBAND_LISTEN_ONLY in board_config.h for whether it acknowledges.
#pragma once

#include <Arduino.h>

#include "twai_port.h"

// `valid` is gated on the Spartan 3's own Status byte reading "normal operation" (3), so
// a sensor that is still heating up reports as unavailable rather than showing a
// meaningless Lambda value.
struct WidebandLambda {
  bool valid = false;
  float lambda = 0.0f;
  float sensorTempC = 0.0f;
  uint8_t status = 0;
  uint32_t updateMs = 0;
};

class WidebandClient {
 public:
  bool begin(uint8_t controllerId, int txPin, int rxPin, int stbPin, uint32_t bitrate,
             bool listenOnly);

  // Call every loop() iteration. Non-blocking: drains whatever frames are queued.
  void poll();

  bool driverOk() const { return _port.ok(); }
  uint32_t lastFrameMs() const { return _lastFrameMs; }

  const WidebandLambda &lambda() const { return _lambda; }

 private:
  void handleMessage(const twai_message_t &message);

  TwaiPort _port;
  uint32_t _lastFrameMs = 0;
  WidebandLambda _lambda;
};
