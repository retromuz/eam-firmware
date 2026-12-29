// PT-CAN client (CAN bus 1: ESP32-P4 TWAI controller 0 + TCAN1044 transceiver U8).
// Listen-only: this dashboard is a read-only tap and must never transmit on the car's
// powertrain CAN bus (which also carries DSC/EGS traffic) - in listen-only mode the
// controller will not even send ACK bits, let alone data frames.
//
// CAN_TORQUE_ID in board_config.h is unset until confirmed against the car; until then
// this client only logs what it sees (see README "Finding the torque message").
#pragma once

#include <Arduino.h>

#include "twai_port.h"

struct CanTorque {
  bool valid = false;
  float torqueNm = 0.0f;
  uint32_t updateMs = 0;
};

// The DME's PT-CAN broadcasts, every 10-20 ms. Confirmed on the car against the
// cluster's I-Bus figures:
//   DME1 (0x316) bytes 2-3, low byte first, / 6.4      engine speed [rpm]
//   DME2 (0x329) byte 1 * 0.75 - 48                     coolant [deg C]
//   DME2 (0x329) byte 5, 0..254                         accelerator pedal [%]
//   DME4 (0x545) byte 4 - 48                            oil temperature [deg C]
struct CanEngine {
  bool rpmValid = false;
  float rpm = 0.0f;
  uint32_t rpmUpdateMs = 0;
  bool dme2Valid = false;  // coolant and pedal
  float coolantC = 0.0f;
  float pedalPercent = 0.0f;
  uint32_t dme2UpdateMs = 0;
  bool oilValid = false;
  float oilC = 0.0f;
  uint32_t oilUpdateMs = 0;
};

class CanClient {
 public:
  bool begin(uint8_t controllerId, int txPin, int rxPin, int stbPin, uint32_t bitrate);

  // Call every loop() iteration. Non-blocking: drains whatever frames are queued.
  void poll();

  // True once the TWAI driver started (does not mean a live bus - use lastFrameMs()).
  bool driverOk() const { return _port.ok(); }
  uint32_t lastFrameMs() const { return _lastFrameMs; }

  const CanTorque &torque() const { return _torque; }
  const CanEngine &engine() const { return _engine; }

 private:
  void handleMessage(const twai_message_t &message);

  TwaiPort _port;
  uint32_t _lastFrameMs = 0;
  CanTorque _torque;
  CanEngine _engine;
};
