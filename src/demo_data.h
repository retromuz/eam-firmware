// Demo / simulator mode (DEMO_MODE in board_config.h): makes up a plausible, continuously
// changing set of readings for every source the pages show - DME (K-Line), I-Bus, PT-CAN
// torque, the wideband status flag and the USB-C PD port - so the screens can be shown
// or checked on the bench with nothing connected.
//
// It only replaces what is DISPLAYED (and logged). The real buses are not polled for
// display, and the real USB-C port keeps running from its own hardware: in demo mode the
// screen may show a PD contract while the actual port has nothing attached.
#pragma once

#include <Arduino.h>

#include "can_client.h"
#include "dme_signals.h"
#include "ibus_client.h"
#include "pd_source.h"

struct DemoData {
  float signals[SIG_COUNT];
  IkeTelemetry ike;
  CanTorque torque;
  PdStatus pd;
};

// Advances the simulation to `nowMs` and fills `out`. Call once per sample.
void demoUpdate(uint32_t nowMs, DemoData &out);
