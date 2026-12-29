// USB-C Power Delivery source for the V2.2 board's charging port.
//
// The ESP32-P4 is the PD policy engine: a FUSB302B (fusb302.*) handles the CC wire and a
// TPS55289 buck-boost (tps55289.*) makes VBUS from the fused 12 V rail. This module ties
// them together:
//   - VBUS is OFF until a device is attached (as USB-C requires), then comes up at 5 V.
//   - It advertises the fixed voltages in PD_SOURCE_VOLTAGES_MV at up to PD_MAX_CURRENT_MA,
//     capped at PD_MAX_POWER_MW per profile (see pdProfileMaxMa() in board_config.h),
//     and moves VBUS to whichever one the device requests.
//   - A device that does not speak PD simply gets 5 V (with the 3 A Type-C current
//     advertisement on the CC pull-up).
//   - Unplugging, a Hard Reset from the device, or a converter fault takes VBUS back to
//     0 V.
//   - With the TMP1075 next to U18 fitted, the power budget steps down as U18 heats up
//     (PD_THERMAL_* in board_config.h): PD devices get new, lower Source_Capabilities,
//     plain USB-C devices a lower Type-C advertisement, and the output switches off at
//     PD_THERMAL_OFF_C until it has cooled. Without the sensor nothing changes.
//
// PD has reply deadlines of a few tens of milliseconds, far tighter than the main loop
// (which can sit in a DS2 exchange for seconds) could meet, so all of this runs in its
// own FreeRTOS task. That task is the only code that touches the PD I2C bus; the rest of
// the firmware just reads a snapshot via status().
#pragma once

#include <Arduino.h>

#include "board_config.h"

enum class PdState : uint8_t {
  Disabled,     // PD hardware did not answer at boot; port stays off
  Unattached,   // nothing plugged in, VBUS off
  AttachWait,   // a sink's Rd seen; waiting for it to stay put before turning VBUS on
  PoweringUp,   // device attached, bringing VBUS up to 5 V
  Negotiating,  // advertising capabilities / waiting for the device's request
  Transition,   // request accepted, moving VBUS to the new voltage
  Contract,     // PD contract in place
  TypeCOnly,    // device attached but does not speak PD: plain 5 V
  Recovering,   // Hard Reset in progress, VBUS cycling through 0 V
  Fault,        // converter reported a fault; output off, retrying shortly
  OverPower,    // drew more than the budget + margin: output off until the device is unplugged
  OverTemp,     // U18 too hot (PD_THERMAL_OFF_C): output off until it cools down
};

const char *pdStateName(PdState state);

struct PdStatus {
  PdState state = PdState::Disabled;
  bool outputOn = false;
  uint16_t voltageMv = 0;         // voltage the converter is set to (0 when off) - not a measurement
  uint16_t contractMa = 0;        // current the device asked for (0 without a PD contract)
  bool currentValid = false;      // false when current sensing is disabled/unavailable
  uint16_t currentMa = 0;         // measured output current
  uint32_t powerMw = 0;           // voltageMv x currentMa
  bool faultShortCircuit = false; // latched until the next attach
  bool faultOverCurrent = false;
  bool faultOverVoltage = false;

  // The attached device and its last PD Request (all cleared on detach).
  uint8_t ccPin = 0;              // CC pin the device was found on (1/2), 0 = none
  bool requestSeen = false;       // a Request has arrived since the device was attached
  bool requestAccepted = false;   // ... and was accepted (false = rejected)
  uint8_t requestedProfile = 0;   // 1-based position in PD_SOURCE_VOLTAGES_MV
  uint16_t requestedMv = 0;       // voltage of that profile
  uint16_t requestedMa = 0;       // operating current asked for
  uint16_t requestedMaxMa = 0;    // maximum operating current asked for
  bool capabilityMismatch = false;// the device would like more than is offered
  uint16_t currentLimitMa = 0;    // converter current limit in force (0 when off)
  uint32_t overPowerMw = 0;       // power measured when the over-power cut-out tripped
  uint16_t overPowerMv = 0;       // ... at this voltage
  uint32_t overPowerLimitMw = PD_OVER_POWER_LIMIT_MW;  // ... and the limit it went over

  // Thermal limit (PD_THERMAL_* in board_config.h).
  bool tempSensor = false;        // the temperature sensor was found
  bool tempValid = false;         // tempC is a current reading
  float tempC = 0.0f;             // board temperature at U18 (smoothed)
  uint32_t budgetMw = PD_MAX_POWER_MW;  // power budget in force (lower while hot)
};

class PdSource {
 public:
  // Brings up the I2C bus and both chips and starts the PD task. Returns false if either
  // chip did not answer; the port then stays off and status().state is Disabled.
  bool begin();

  // Thread-safe snapshot for the UI and the CSV log.
  PdStatus status();
};
