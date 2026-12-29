#include "pd_source.h"

#include <Wire.h>

#include "board_config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "fusb302.h"
#include "pd_protocol.h"
#include "tps55289.h"

namespace {
// Timers, named after the USB PD / Type-C specification values they implement.
constexpr uint32_t VBUS_ON_MS = 150;            // let 5 V settle before talking PD
constexpr uint32_t SEND_CAPS_INTERVAL_MS = 150; // tTypeCSendSourceCap
constexpr uint8_t SEND_CAPS_ATTEMPTS = 50;      // nCapsCount: after this, treat as non-PD
constexpr uint32_t SENDER_RESPONSE_MS = 32;     // tSenderResponse: Request must follow caps
constexpr uint32_t SRC_TRANSITION_MS = 30;      // tSrcTransition: wait after Accept
constexpr uint32_t SETTLE_UP_MS = 60;           // VBUS rising to the new level
constexpr uint32_t SETTLE_DOWN_MS = 60;         // after the last step of a downward ramp
// Lowering VBUS: the TPS55289 runs in forced PWM so it can pull VBUS down actively, but
// the energy taken out of the output capacitors (ours plus the device's) goes back into
// the 12 V input. A single 20 V -> 5 V step returns it within ~10 ms - enough to push a
// bench supply that cannot sink current into over-voltage shutdown (seen with a 12 V
// Xbox supply). Stepping down 1 V every 15 ms spreads it over ~225 ms, so the board's own
// consumption absorbs it. 20 -> 5 V then takes ~30 + 225 + 60 ms, well inside the
// device's 450 ms PS_RDY deadline (tPSTransition).
constexpr uint16_t RAMP_DOWN_STEP_MV = 1000;
constexpr uint32_t RAMP_DOWN_STEP_MS = 15;
constexpr uint32_t SRC_RECOVER_MS = 900;        // tSrcRecover: VBUS stays off after Hard Reset
constexpr uint32_t DETACH_DEBOUNCE_MS = 15;     // tPDDebounce
// AttachWait.SRC: VBUS only comes on once the sink's Rd has been seen without a break for
// tCCDebounce (100-200 ms). Laptops with one USB-C port are usually dual-role and try to
// become the source first (Try.SRC): they briefly swap their Rd for an Rp, then come back
// as a sink. Turning VBUS on at the first Rd and treating the gap as an unplug made such
// a laptop cycle "No device" <-> 5 V many times before it settled.
constexpr uint32_t CC_ATTACH_DEBOUNCE_MS = 150;
constexpr uint32_t ATTACH_WAIT_GIVE_UP_MS = 1500;  // Rd never settled: start looking again
constexpr uint32_t TX_TIMEOUT_MS = 30;
constexpr uint32_t FAULT_RETRY_MS = 2000;
constexpr uint8_t MAX_HARD_RESETS = 2;          // nHardResetCount
constexpr uint32_t HOUSEKEEPING_MS = 100;
// Missed-detach safeguard: if the CC pin cannot be read for this long while VBUS is on,
// nobody can tell whether the device is still there, so the output is switched off (as
// soon as I2C allows) and the device is detected and negotiated again from scratch. A
// device unplugged during an I2C stall must never leave 9-20 V on an empty port for the
// next plug-in.
constexpr uint32_t CC_BLIND_ABOVE_5V_MS = 50;
constexpr uint32_t CC_BLIND_AT_5V_MS = 500;
constexpr uint8_t MAX_I2C_ERRORS = 2;  // failed transfers before restarting the I2C driver
constexpr uint32_t INIT_RETRY_MS = 2000;  // while the PD chips are not found

Fusb302 fusb;
Tps55289 tps;

SemaphoreHandle_t statusMutex = nullptr;
PdStatus sharedStatus;

// Everything below is owned by the PD task.
PdState state = PdState::Disabled;
uint32_t stateSinceMs = 0;
uint8_t ccPin = 0;
uint8_t txMessageId = 0;
int8_t lastRxMessageId = -1;
bool awaitingRequest = false;
uint8_t capsAttempts = 0;
uint32_t nextCapsMs = 0;
uint8_t hardResets = 0;
uint16_t voltageMv = 0;
uint16_t contractMa = 0;
uint16_t currentLimitMa = 0;
// Last Request from the attached device, for the USB-C page (see PdStatus).
bool requestSeen = false, requestAccepted = false, requestMismatch = false;
uint8_t requestProfile = 0;
uint16_t requestMv = 0, requestMa = 0, requestMaxMa = 0;
uint16_t pendingMv = 0;
uint16_t pendingMa = 0;
bool transitionApplied = false;
bool rampingDown = false;
uint16_t rampMv = 0;
uint32_t nextRampMs = 0;
uint32_t settleUntilMs = 0;
uint32_t ccOpenSinceMs = 0;
bool ccOpenSeen = false;
// No toggle result for this long after a "no sink" reading = the cable was unplugged.
constexpr uint32_t NO_SINK_REPLUG_GAP_MS = 1000;
uint32_t lastCcReadMs = 0;    // last successful read of the attached CC pin
bool safeOffPending = false;  // output must go off and detection restart (see above)
FusbEvents events;
uint32_t lastIrqReadMs = 0;
uint32_t lastHousekeepingMs = 0;
uint8_t i2cErrors = 0;
uint32_t lastInitTryMs = 0;
float currentMaFiltered = 0.0f;
uint32_t overPowerSinceMs = 0;  // when the power first went over the limit (0 = not over)
uint32_t overPowerMw = 0;       // reading that tripped the cut-out (shown until unplugged)
uint16_t overPowerMv = 0;
uint32_t overPowerLimitMw = PD_OVER_POWER_LIMIT_MW;
// Thermal limit (PD_THERMAL_*). budgetMw is what the port offers right now; a change while
// a device is attached is applied by applyBudget() from step().
uint32_t budgetMw = PD_MAX_POWER_MW;
uint32_t budgetChangedMs = 0;   // for PD_OVER_POWER_GRACE_MS
bool budgetPending = false;     // budget changed, not yet passed on to the attached device
bool renegotiating = false;     // new Source_Capabilities sent to a device that had a contract
bool tempSensor = false;        // TMP1075 found at PD_TEMP_SENSOR_ADDR
bool tempValid = false;
float tempC = 0.0f;
uint8_t tempFailures = 0;
uint32_t lastTempReadMs = 0;
int8_t thermalLevel = 0;        // 0 = full power, n = PD_THERMAL_STEPS[n - 1] in force
uint32_t thermalLevelSinceMs = 0;
bool faultShortCircuit = false, faultOverCurrent = false, faultOverVoltage = false;

bool due(uint32_t now, uint32_t deadline) { return static_cast<int32_t>(now - deadline) >= 0; }

void enter(PdState next) {
  // Log the outcomes worth seeing; the intermediate steps would only add noise.
  if (next != state && (next == PdState::Contract || next == PdState::TypeCOnly)) {
    if (next == PdState::Contract) {
      Serial.printf("PD: contract - %u mV, device asked for %u mA\n",
                    static_cast<unsigned>(voltageMv), static_cast<unsigned>(contractMa));
    } else {
      Serial.println("PD: device does not speak USB PD - plain 5 V");
    }
  }
  if (next != PdState::Negotiating && next != PdState::Transition) renegotiating = false;
  state = next;
  stateSinceMs = millis();
}

void outputOff() {
  tps.enableOutput(false);
  voltageMv = 0;
  contractMa = 0;
  currentLimitMa = 0;
}

// Type-C current advertisement for a device that doesn't use PD, from the budget at 5 V.
uint8_t rpLevel() { return budgetMw >= 15000 ? 2 : budgetMw >= 7500 ? 1 : 0; }

bool outputOn5V() {
  uint16_t limit = pdLimitMa(5000, budgetMw);
  bool ok = tps.setVoltageMv(5000) && tps.setCurrentLimitMa(limit) && tps.enableOutput(true);
  if (ok) {
    voltageMv = 5000;
    currentLimitMa = limit;
    lastCcReadMs = millis();  // the CC pin was just measured by the attach detection
  }
  return ok;
}

// `reason` goes to the serial log, so a FAULT on screen can be traced to its cause.
void enterFault(const char *reason) {
  Serial.printf("PD: FAULT - %s (retrying in %u ms)\n", reason, static_cast<unsigned>(FAULT_RETRY_MS));
  outputOff();
  enter(PdState::Fault);
}

// Returns false if the FUSB302B could not be put back into attach detection.
bool goUnattached() {
  outputOff();
  requestSeen = requestAccepted = requestMismatch = false;
  requestProfile = 0;
  requestMv = requestMa = requestMaxMa = 0;
  overPowerSinceMs = 0;
  overPowerMw = 0;
  overPowerMv = 0;
  budgetPending = false;  // the next device is offered the budget as it is then
  bool toggling = fusb.startSourceToggle();
  events = FusbEvents();
  ccPin = 0;
  ccOpenSeen = false;
  hardResets = 0;
  enter(PdState::Unattached);
  return toggling;
}

void requestSafeOff(const char *why) {
  if (!safeOffPending) Serial.printf("PD: %s - output off, detecting the device again\n", why);
  safeOffPending = true;
}

// Carries out a requested safe-off. Retried every pass until both the converter has
// confirmed "output off" and attach detection has restarted.
bool trySafeOff() {
  if (!tps.enableOutput(false)) return false;  // still no I2C - try again next pass
  voltageMv = 0;
  return goUnattached();
}

// The PD bus has stopped answering. Logs the line levels (a chip holding SDA low is the
// classic I2C hang), clocks SCL nine times and sends a STOP to free a stuck chip, restarts
// the I2C driver and logs which chips answer again.
void clearI2cBusLines(int &sdaBefore, int &sclBefore, int &sdaAfter, int &sclAfter);

// Returns true if both chips answer afterwards.
bool recoverI2cBus() {
  static uint32_t lastRecoveryMs = 0;
  uint32_t now = millis();
  if (lastRecoveryMs != 0 && now - lastRecoveryMs < 200) return true;  // just did one
  lastRecoveryMs = now;
  Wire.end();
  int sdaBefore, sclBefore, sdaAfter, sclAfter;
  clearI2cBusLines(sdaBefore, sclBefore, sdaAfter, sclAfter);

  Wire.begin(PD_I2C_SDA_PIN, PD_I2C_SCL_PIN, PD_I2C_HZ);
  Wire.beginTransmission(PD_TPS55289_I2C_ADDR);
  uint8_t tpsAck = Wire.endTransmission();
  Wire.beginTransmission(PD_FUSB302_I2C_ADDR);
  uint8_t fusbAck = Wire.endTransmission();
  Serial.printf("PD: I2C bus recovery - lines before SDA=%d SCL=%d, after SDA=%d SCL=%d; "
                "TPS55289 %s (%u), FUSB302B %s (%u)\n",
                sdaBefore, sclBefore, sdaAfter, sclAfter, tpsAck == 0 ? "answers" : "silent",
                tpsAck, fusbAck == 0 ? "answers" : "silent", fusbAck);
  return tpsAck == 0 && fusbAck == 0;
}

// Frees a bus left mid-transfer: if the ESP32 was reset (by an upload, a crash or the
// RESET button) while a chip was sending, that chip can still be holding SDA low - the
// PD chips stay powered from 12 V through the reset - and nothing on the bus works until
// it is clocked out. Nine SCL pulses and a STOP release it. Leaves both pins as inputs.
void clearI2cBusLines(int &sdaBefore, int &sclBefore, int &sdaAfter, int &sclAfter) {
  pinMode(PD_I2C_SDA_PIN, INPUT);
  pinMode(PD_I2C_SCL_PIN, INPUT);
  delayMicroseconds(10);
  sdaBefore = digitalRead(PD_I2C_SDA_PIN);
  sclBefore = digitalRead(PD_I2C_SCL_PIN);

  pinMode(PD_I2C_SCL_PIN, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) {
    digitalWrite(PD_I2C_SCL_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(PD_I2C_SCL_PIN, HIGH);
    delayMicroseconds(10);
  }
  pinMode(PD_I2C_SDA_PIN, OUTPUT_OPEN_DRAIN);  // STOP: SDA low -> high while SCL is high
  digitalWrite(PD_I2C_SDA_PIN, LOW);
  delayMicroseconds(10);
  digitalWrite(PD_I2C_SDA_PIN, HIGH);
  delayMicroseconds(10);
  pinMode(PD_I2C_SDA_PIN, INPUT);
  pinMode(PD_I2C_SCL_PIN, INPUT);
  sdaAfter = digitalRead(PD_I2C_SDA_PIN);
  sclAfter = digitalRead(PD_I2C_SCL_PIN);
}

// Reads the FUSB302B's interrupt registers when its INT_N line is low, and at least
// every 10 ms regardless (cheap insurance against a missed edge).
void collectEvents(bool force) {
  uint32_t now = millis();
  if (!force && digitalRead(PD_FUSB_INT_PIN) != LOW && now - lastIrqReadMs < 10) return;
  lastIrqReadMs = now;
  if (fusb.readInterrupts(events)) {
    if (i2cErrors > 0) i2cErrors--;
  } else {
    i2cErrors++;
  }
}

// Why the last transmit() failed: 1 = I2C write of the message failed, 2 = the FUSB302B
// gave up after its retries (no GoodCRC), 3 = neither reported within TX_TIMEOUT_MS,
// 4 = a Hard Reset arrived meanwhile.
uint8_t lastTxFailure = 0;

// Sends one message and waits for the port partner's GoodCRC (the FUSB302B retries on
// its own). Returns false if it was never acknowledged.
bool transmit(uint8_t type, const uint32_t *objects, uint8_t objectCount) {
  events.txSent = false;
  events.txFailed = false;
  if (!fusb.sendMessage(pd::makeHeader(type, txMessageId, objectCount), objects, objectCount)) {
    lastTxFailure = 1;
    return false;
  }
  uint32_t start = millis();
  while (millis() - start < TX_TIMEOUT_MS) {
    collectEvents(true);
    if (events.txSent) {
      events.txSent = false;
      txMessageId = (txMessageId + 1) & 0x7;
      return true;
    }
    if (events.txFailed || events.hardResetRx) break;
    vTaskDelay(1);
  }
  lastTxFailure = events.txFailed ? 2 : events.hardResetRx ? 4 : 3;
  events.txFailed = false;
  return false;
}

bool sendSourceCapabilities() {
  uint32_t pdos[PD_SOURCE_PDO_COUNT];
  for (uint8_t i = 0; i < PD_SOURCE_PDO_COUNT; i++) {
    pdos[i] = pd::makeFixedPdo(PD_SOURCE_VOLTAGES_MV[i], pdOfferMa(PD_SOURCE_VOLTAGES_MV[i], budgetMw),
                               i == 0);
  }
  return transmit(pd::DATA_SOURCE_CAPABILITIES, pdos, PD_SOURCE_PDO_COUNT);
}

void startNegotiation(uint32_t firstCapsDelayMs) {
  awaitingRequest = false;
  capsAttempts = 0;
  nextCapsMs = millis() + firstCapsDelayMs;
  enter(PdState::Negotiating);
}

// VBUS to 0 V, hold, then start again from 5 V. `send` = we are the one issuing the
// Hard Reset (as opposed to reacting to the device's).
void startHardReset(bool send) {
  if (send) fusb.sendHardReset();
  outputOff();
  events.hardResetRx = false;
  enter(PdState::Recovering);
}

void handleRequest(uint32_t rdo) {
  pd::Request request = pd::parseRequest(rdo);
  Serial.printf("PD: Request 0x%08lX - object %u, %u mA (max %u mA)%s\n", static_cast<unsigned long>(rdo),
                request.objectPosition, request.operatingMa, request.maxOperatingMa,
                request.capabilityMismatch ? ", capability mismatch" : "");
  bool valid = request.objectPosition >= 1 && request.objectPosition <= PD_SOURCE_PDO_COUNT &&
               request.operatingMa <=
                   pdOfferMa(PD_SOURCE_VOLTAGES_MV[request.objectPosition - 1], budgetMw);
  requestSeen = true;
  requestAccepted = valid;
  requestProfile = request.objectPosition;
  requestMv = (request.objectPosition >= 1 && request.objectPosition <= PD_SOURCE_PDO_COUNT)
                  ? PD_SOURCE_VOLTAGES_MV[request.objectPosition - 1]
                  : 0;
  requestMa = request.operatingMa;
  requestMaxMa = request.maxOperatingMa;
  requestMismatch = request.capabilityMismatch;
  if (!valid) {
    Serial.println("PD: Request invalid - Reject");
    transmit(pd::CTRL_REJECT, nullptr, 0);
    if (renegotiating) {
      // Renegotiating a lower budget (thermal limit) and the device still asks for more:
      // it must not keep drawing the old power, so start again from 0 V and the new offer.
      Serial.println("PD: device would not request within the lower budget - hard reset");
      startHardReset(true);
      return;
    }
    // With a contract in place it simply stays; without one, advertise again shortly.
    if (state != PdState::Contract) startNegotiation(1000);
    return;
  }
  if (!transmit(pd::CTRL_ACCEPT, nullptr, 0)) {
    Serial.println("PD: Accept not acknowledged - hard reset");
    startHardReset(true);
    return;
  }
  pendingMv = PD_SOURCE_VOLTAGES_MV[request.objectPosition - 1];
  pendingMa = request.operatingMa;
  transitionApplied = false;
  rampingDown = false;
  enter(PdState::Transition);
}

void handleMessage(uint16_t header, const uint32_t *objects) {
  uint8_t type = pd::headerType(header);
  uint8_t count = pd::headerObjectCount(header);
  int8_t id = static_cast<int8_t>(pd::headerMessageId(header));

  if (count == 0 && type == pd::CTRL_GOOD_CRC) return;  // acknowledgements of our own messages
  Serial.printf("PD: rx %s type %u, id %u, %u objects (header 0x%04X)\n", count ? "data" : "control",
                type, static_cast<unsigned>(id), count, header);
  bool softReset = (count == 0 && type == pd::CTRL_SOFT_RESET);
  if (!softReset && id == lastRxMessageId) return;  // retransmission of one we already handled
  lastRxMessageId = id;

  if (count > 0) {
    if (type == pd::DATA_REQUEST) handleRequest(objects[0]);
    return;  // other data messages (vendor defined, BIST, ...) are not for a simple charger
  }

  switch (type) {
    case pd::CTRL_SOFT_RESET:
      txMessageId = 0;
      lastRxMessageId = -1;
      if (transmit(pd::CTRL_ACCEPT, nullptr, 0)) {
        startNegotiation(0);
      } else {
        startHardReset(true);
      }
      break;
    case pd::CTRL_GET_SOURCE_CAP:
      // Informational: an existing contract stays as it is. While still negotiating,
      // this counts as the advertisement and restarts the wait for the Request.
      if (sendSourceCapabilities() && state == PdState::Negotiating) {
        awaitingRequest = true;
        stateSinceMs = millis();
      }
      break;
    case pd::CTRL_ACCEPT:
    case pd::CTRL_REJECT:
    case pd::CTRL_PS_RDY:
      break;  // replies to things this source never asks for
    default:
      // Role swaps, Get_Sink_Cap and anything else: this port is a source only.
      transmit(pd::CTRL_REJECT, nullptr, 0);
      break;
  }
}

void drainMessages() {
  bool listening = state == PdState::Negotiating || state == PdState::Transition ||
                   state == PdState::Contract || state == PdState::TypeCOnly;
  uint16_t header;
  uint32_t objects[pd::MAX_DATA_OBJECTS];
  // Bounded: a handler can change state, and a stuck FIFO must not hang the task.
  for (uint8_t i = 0; i < 8 && fusb.readMessage(header, objects, pd::MAX_DATA_OBJECTS); i++) {
    if (listening) handleMessage(header, objects);
  }
  events.messageRx = false;
}

// Returns true if the device has gone (state already changed to Unattached).
bool checkDetach(uint32_t now) {
  bool open = false;
  if (!fusb.readCcOpen(open)) {
    // Attach state unknown. Fine for a moment (the I2C recovery takes care of the bus),
    // but not for long with VBUS on.
    uint32_t limit = voltageMv > 5000 ? CC_BLIND_ABOVE_5V_MS : CC_BLIND_AT_5V_MS;
    if (tps.outputEnabled() && now - lastCcReadMs > limit) {
      requestSafeOff(voltageMv > 5000 ? "CC pin unreadable with VBUS above 5 V"
                                      : "CC pin unreadable with VBUS on");
      return true;
    }
    return false;
  }
  lastCcReadMs = now;
  if (!open) {
    ccOpenSeen = false;
    return false;
  }
  if (!ccOpenSeen) {
    ccOpenSeen = true;
    ccOpenSinceMs = now;
    return false;
  }
  if (now - ccOpenSinceMs < DETACH_DEBOUNCE_MS) return false;
  Serial.println(state == PdState::OverPower ? "PD: device unplugged - over-power cut-out reset"
                                              : "PD: device detached - VBUS off");
  if (!goUnattached()) requestSafeOff("could not restart attach detection after the detach");
  return true;
}

// Passes a changed power budget on to the attached device, once it is in a settled
// state: a PD device gets new Source_Capabilities (and must request again within them),
// a plain USB-C device a new Type-C current advertisement and converter limit.
void applyBudget() {
  if (!budgetPending) return;
  if (state == PdState::Contract) {
    budgetPending = false;
    Serial.printf("PD: offering %.1f W now - sending new Source_Capabilities\n", budgetMw / 1000.0);
    startNegotiation(0);
    renegotiating = true;
  } else if (state == PdState::TypeCOnly) {
    budgetPending = false;
    uint16_t limit = pdLimitMa(5000, budgetMw);
    if (!fusb.setRpLevel(rpLevel()) || !tps.setCurrentLimitMa(limit)) {
      enterFault("could not apply the new power budget (I2C)");
      return;
    }
    currentLimitMa = limit;
    static const char *const RP[] = {"default USB power", "1.5 A", "3 A"};
    Serial.printf("PD: offering %.1f W now - Type-C advertisement %s, converter limit %u mA\n",
                  budgetMw / 1000.0, RP[rpLevel()], static_cast<unsigned>(limit));
  } else if (state == PdState::Unattached || state == PdState::Fault ||
             state == PdState::OverPower || state == PdState::OverTemp) {
    budgetPending = false;  // nothing powered: the next attach uses the new budget anyway
  }
  // Other states (attaching, negotiating, changing voltage): try again when settled.
}

void step(uint32_t now) {
  if (safeOffPending) {
    if (trySafeOff()) {
      safeOffPending = false;
      Serial.println("PD: output off, looking for the device again");
    }
    return;
  }
  applyBudget();
  switch (state) {
    case PdState::Disabled:
      return;

    case PdState::OverTemp:
      // Output off; the port starts again from scratch once U18 has cooled down.
      if (tempValid && tempC < PD_THERMAL_RESUME_C) {
        Serial.printf("PD: cooled to %.1f C - USB-C port back on\n", tempC);
        if (!goUnattached()) requestSafeOff("could not restart attach detection after cooling");
      }
      return;

    case PdState::Unattached:
      if (!events.toggleDone) return;
      events.toggleDone = false;
      if (fusb.toggleResult() == 0) {
        fusb.startSourceToggle();  // accessory or glitch - keep looking
        return;
      } else {
        char cc1, cc2;
        ccPin = fusb.findSinkPin(cc1, cc2);
        if (ccPin == 0) {
          // Typically an e-marked cable plugged in with nothing (or nothing that sinks)
          // at the far end: its Ra stops the toggle but there is no device to power.
          // The toggle stops again within milliseconds while such a cable stays plugged in,
          // so log once per plug-in: a gap with no toggle result means it was unplugged.
          static char lastCc1 = 0, lastCc2 = 0;
          static uint32_t lastNoSinkMs = 0;
          bool newPlug = lastNoSinkMs == 0 || now - lastNoSinkMs > NO_SINK_REPLUG_GAP_MS;
          if (newPlug || cc1 != lastCc1 || cc2 != lastCc2) {
            Serial.printf("PD: CC1=%c CC2=%c (D = sink, A = cable/accessory, O = open) - no sink, waiting\n",
                          cc1, cc2);
            lastCc1 = cc1;
            lastCc2 = cc2;
          }
          lastNoSinkMs = now ? now : 1;
          fusb.startSourceToggle();
          return;
        }
        Serial.printf("PD: CC1=%c CC2=%c - sink on CC%u\n", cc1, cc2, static_cast<unsigned>(ccPin));
      }
      faultShortCircuit = faultOverCurrent = faultOverVoltage = false;
      // Rp (3 A) on the sink's pin, receiver/transmitter ready - VBUS still off.
      if (!fusb.configureAttachedSource(ccPin) || (rpLevel() < 2 && !fusb.setRpLevel(rpLevel()))) {
        enterFault("FUSB302B did not accept the attached-source setup (I2C)");
        return;
      }
      ccOpenSeen = false;
      ccOpenSinceMs = now;  // here: start of the current unbroken Rd stretch
      enter(PdState::AttachWait);
      return;

    case PdState::AttachWait: {
      bool open = true;
      if (!fusb.readCcOpen(open)) return;  // try again next pass
      if (open) {
        if (!ccOpenSeen) Serial.println("PD: Rd went away during attach debounce - waiting");
        ccOpenSeen = true;
        if (now - stateSinceMs >= ATTACH_WAIT_GIVE_UP_MS) {
          if (!goUnattached()) requestSafeOff("could not restart attach detection");
        }
        return;
      }
      if (ccOpenSeen) {
        ccOpenSeen = false;
        ccOpenSinceMs = now;  // Rd is back: restart the debounce
      }
      if (now - ccOpenSinceMs < CC_ATTACH_DEBOUNCE_MS) return;
      Serial.printf("PD: device attached on CC%u\n", static_cast<unsigned>(ccPin));
      ccOpenSeen = false;
      if (!outputOn5V()) {
        enterFault("TPS55289 did not accept 5 V / current limit / output enable (I2C)");
        return;
      }
      enter(PdState::PoweringUp);
      return;
    }

    case PdState::Recovering:
      if (now - stateSinceMs < SRC_RECOVER_MS) return;
      if (!fusb.resetPdLogic() || !fusb.configureAttachedSource(ccPin) ||
          (rpLevel() < 2 && !fusb.setRpLevel(rpLevel())) || !outputOn5V()) {
        enterFault("could not bring VBUS back after a Hard Reset (I2C)");
        return;
      }
      events = FusbEvents();
      ccOpenSeen = false;
      enter(PdState::PoweringUp);
      return;

    case PdState::OverPower:
      // Output stays off; the FUSB302B keeps Rp on the CC pin, so unplugging shows up as
      // an open CC - only that re-arms the port (no Hard Reset or message turns it back on).
      checkDetach(now);
      return;

    case PdState::Fault:
      if (now - stateSinceMs >= FAULT_RETRY_MS && !goUnattached()) {
        requestSafeOff("could not restart attach detection after a fault");
      }
      return;

    default:
      break;
  }

  // Attached states from here on.
  if (checkDetach(now)) return;
  if (events.hardResetRx) {
    Serial.println("PD: Hard Reset received from the device");
    startHardReset(false);
    return;
  }

  switch (state) {
    case PdState::PoweringUp:
      if (now - stateSinceMs >= VBUS_ON_MS) {
        txMessageId = 0;
        lastRxMessageId = -1;
        startNegotiation(0);
      }
      break;

    case PdState::Negotiating:
      if (awaitingRequest) {
        if (now - stateSinceMs < SENDER_RESPONSE_MS) break;
        // Capabilities were acknowledged but no Request followed.
        Serial.printf("PD: no Request within %u ms of Source_Capabilities (hard reset %u of %u)\n",
                      static_cast<unsigned>(SENDER_RESPONSE_MS), hardResets + 1u,
                      static_cast<unsigned>(MAX_HARD_RESETS));
        if (hardResets < MAX_HARD_RESETS || voltageMv > 5000) {
          hardResets++;
          startHardReset(true);
        } else {
          enter(PdState::TypeCOnly);
        }
      } else if (due(now, nextCapsMs)) {
        if (sendSourceCapabilities()) {
          Serial.printf("PD: Source_Capabilities acknowledged (after %u unanswered)\n", capsAttempts);
          awaitingRequest = true;
          stateSinceMs = millis();
        } else if (++capsAttempts == 1 || capsAttempts == SEND_CAPS_ATTEMPTS) {
          static const char *const WHY[] = {"?", "I2C write failed", "no GoodCRC after retries",
                                            "no TX result in time", "Hard Reset arrived"};
          Serial.printf("PD: Source_Capabilities attempt %u failed: %s\n", capsAttempts,
                        WHY[lastTxFailure < 5 ? lastTxFailure : 0]);
          fusb.dumpRegisters(capsAttempts == 1 ? "first failure" : "last failure");
        }
        if (!awaitingRequest && capsAttempts >= SEND_CAPS_ATTEMPTS && voltageMv > 5000) {
          // Renegotiating from a contract above 5 V (thermal limit) and the device has gone
          // quiet: never leave that voltage on - start again from 0 V.
          Serial.printf("PD: %u Source_Capabilities without a GoodCRC at %u mV - hard reset\n",
                        capsAttempts, static_cast<unsigned>(voltageMv));
          startHardReset(true);
        } else if (!awaitingRequest && capsAttempts >= SEND_CAPS_ATTEMPTS) {
          Serial.printf("PD: %u Source_Capabilities without a GoodCRC\n", capsAttempts);
          enter(PdState::TypeCOnly);  // nothing answers PD: leave plain 5 V on
        } else {
          nextCapsMs = millis() + SEND_CAPS_INTERVAL_MS;
        }
      }
      break;

    case PdState::Transition:
      if (!transitionApplied) {
        if (now - stateSinceMs < SRC_TRANSITION_MS) break;
        // Never raise VBUS without a fresh confirmation that the device is still there.
        if (pendingMv > voltageMv) {
          bool open = true;
          if (!fusb.readCcOpen(open) || open) {
            requestSafeOff("device not confirmed on CC before raising VBUS");
            break;
          }
          lastCcReadMs = now;
        }
        if (pendingMv >= voltageMv) {
          // Going up (or same): tighten the current limit first, then raise the voltage, so
          // the limit never exceeds what the lower-power profile allows meanwhile.
          if (!tps.setCurrentLimitMa(pdLimitMa(pendingMv, budgetMw)) || !tps.setVoltageMv(pendingMv)) {
            enterFault("TPS55289 did not accept the new voltage / current limit (I2C)");
            break;
          }
          currentLimitMa = pdLimitMa(pendingMv, budgetMw);
          voltageMv = pendingMv;
          settleUntilMs = millis() + SETTLE_UP_MS;
          transitionApplied = true;
          break;
        }
        // Going down: ramp in steps (see RAMP_DOWN_STEP_MV), then raise the current limit.
        if (!rampingDown) {
          rampingDown = true;
          rampMv = voltageMv;
          nextRampMs = now;
        }
        if (!due(now, nextRampMs)) break;
        nextRampMs = now + RAMP_DOWN_STEP_MS;
        rampMv = (rampMv - pendingMv > RAMP_DOWN_STEP_MV) ? rampMv - RAMP_DOWN_STEP_MV : pendingMv;
        if (!tps.setVoltageMv(rampMv)) {
          enterFault("TPS55289 did not accept the new voltage (I2C)");
          break;
        }
        voltageMv = rampMv;
        if (rampMv != pendingMv) break;
        rampingDown = false;
        if (!tps.setCurrentLimitMa(pdLimitMa(pendingMv, budgetMw))) {
          enterFault("TPS55289 did not accept the new current limit (I2C)");
          break;
        }
        currentLimitMa = pdLimitMa(pendingMv, budgetMw);
        settleUntilMs = millis() + SETTLE_DOWN_MS;
        transitionApplied = true;
      } else if (due(now, settleUntilMs)) {
        if (transmit(pd::CTRL_PS_RDY, nullptr, 0)) {
          contractMa = pendingMa;
          enter(PdState::Contract);
        } else {
          Serial.println("PD: PS_RDY not acknowledged - hard reset");
          startHardReset(true);
        }
      }
      break;

    default:
      break;  // Contract, TypeCOnly: nothing to do until a message or a detach
  }
}

// ---- Thermal limit ------------------------------------------------------------------
// TMP1075 (LM75-compatible): temperature register 00h, 12 bits left-justified, 1/16 C.
bool readTempSensor(float &celsius) {
  Wire.beginTransmission(PD_TEMP_SENSOR_ADDR);
  Wire.write(0x00);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(PD_TEMP_SENSOR_ADDR, static_cast<uint8_t>(2)) != 2) return false;
  int16_t raw = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  celsius = static_cast<float>(raw >> 4) * 0.0625f;
  return true;
}

void setBudget(uint32_t mw, const char *why) {
  if (mw == budgetMw) return;
  Serial.printf("PD: power budget %.1f W -> %.1f W (%s)\n", budgetMw / 1000.0, mw / 1000.0, why);
  budgetMw = mw;
  budgetChangedMs = millis();
  budgetPending = true;
}

// Reads the sensor every PD_TEMP_READ_MS and moves the power budget between the
// PD_THERMAL_STEPS (see board_config.h). PD task only.
void updateThermal() {
  if (!tempSensor) return;
  uint32_t now = millis();
  if (now - lastTempReadMs < PD_TEMP_READ_MS) return;
  lastTempReadMs = now;

  float c;
  if (!readTempSensor(c)) {
    if (tempFailures < 255) tempFailures++;
    if (tempFailures == 3) {
      tempValid = false;
      Serial.printf("PD: temperature sensor stopped answering - limiting to %.1f W\n",
                    PD_THERMAL_SENSOR_LOST_MW / 1000.0);
      setBudget(budgetMw < PD_THERMAL_SENSOR_LOST_MW ? budgetMw : PD_THERMAL_SENSOR_LOST_MW,
                "no temperature reading");
    }
    return;
  }
  if (tempFailures >= 3) Serial.println("PD: temperature sensor answering again");
  bool first = !tempValid;
  tempFailures = 0;
  tempC = first ? c : tempC + 0.3f * (c - tempC);  // ~3 s smoothing at 1 reading/s
  tempValid = true;

  // (Not from OverPower: that one stays latched until the device is unplugged.)
  if (tempC >= PD_THERMAL_OFF_C && state != PdState::OverTemp && state != PdState::Disabled &&
      state != PdState::OverPower) {
    Serial.printf("PD: OVER TEMP - %.1f C at U18 - output off until below %.0f C\n", tempC,
                  PD_THERMAL_RESUME_C);
    outputOff();
    currentMaFiltered = 0.0f;
    enter(PdState::OverTemp);
  }

  // The step the temperature calls for, going up at once and down only with hysteresis
  // and after PD_THERMAL_MIN_STEP_MS at the current level.
  int8_t level = 0;
  for (uint8_t i = 0; i < PD_THERMAL_STEP_COUNT; i++) {
    if (tempC >= PD_THERMAL_STEPS[i].aboveC) level = static_cast<int8_t>(i + 1);
  }
  if (level < thermalLevel) {
    bool coolEnough = tempC < PD_THERMAL_STEPS[thermalLevel - 1].aboveC - PD_THERMAL_HYSTERESIS_C;
    if (!coolEnough || now - thermalLevelSinceMs < PD_THERMAL_MIN_STEP_MS) {
      level = thermalLevel;
    } else {
      level = thermalLevel - 1;  // one step at a time
    }
  }
  if (level != thermalLevel || first) {
    if (level != thermalLevel) thermalLevelSinceMs = now;
    thermalLevel = level;
    char why[40];
    snprintf(why, sizeof(why), "U18 board %.1f C", tempC);
    uint32_t target = level == 0 ? PD_MAX_POWER_MW : PD_THERMAL_STEPS[level - 1].budgetMw;
    setBudget(target, why);
  }
}

void housekeeping() {
  if (state != PdState::Disabled && tps.outputEnabled()) {
    Tps55289Status st;
    if (tps.readStatus(st)) {
      if (i2cErrors > 0) i2cErrors--;
      faultOverCurrent = faultOverCurrent || st.overCurrent;
      if (st.overCurrent) {
        // The converter is holding the output at its current limit (VBUS sags while it
        // does). Logged at most once a second.
        static uint32_t lastOcpLogMs = 0;
        if (millis() - lastOcpLogMs >= 1000) {
          lastOcpLogMs = millis();
          Serial.printf("PD: converter current limit hit - %u mV set, limit %u mA, measured ~%u mA\n",
                        voltageMv, currentLimitMa, static_cast<unsigned>(currentMaFiltered + 0.5f));
        }
      }
      if (st.shortCircuit || st.overVoltage) {
        faultShortCircuit = faultShortCircuit || st.shortCircuit;
        faultOverVoltage = faultOverVoltage || st.overVoltage;
        enterFault(st.shortCircuit && st.overVoltage ? "converter reports short circuit and over-voltage"
                   : st.shortCircuit             ? "converter reports short circuit on VBUS"
                                                 : "converter reports over-voltage on VBUS");
      }
    } else {
      i2cErrors++;
      Serial.printf("PD: TPS55289 status read failed (error %u; PD bus error count %u), %u mV out\n",
                    tps.lastError(), i2cErrors, voltageMv);
    }
  }
  // The ESP32's I2C driver does not recover by itself once a transfer goes wrong (seen
  // here as both lines idle high and both chips answering again after a restart), so
  // restart it straight away. Only a chip that stays silent afterwards is a fault; a
  // transfer lost in between is retried by the normal polling.
  if (i2cErrors >= MAX_I2C_ERRORS && state != PdState::Disabled) {
    i2cErrors = 0;
    if (!recoverI2cBus() && state != PdState::Fault) {
      enterFault("a PD chip stopped answering on I2C");
    }
  }

  updateThermal();

  bool currentValid = false;
  if (PD_CURRENT_SENSE_ENABLED) {
    float ma = 0.0f;
    if (tps.outputEnabled()) {
      float mv = static_cast<float>(analogReadMilliVolts(PD_CDC_ADC_PIN)) - PD_CDC_OFFSET_MV;
      ma = mv * 1000.0f / (PD_CDC_GAIN * PD_SENSE_RESISTOR_MOHM);
      if (ma < 0.0f) ma = 0.0f;
      currentMaFiltered = 0.7f * currentMaFiltered + 0.3f * ma;
    } else {
      currentMaFiltered = 0.0f;
    }
    currentValid = true;

    // Over-power cut-out (PD_OVER_POWER_*): only with a settled output, against the budget
    // in force - after a reduction, once the device has had time to renegotiate.
    uint32_t mw = static_cast<uint32_t>(voltageMv * currentMaFiltered / 1000.0f);
    bool settled = (state == PdState::Contract || state == PdState::TypeCOnly) && !budgetPending &&
                   millis() - budgetChangedMs >= PD_OVER_POWER_GRACE_MS;
    uint32_t limitMw = budgetMw * (100u + PD_OVER_POWER_MARGIN_PCT) / 100u;
    if (settled && tps.outputEnabled() && mw > limitMw) {
      uint32_t now = millis();
      if (overPowerSinceMs == 0) overPowerSinceMs = now ? now : 1;
      if (now - overPowerSinceMs >= PD_OVER_POWER_TRIP_MS) {
        overPowerMw = mw;
        overPowerMv = voltageMv;
        overPowerLimitMw = limitMw;
        Serial.printf("PD: OVER POWER - %.1f W at %u mV for %u ms (limit %.1f W) - output off "
                      "until the device is unplugged\n",
                      mw / 1000.0, static_cast<unsigned>(voltageMv),
                      static_cast<unsigned>(PD_OVER_POWER_TRIP_MS), limitMw / 1000.0);
        outputOff();
        currentMaFiltered = 0.0f;
        enter(PdState::OverPower);
      }
    } else {
      overPowerSinceMs = 0;
    }
  }

  PdStatus snapshot;
  snapshot.state = state;
  snapshot.outputOn = tps.outputEnabled();
  snapshot.voltageMv = voltageMv;
  snapshot.contractMa = contractMa;
  snapshot.currentValid = currentValid;
  snapshot.currentMa = static_cast<uint16_t>(currentMaFiltered + 0.5f);
  snapshot.powerMw = static_cast<uint32_t>(voltageMv) * snapshot.currentMa / 1000;
  snapshot.faultShortCircuit = faultShortCircuit;
  snapshot.faultOverCurrent = faultOverCurrent;
  snapshot.faultOverVoltage = faultOverVoltage;
  bool attached = state != PdState::Disabled && state != PdState::Unattached &&
                  state != PdState::Fault && state != PdState::OverTemp;
  snapshot.ccPin = attached ? ccPin : 0;
  snapshot.requestSeen = requestSeen;
  snapshot.requestAccepted = requestAccepted;
  snapshot.requestedProfile = requestProfile;
  snapshot.requestedMv = requestMv;
  snapshot.requestedMa = requestMa;
  snapshot.requestedMaxMa = requestMaxMa;
  snapshot.capabilityMismatch = requestMismatch;
  snapshot.currentLimitMa = currentLimitMa;
  snapshot.overPowerMw = overPowerMw;
  snapshot.overPowerMv = overPowerMv;
  snapshot.overPowerLimitMw = overPowerLimitMw;
  snapshot.tempSensor = tempSensor;
  snapshot.tempValid = tempValid;
  snapshot.tempC = tempC;
  snapshot.budgetMw = budgetMw;
  if (xSemaphoreTake(statusMutex, portMAX_DELAY) == pdTRUE) {
    sharedStatus = snapshot;
    xSemaphoreGive(statusMutex);
  }
}

bool initChips(bool logFailure);

void pdTask(void *) {
  for (;;) {
    vTaskDelay(1);
    if (state == PdState::Disabled) {
      // Chips not found yet: try again every INIT_RETRY_MS (quietly), nothing else to do.
      if (millis() - lastInitTryMs >= INIT_RETRY_MS) initChips(false);
      continue;
    }
    collectEvents(false);
    if (events.messageRx || state == PdState::Negotiating) drainMessages();
    uint32_t now = millis();
    step(now);
    if (now - lastHousekeepingMs >= HOUSEKEEPING_MS) {
      lastHousekeepingMs = now;
      housekeeping();
    }
  }
}
}  // namespace

const char *pdStateName(PdState s) {
  switch (s) {
    case PdState::Disabled: return "PD hardware not found";
    case PdState::Unattached: return "No device";
    case PdState::AttachWait: return "Device found";
    case PdState::PoweringUp: return "Starting";
    case PdState::Negotiating: return "Negotiating";
    case PdState::Transition: return "Changing voltage";
    case PdState::Contract: return "PD contract";
    case PdState::TypeCOnly: return "5V (no PD)";
    case PdState::Recovering: return "Resetting";
    case PdState::Fault: return "FAULT";
    case PdState::OverPower: return "OVER POWER";
    case PdState::OverTemp: return "OVER TEMP";
  }
  return "?";
}

namespace {
// Clears the bus, finds both chips and leaves the port off and looking for a device.
// Returns false if either chip does not answer (no 12 V yet, or a hardware fault).
bool initChips(bool logFailure) {
  lastInitTryMs = millis();
  int sdaBefore, sclBefore, sdaAfter, sclAfter;
  clearI2cBusLines(sdaBefore, sclBefore, sdaAfter, sclAfter);
  if (sdaBefore == 0) {
    Serial.printf("PD: SDA was held low at start-up (a chip was left mid-transfer by the reset); "
                  "after clearing SDA=%d\n", sdaAfter);
  }
  Wire.begin(PD_I2C_SDA_PIN, PD_I2C_SCL_PIN, PD_I2C_HZ);

  // Converter first, so VBUS is known to be off before anything else happens.
  bool tpsOk = tps.begin(Wire, PD_TPS55289_I2C_ADDR);
  bool fusbOk = fusb.begin(Wire, PD_FUSB302_I2C_ADDR);
  if (!tpsOk || !fusbOk) {
    if (logFailure) {
      if (!tpsOk) Serial.println("PD: TPS55289 not responding");
      if (!fusbOk) Serial.println("PD: FUSB302B not responding");
      Serial.printf("PD: USB-C port off - retrying every %u s (no 12 V yet?)\n",
                    static_cast<unsigned>(INIT_RETRY_MS / 1000));
    }
    return false;
  }
  i2cErrors = 0;
  Wire.beginTransmission(PD_TEMP_SENSOR_ADDR);
  tempSensor = Wire.endTransmission() == 0;
  Serial.printf(tempSensor ? "PD: temperature sensor found at 0x%02X - thermal limit on\n"
                           : "PD: no temperature sensor at 0x%02X - no thermal limit\n",
                PD_TEMP_SENSOR_ADDR);
  if (!goUnattached()) requestSafeOff("could not start attach detection");
  Serial.printf("PD: source ready, %u fixed profiles up to %u mV, max %.1f W\n", PD_SOURCE_PDO_COUNT,
                PD_SOURCE_VOLTAGES_MV[PD_SOURCE_PDO_COUNT - 1], PD_MAX_POWER_MW / 1000.0);
  return true;
}
}  // namespace

bool PdSource::begin() {
  statusMutex = xSemaphoreCreateMutex();
  pinMode(PD_FUSB_INT_PIN, INPUT_PULLUP);  // open-drain INT_N has no pull-up on the board
  bool ok = initChips(true);
  housekeeping();
  // The task runs either way: while the chips are missing it keeps looking for them, so
  // the port comes up by itself when 12 V appears after boot.
  // Above the Arduino loop task so PD reply deadlines are met while the main loop is busy.
  bool taskOk = xTaskCreate(pdTask, "pd_source", 6144, nullptr, 10, nullptr) == pdPASS;
  return ok && taskOk;
}

PdStatus PdSource::status() {
  PdStatus copy;
  if (statusMutex != nullptr && xSemaphoreTake(statusMutex, portMAX_DELAY) == pdTRUE) {
    copy = sharedStatus;
    xSemaphoreGive(statusMutex);
  }
  return copy;
}
