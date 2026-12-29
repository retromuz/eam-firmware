#include "fusb302.h"

namespace {
// Registers.
constexpr uint8_t REG_DEVICE_ID = 0x01;
constexpr uint8_t REG_SWITCHES0 = 0x02;
constexpr uint8_t REG_SWITCHES1 = 0x03;
constexpr uint8_t REG_MEASURE = 0x04;
constexpr uint8_t REG_CONTROL0 = 0x06;
constexpr uint8_t REG_CONTROL1 = 0x07;
constexpr uint8_t REG_CONTROL2 = 0x08;
constexpr uint8_t REG_CONTROL3 = 0x09;
constexpr uint8_t REG_MASK = 0x0A;
constexpr uint8_t REG_POWER = 0x0B;
constexpr uint8_t REG_RESET = 0x0C;
constexpr uint8_t REG_MASKA = 0x0E;
constexpr uint8_t REG_MASKB = 0x0F;
constexpr uint8_t REG_STATUS1A = 0x3D;
constexpr uint8_t REG_INTERRUPTA = 0x3E;
constexpr uint8_t REG_INTERRUPTB = 0x3F;
constexpr uint8_t REG_STATUS0 = 0x40;
constexpr uint8_t REG_STATUS1 = 0x41;
constexpr uint8_t REG_INTERRUPT = 0x42;
constexpr uint8_t REG_FIFOS = 0x43;

// SWITCHES0
constexpr uint8_t SW0_PU_EN2 = 0x80;
constexpr uint8_t SW0_PU_EN1 = 0x40;
constexpr uint8_t SW0_MEAS_CC2 = 0x08;
constexpr uint8_t SW0_MEAS_CC1 = 0x04;
// SWITCHES1
constexpr uint8_t SW1_POWERROLE_SOURCE = 0x80;
constexpr uint8_t SW1_SPECREV_2_0 = 0x20;
constexpr uint8_t SW1_DATAROLE_DFP = 0x10;
constexpr uint8_t SW1_AUTO_CRC = 0x04;
constexpr uint8_t SW1_TXCC2 = 0x02;
constexpr uint8_t SW1_TXCC1 = 0x01;
// MEASURE: comparator threshold = (MDAC + 1) * 42 mV on the CC pin. With the 3 A
// pull-up, anything above 2.6 V means no sink is connected.
constexpr uint8_t MEASURE_MDAC_2V6 = 0x3D;
// CONTROL0
constexpr uint8_t CTL0_TX_FLUSH = 0x40;
constexpr uint8_t CTL0_HOST_CUR_3A = 0x0C;       // 330 uA pull-up = "3 A available"
constexpr uint8_t CTL0_HOST_CUR_DEFAULT = 0x04;  // 80 uA pull-up = "default USB power"
constexpr uint8_t CTL0_HOST_CUR_1A5 = 0x08;      // 180 uA pull-up = "1.5 A available"
// CONTROL1
constexpr uint8_t CTL1_RX_FLUSH = 0x04;
// CONTROL2
constexpr uint8_t CTL2_MODE_SOURCE = 0x06;
constexpr uint8_t CTL2_TOGGLE = 0x01;
// CONTROL3
constexpr uint8_t CTL3_SEND_HARD_RESET = 0x40;
constexpr uint8_t CTL3_N_RETRIES_3 = 0x06;
constexpr uint8_t CTL3_AUTO_RETRY = 0x01;
// POWER
constexpr uint8_t POWER_ALL = 0x0F;
constexpr uint8_t POWER_TOGGLE = 0x07;  // everything except the PD oscillator
// RESET
constexpr uint8_t RESET_PD = 0x02;
constexpr uint8_t RESET_SW = 0x01;
// INTERRUPTA / MASKA
constexpr uint8_t INTA_TOGDONE = 0x40;
constexpr uint8_t INTA_RETRYFAIL = 0x10;
constexpr uint8_t INTA_HARDSENT = 0x08;
constexpr uint8_t INTA_TXSENT = 0x04;
constexpr uint8_t INTA_HARDRST = 0x01;
// INTERRUPTB / MASKB
constexpr uint8_t INTB_GCRCSENT = 0x01;
// STATUS0
constexpr uint8_t STATUS0_COMP = 0x20;
// STATUS1
constexpr uint8_t STATUS1_RX_EMPTY = 0x20;
// STATUS1A: TOGSS in bits 5:3
constexpr uint8_t TOGSS_SRC_CC1 = 0x01;
constexpr uint8_t TOGSS_SRC_CC2 = 0x02;

// Transmit FIFO tokens.
constexpr uint8_t TOKEN_SOP1 = 0x12;
constexpr uint8_t TOKEN_SOP2 = 0x13;
constexpr uint8_t TOKEN_PACKSYM = 0x80;
constexpr uint8_t TOKEN_JAM_CRC = 0xFF;
constexpr uint8_t TOKEN_EOP = 0x14;
constexpr uint8_t TOKEN_TXOFF = 0xFE;
constexpr uint8_t TOKEN_TXON = 0xA1;
// Receive FIFO: the top three bits of the first byte say which packet type arrived.
constexpr uint8_t RX_TOKEN_MASK = 0xE0;
constexpr uint8_t RX_TOKEN_SOP = 0xE0;
}  // namespace

bool Fusb302::writeReg(uint8_t reg, uint8_t value) {
  _wire->beginTransmission(_address);
  _wire->write(reg);
  _wire->write(value);
  return _wire->endTransmission() == 0;
}

bool Fusb302::readReg(uint8_t reg, uint8_t &value) {
  _wire->beginTransmission(_address);
  _wire->write(reg);
  if (_wire->endTransmission(false) != 0) return false;
  if (_wire->requestFrom(_address, static_cast<uint8_t>(1)) != 1) return false;
  value = static_cast<uint8_t>(_wire->read());
  return true;
}

bool Fusb302::readFifo(uint8_t *buf, uint8_t count) {
  _wire->beginTransmission(_address);
  _wire->write(REG_FIFOS);
  if (_wire->endTransmission(false) != 0) return false;
  if (_wire->requestFrom(_address, count) != count) return false;
  for (uint8_t i = 0; i < count; i++) buf[i] = static_cast<uint8_t>(_wire->read());
  return true;
}

bool Fusb302::begin(TwoWire &wire, uint8_t address) {
  _wire = &wire;
  _address = address;
  if (!writeReg(REG_RESET, RESET_SW)) return false;
  delay(2);
  uint8_t id;
  // Every FUSB302B revision reports 1000b or 1001b in the top nibble of DEVICE_ID.
  return readReg(REG_DEVICE_ID, id) && (id & 0xE0) == 0x80;
}

bool Fusb302::startSourceToggle() {
  bool ok = writeReg(REG_RESET, RESET_SW);
  delay(2);
  ok = ok && writeReg(REG_POWER, POWER_TOGGLE);
  // Toggle with the default 80 uA pull-up: the toggle logic's attach thresholds suit it.
  // With 330 uA a sink's 5.1 kOhm Rd sits at ~1.7 V, which the toggle reads as "nothing
  // there" - only a cable's ~1 kOhm Ra (~0.3 V) was being detected. The 3 A pull-up is
  // switched on once a sink has been found (findSinkPin / configureAttachedSource).
  ok = ok && writeReg(REG_CONTROL0, CTL0_HOST_CUR_DEFAULT);  // also clears INT_MASK
  ok = ok && writeReg(REG_MEASURE, MEASURE_MDAC_2V6);
  ok = ok && writeReg(REG_MASK, 0xFF);
  ok = ok && writeReg(REG_MASKA, static_cast<uint8_t>(~INTA_TOGDONE));
  ok = ok && writeReg(REG_MASKB, 0xFF);
  ok = ok && writeReg(REG_CONTROL2, CTL2_MODE_SOURCE | CTL2_TOGGLE);
  FusbEvents discard;
  return ok && readInterrupts(discard);
}

uint8_t Fusb302::toggleResult() {
  uint8_t status;
  if (!readReg(REG_STATUS1A, status)) return 0;
  uint8_t togss = (status >> 3) & 0x07;
  if (togss == TOGSS_SRC_CC1) return 1;
  if (togss == TOGSS_SRC_CC2) return 2;
  return 0;
}

uint8_t Fusb302::findSinkPin(char &cc1Type, char &cc2Type) {
  // With the 3 A pull-up a sink's Rd sits between 0.8 V and 2.6 V, Ra below 0.8 V and an
  // open pin above 2.6 V. Comparator threshold = (MDAC + 1) * 42 mV.
  constexpr uint8_t MDAC_0V8 = 0x12;  // 798 mV
  writeReg(REG_CONTROL2, 0x00);       // stop toggling
  writeReg(REG_POWER, POWER_ALL);
  writeReg(REG_CONTROL0, CTL0_HOST_CUR_3A);
  char types[2] = {'?', '?'};
  for (uint8_t pin = 1; pin <= 2; pin++) {
    writeReg(REG_SWITCHES0, pin == 1 ? (SW0_PU_EN1 | SW0_MEAS_CC1) : (SW0_PU_EN2 | SW0_MEAS_CC2));
    uint8_t st = 0;
    writeReg(REG_MEASURE, MEASURE_MDAC_2V6);
    delayMicroseconds(300);
    bool aboveHigh = readReg(REG_STATUS0, st) && (st & STATUS0_COMP);
    writeReg(REG_MEASURE, MDAC_0V8);
    delayMicroseconds(300);
    bool aboveLow = readReg(REG_STATUS0, st) && (st & STATUS0_COMP);
    types[pin - 1] = aboveHigh ? 'O' : (aboveLow ? 'D' : 'A');
  }
  writeReg(REG_MEASURE, MEASURE_MDAC_2V6);
  cc1Type = types[0];
  cc2Type = types[1];
  if (types[0] == 'D' && types[1] != 'D') return 1;
  if (types[1] == 'D' && types[0] != 'D') return 2;
  return 0;  // nothing, a cable on its own, or a debug/audio accessory
}

bool Fusb302::configureAttachedSource(uint8_t ccPin) {
  bool cc1 = (ccPin == 1);
  bool ok = writeReg(REG_CONTROL2, 0x00);  // stop toggling
  ok = ok && writeReg(REG_SWITCHES0, cc1 ? (SW0_PU_EN1 | SW0_MEAS_CC1) : (SW0_PU_EN2 | SW0_MEAS_CC2));
  ok = ok && writeReg(REG_MEASURE, MEASURE_MDAC_2V6);
  ok = ok && writeReg(REG_POWER, POWER_ALL);
  ok = ok && writeReg(REG_SWITCHES1, SW1_POWERROLE_SOURCE | SW1_SPECREV_2_0 | SW1_DATAROLE_DFP |
                                          SW1_AUTO_CRC | (cc1 ? SW1_TXCC1 : SW1_TXCC2));
  ok = ok && writeReg(REG_CONTROL3, CTL3_N_RETRIES_3 | CTL3_AUTO_RETRY);
  ok = ok && writeReg(REG_CONTROL0, CTL0_HOST_CUR_3A | CTL0_TX_FLUSH);
  ok = ok && writeReg(REG_CONTROL1, CTL1_RX_FLUSH);
  ok = ok && writeReg(REG_MASK, 0xFF);  // detach is polled via readCcOpen(), not interrupt-driven
  ok = ok && writeReg(REG_MASKA, static_cast<uint8_t>(~(INTA_RETRYFAIL | INTA_HARDSENT |
                                                         INTA_TXSENT | INTA_HARDRST)));
  ok = ok && writeReg(REG_MASKB, static_cast<uint8_t>(~INTB_GCRCSENT));
  // Restart the PD logic now that the transmitter/receiver are on the right pin, then
  // empty both FIFOs (as the reference drivers do after setting up the roles).
  ok = ok && writeReg(REG_RESET, RESET_PD);
  ok = ok && writeReg(REG_CONTROL0, CTL0_HOST_CUR_3A | CTL0_TX_FLUSH);
  ok = ok && writeReg(REG_CONTROL1, CTL1_RX_FLUSH);
  FusbEvents discard;
  return ok && readInterrupts(discard);
}

bool Fusb302::readCcOpen(bool &open) {
  uint8_t status;
  if (!readReg(REG_STATUS0, status)) return false;
  open = (status & STATUS0_COMP) != 0;
  return true;
}

bool Fusb302::readInterrupts(FusbEvents &events) {
  uint8_t a, b, c;
  if (!readReg(REG_INTERRUPTA, a) || !readReg(REG_INTERRUPTB, b) || !readReg(REG_INTERRUPT, c)) {
    return false;
  }
  if (a & INTA_TOGDONE) events.toggleDone = true;
  if (a & INTA_TXSENT) events.txSent = true;
  if (a & INTA_RETRYFAIL) events.txFailed = true;
  if (a & INTA_HARDRST) events.hardResetRx = true;
  if (a & INTA_HARDSENT) events.hardResetSent = true;
  if (b & INTB_GCRCSENT) events.messageRx = true;
  return true;
}

bool Fusb302::sendMessage(uint16_t header, const uint32_t *objects, uint8_t objectCount) {
  if (objectCount > 7) return false;
  uint8_t payloadLen = 2 + 4 * objectCount;

  _wire->beginTransmission(_address);
  _wire->write(REG_FIFOS);
  _wire->write(TOKEN_SOP1);
  _wire->write(TOKEN_SOP1);
  _wire->write(TOKEN_SOP1);
  _wire->write(TOKEN_SOP2);
  _wire->write(static_cast<uint8_t>(TOKEN_PACKSYM | payloadLen));
  _wire->write(static_cast<uint8_t>(header & 0xFF));
  _wire->write(static_cast<uint8_t>(header >> 8));
  for (uint8_t i = 0; i < objectCount; i++) {
    uint32_t obj = objects[i];
    _wire->write(static_cast<uint8_t>(obj & 0xFF));
    _wire->write(static_cast<uint8_t>((obj >> 8) & 0xFF));
    _wire->write(static_cast<uint8_t>((obj >> 16) & 0xFF));
    _wire->write(static_cast<uint8_t>((obj >> 24) & 0xFF));
  }
  _wire->write(TOKEN_JAM_CRC);
  _wire->write(TOKEN_EOP);
  _wire->write(TOKEN_TXOFF);
  _wire->write(TOKEN_TXON);
  return _wire->endTransmission() == 0;
}

bool Fusb302::readMessage(uint16_t &header, uint32_t *objects, uint8_t maxObjects) {
  uint8_t status;
  if (!readReg(REG_STATUS1, status) || (status & STATUS1_RX_EMPTY)) return false;

  uint8_t head[3];
  if (!readFifo(head, 3)) return false;
  header = static_cast<uint16_t>(head[1] | (head[2] << 8));
  uint8_t count = (header >> 12) & 0x7;

  uint8_t body[7 * 4 + 4];
  if (!readFifo(body, static_cast<uint8_t>(count * 4 + 4))) return false;  // objects + CRC

  if ((head[0] & RX_TOKEN_MASK) != RX_TOKEN_SOP) {
    // Not addressed to the port partner (e.g. cable e-marker traffic); the FIFO is no
    // longer trustworthy to parse, so drop whatever is left.
    writeReg(REG_CONTROL1, CTL1_RX_FLUSH);
    return false;
  }
  for (uint8_t i = 0; i < count && i < maxObjects; i++) {
    const uint8_t *p = &body[i * 4];
    objects[i] = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                 (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
  }
  return true;
}

void Fusb302::dumpRegisters(const char *tag) {
  static const struct {
    const char *name;
    uint8_t reg;
  } REGS[] = {{"SW0", REG_SWITCHES0}, {"SW1", REG_SWITCHES1}, {"MEAS", REG_MEASURE},
              {"CTL0", REG_CONTROL0}, {"CTL1", REG_CONTROL1}, {"CTL2", REG_CONTROL2},
              {"CTL3", REG_CONTROL3}, {"PWR", REG_POWER},     {"ST0A", 0x3C},
              {"ST1A", REG_STATUS1A}, {"ST0", REG_STATUS0},   {"ST1", REG_STATUS1}};
  Serial.printf("FUSB302B [%s]:", tag);
  for (const auto &r : REGS) {
    uint8_t v;
    if (readReg(r.reg, v)) {
      Serial.printf(" %s=%02X", r.name, v);
    } else {
      Serial.printf(" %s=??", r.name);
    }
  }
  Serial.println();
}

bool Fusb302::sendHardReset() {
  return writeReg(REG_CONTROL3, CTL3_N_RETRIES_3 | CTL3_AUTO_RETRY | CTL3_SEND_HARD_RESET);
}

bool Fusb302::resetPdLogic() { return writeReg(REG_RESET, RESET_PD); }

bool Fusb302::setRpLevel(uint8_t level) {
  // Only the HOST_CUR bits matter here; the rest of CONTROL0 is left at 0 as in
  // configureAttachedSource() (TX_FLUSH is self-clearing). Detach detection is unaffected:
  // an open CC pin still rises to the supply whatever the pull-up current.
  uint8_t value = level >= 2 ? CTL0_HOST_CUR_3A : level == 1 ? CTL0_HOST_CUR_1A5 : CTL0_HOST_CUR_DEFAULT;
  return writeReg(REG_CONTROL0, value);
}
