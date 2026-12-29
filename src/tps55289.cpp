#include "tps55289.h"

#include "board_config.h"

namespace {
constexpr uint8_t REG_REF_LSB = 0x00;
constexpr uint8_t REG_REF_MSB = 0x01;
constexpr uint8_t REG_IOUT_LIMIT = 0x02;
constexpr uint8_t REG_VOUT_FS = 0x04;
constexpr uint8_t REG_MODE = 0x06;
constexpr uint8_t REG_STATUS = 0x07;

constexpr uint8_t IOUT_LIMIT_ENABLE = 0x80;
// VOUT_FS: bit 7 = 0 selects the internal feedback divider; INTFB = 11b is the 0.0564
// ratio, which gives VOUT = 0.8 V + 10 mV per REF step (the power-on default).
constexpr uint8_t VOUT_FS_INTERNAL_20V = 0x03;
constexpr uint8_t MODE_OE = 0x80;      // output enable
constexpr uint8_t MODE_HICCUP = 0x20;  // hiccup on output short circuit (power-on default)
constexpr uint8_t MODE_DISCHG = 0x10;  // discharge VOUT while the output is disabled
// Forced-PWM at light load instead of pulse-skipping. Needed for PD: only in forced PWM
// can the converter actively pull VBUS down when a device asks for a lower voltage.
constexpr uint8_t MODE_FPWM = 0x02;
constexpr uint8_t STATUS_SCP = 0x80;
constexpr uint8_t STATUS_OCP = 0x40;
constexpr uint8_t STATUS_OVP = 0x20;

constexpr uint16_t VOUT_MIN_MV = 800;
constexpr uint16_t VOUT_MAX_MV = 21000;
}  // namespace

bool Tps55289::writeReg(uint8_t reg, uint8_t value) {
  _wire->beginTransmission(_address);
  _wire->write(reg);
  _wire->write(value);
  uint8_t err = _wire->endTransmission();
  if (err != 0) _lastError = err;
  return err == 0;
}

bool Tps55289::readReg(uint8_t reg, uint8_t &value) {
  _wire->beginTransmission(_address);
  _wire->write(reg);
  uint8_t err = _wire->endTransmission(false);
  if (err != 0) {
    _lastError = err;
    return false;
  }
  if (_wire->requestFrom(_address, static_cast<uint8_t>(1)) != 1) {
    _lastError = 10;
    return false;
  }
  value = static_cast<uint8_t>(_wire->read());
  return true;
}

bool Tps55289::begin(TwoWire &wire, uint8_t address) {
  _wire = &wire;
  _address = address;

  uint8_t mode;
  if (!readReg(REG_MODE, mode)) return false;

  // Output off first, then everything else, so nothing changes on a live VBUS.
  if (!enableOutput(false)) return false;
  if (!writeReg(REG_VOUT_FS, VOUT_FS_INTERNAL_20V)) return false;
  if (!setVoltageMv(5000)) return false;
  return setCurrentLimitMa(PD_CURRENT_LIMIT_MA);
}

bool Tps55289::setVoltageMv(uint16_t millivolts) {
  if (millivolts < VOUT_MIN_MV) millivolts = VOUT_MIN_MV;
  if (millivolts > VOUT_MAX_MV) millivolts = VOUT_MAX_MV;
  uint16_t code = (millivolts - VOUT_MIN_MV) / 10;
  // The datasheet requires the low byte first; the new value takes effect on the high byte.
  return writeReg(REG_REF_LSB, code & 0xFF) && writeReg(REG_REF_MSB, (code >> 8) & 0x07);
}

bool Tps55289::setCurrentLimitMa(uint16_t milliamps) {
  // Limit threshold is 0.5 mV across the sense resistor per step.
  uint32_t code = (static_cast<uint32_t>(milliamps) * PD_SENSE_RESISTOR_MOHM) / 500;
  if (code > 0x7F) code = 0x7F;
  return writeReg(REG_IOUT_LIMIT, IOUT_LIMIT_ENABLE | static_cast<uint8_t>(code));
}

bool Tps55289::enableOutput(bool on) {
  uint8_t mode = MODE_HICCUP | MODE_DISCHG | MODE_FPWM | (on ? MODE_OE : 0);
  if (!writeReg(REG_MODE, mode)) return false;
  _outputOn = on;
  return true;
}

bool Tps55289::readStatus(Tps55289Status &status) {
  uint8_t value;
  if (!readReg(REG_STATUS, value)) return false;
  status.shortCircuit = (value & STATUS_SCP) != 0;
  status.overCurrent = (value & STATUS_OCP) != 0;
  status.overVoltage = (value & STATUS_OVP) != 0;
  return true;
}
