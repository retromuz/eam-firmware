// TI TPS55289 buck-boost converter (U18): makes the USB-C port's VBUS (0.8-22 V) directly
// from the fused 12 V rail, programmed over I2C. Uses the converter's internal feedback
// divider, so the FB/INT pin is a fault indicator rather than a feedback input (not
// wired to the MCU on this board - faults are read from the STATUS register).
//
// Register map (TPS55289 datasheet, "Register Maps"): 00h/01h REF, 02h IOUT_LIMIT,
// 03h VOUT_SR, 04h VOUT_FS, 05h CDC, 06h MODE, 07h STATUS.
#pragma once

#include <Arduino.h>
#include <Wire.h>

struct Tps55289Status {
  bool shortCircuit = false;
  bool overCurrent = false;
  bool overVoltage = false;
};

class Tps55289 {
 public:
  // Checks the converter answers on I2C and puts it in a known state: output disabled
  // with discharge on, internal feedback at the 20 V range, 5 V selected.
  bool begin(TwoWire &wire, uint8_t address);

  // Output voltage, 800..21000 mV, 10 mV resolution.
  bool setVoltageMv(uint16_t millivolts);
  // Output current limit, 50 mA resolution with the board's 10 mOhm sense resistor.
  bool setCurrentLimitMa(uint16_t milliamps);
  // Enables the output, or disables it and discharges VBUS.
  bool enableOutput(bool on);
  bool outputEnabled() const { return _outputOn; }
  // Result of the last failed I2C access, for the log: the Wire endTransmission() code
  // (1 = data too long, 2 = address NACK, 3 = data NACK, 4 = other, 5 = timeout), or 10
  // when the read itself returned no byte.
  uint8_t lastError() const { return _lastError; }

  // Reads (and thereby clears) the fault flags.
  bool readStatus(Tps55289Status &status);

 private:
  bool writeReg(uint8_t reg, uint8_t value);
  bool readReg(uint8_t reg, uint8_t &value);

  TwoWire *_wire = nullptr;
  uint8_t _address = 0;
  bool _outputOn = false;
  uint8_t _lastError = 0;
};
