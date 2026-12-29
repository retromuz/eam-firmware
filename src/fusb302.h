// onsemi FUSB302B USB Type-C / Power Delivery PHY (U6), used here as a source-only port
// controller: it applies the Rp pull-ups that advertise 3 A, detects a sink being
// attached and which way round the plug is, and sends/receives PD messages on the CC
// wire (adding and checking the CRC, and answering with GoodCRC, by itself).
//
// This class is only the register-level driver; the policy that decides what to send
// lives in pd_source.*. Register names follow the FUSB302B datasheet.
#pragma once

#include <Arduino.h>
#include <Wire.h>

// Interrupt causes collected by Fusb302::readInterrupts().
struct FusbEvents {
  bool toggleDone = false;    // attach detection finished
  bool txSent = false;        // our message was acknowledged with GoodCRC
  bool txFailed = false;      // no GoodCRC after all retries
  bool hardResetRx = false;   // the sink sent Hard Reset
  bool hardResetSent = false; // our Hard Reset has gone out
  bool messageRx = false;     // a message was received (and GoodCRC returned)
};

class Fusb302 {
 public:
  // Resets the chip and checks its device ID. Returns false if it does not answer.
  bool begin(TwoWire &wire, uint8_t address);

  // Software-resets the chip and starts hunting for a sink (Rp on both CC pins in turn).
  bool startSourceToggle();

  // After toggleDone: 1 or 2 = sink attached on that CC pin; 0 = something else
  // (accessory or no valid sink) - restart the toggle.
  uint8_t toggleResult();

  // After toggleDone: measures both CC pins and returns the one with a sink's Rd on it
  // (1 or 2), or 0 if neither has one. The toggle logic also stops on a cable's Ra
  // (e-marked cables put ~1 kOhm on their VCONN pin), which is not a device; this tells
  // the two apart and finds the real CC pin when both are present. `cc1Type`/`cc2Type`
  // get 'O' (open), 'D' (Rd, sink) or 'A' (Ra, cable/accessory) for the log.
  uint8_t findSinkPin(char &cc1Type, char &cc2Type);

  // Locks onto the given CC pin as an attached source: Rp + receiver + transmitter on
  // that pin, automatic GoodCRC, automatic retries, interrupts unmasked.
  bool configureAttachedSource(uint8_t ccPin);

  // Reads whether the attached CC pin has risen above the "sink present" range, i.e. the
  // sink has been unplugged. Returns false if the chip could not be read - the caller
  // must then treat the attach state as unknown, not as "still attached".
  bool readCcOpen(bool &open);

  // Reads and clears all three interrupt registers.
  bool readInterrupts(FusbEvents &events);

  // Queues one PD message for transmission. Completion arrives as txSent/txFailed.
  bool sendMessage(uint16_t header, const uint32_t *objects, uint8_t objectCount);

  // Fetches one received message from the FIFO. Returns false when the FIFO is empty.
  bool readMessage(uint16_t &header, uint32_t *objects, uint8_t maxObjects);

  // Prints the configuration and status registers to the serial log (diagnostics).
  void dumpRegisters(const char *tag);

  // Type-C current advertised on the attached CC pin's pull-up, for devices that don't
  // use PD: 0 = default USB power, 1 = 1.5 A, 2 = 3 A.
  bool setRpLevel(uint8_t level);

  bool sendHardReset();
  // Resets just the PD logic (message counters, FIFOs) after a Hard Reset.
  bool resetPdLogic();

 private:
  bool writeReg(uint8_t reg, uint8_t value);
  bool readReg(uint8_t reg, uint8_t &value);
  bool readFifo(uint8_t *buf, uint8_t count);

  TwoWire *_wire = nullptr;
  uint8_t _address = 0;
};
