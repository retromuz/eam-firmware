// DME signal decode tables: the M3's MSS54HP (ported from the SIGNALS table in
// mss54-logger/mss54_logger.py) and the M54 cars' Siemens MS43 (SIGNALS_MS43 below).
//
// Positions, block numbers and scale factors are copied verbatim from the Python
// reference (BMW SGBD mss54ds0.prg layout, checked live on CSL 0401). Unlike the
// logger script, values here are kept in SI units (deg C, km/h, mbar) rather than
// converted to deg F / mph - this is a dashboard for the car, not a US speedometer.
#pragma once

#include <Arduino.h>

// DS2 status block selections (as passed to Ds2Client::readBlock), plus the RAM window
// read (handled separately via Ds2Client::readIgnitionRam).
enum class DmeSource : uint8_t {
  Block03 = 0x03,
  Block13 = 0x13,
  Block23 = 0x23,
  Block16 = 0x16,  // knock adaptation - slow (~74 data bytes), refresh sparingly
  RamIgn,          // live ignition-angle RAM window (TZ[]/TZ_VE[])
  None,            // not available from this DME: decodes to NAN ("--" on screen)
};

// Which engine computer answers on the K-Line (dmeKindFromIdent()). Both speak DS2 at
// 9600 8E1 on address 0x12; their status blocks are laid out differently.
enum class DmeKind : uint8_t {
  Unknown,  // not identified yet (not answering)
  Mss54,    // E46 M3 (S54): MSS54 / MSS54HP
  Ms43,     // E46 with the M54 (320i 2.2, 325i, 330i...): Siemens MS43
};

// From the DS2 identification text (Ds2Client::readIdent(): the reply from its first
// data byte, ID_BMW_NR in its first 7 characters): the MS43's part numbers are MS43,
// anything else is taken as the MSS54 (as before MS43 support).
DmeKind dmeKindFromIdent(const char *ident);
const char *dmeKindName(DmeKind kind);

enum class SignalKind : uint8_t { U8, S8, U16, S16, S32, TzDiff };

struct SignalDef {
  const char *name;
  DmeSource source;
  uint8_t pos;  // EDIABAS convention: 0 = address byte, 3 = first data byte
  SignalKind kind;
  float factor;
  float offset;
};

enum SignalIndex : uint8_t {
  SIG_ENGINE_SPEED,
  SIG_RELATIVE_FILLING,
  SIG_MANIFOLD_ABS_PRESSURE,
  SIG_ENGINE_TEMP,
  SIG_OIL_TEMP,
  SIG_INTAKE_AIR_TEMP,
  SIG_PEDAL_ANGLE_1,
  SIG_THROTTLE_ACTUAL,
  SIG_THROTTLE_TARGET,
  SIG_VEHICLE_SPEED,
  SIG_LAMBDA_INTEGRATOR_BANK_1,
  SIG_LAMBDA_INTEGRATOR_BANK_2,
  SIG_INTAKE_VANOS_ACTUAL_BANK_1,
  SIG_INTAKE_VANOS_TARGET_BANK_1,
  SIG_EXHAUST_VANOS_ACTUAL_BANK_1,
  SIG_EXHAUST_VANOS_TARGET_BANK_1,
  SIG_KNOCK_RETARD_1,
  SIG_KNOCK_RETARD_2,
  SIG_KNOCK_RETARD_3,
  SIG_KNOCK_RETARD_4,
  SIG_KNOCK_RETARD_5,
  SIG_KNOCK_RETARD_6,
  SIG_KNOCK_ADAPT_1,
  SIG_KNOCK_ADAPT_2,
  SIG_KNOCK_ADAPT_3,
  SIG_KNOCK_ADAPT_4,
  SIG_KNOCK_ADAPT_5,
  SIG_KNOCK_ADAPT_6,
  SIG_COUNT
};

extern const SignalDef SIGNALS[SIG_COUNT];       // MSS54 (also the SD log's column names)
extern const SignalDef SIGNALS_MS43[SIG_COUNT];  // MS43: block 03 only, the rest None
const SignalDef *signalTable(DmeKind kind);

// Decodes a raw EDIABAS-style response buffer (as returned by Ds2Client) at the given
// position/kind, matching get_raw() in mss54_logger.py.
int32_t decodeRaw(const uint8_t *buf, uint8_t pos, SignalKind kind);

// Raw response buffers for each DS2 source, keyed by DmeSource. Only the sources the
// current page needs have to be populated/refreshed each poll.
struct DmeBlocks {
  uint8_t block03[48]{};  // MS43: its 0B 03 reply is 45 bytes
  uint8_t block13[128]{};  // the MSS54's reply is 94 bytes (64 was too small: DME red on DRIVELINE)
  uint8_t block23[48]{};
  uint8_t block16[96]{};
  uint8_t ramIgn[112]{};

  const uint8_t *bufferFor(DmeSource source) const;
};

// Decodes a single signal's final engineering value from the relevant block buffer.
float decodeSignal(const SignalDef &def, const DmeBlocks &blocks);
