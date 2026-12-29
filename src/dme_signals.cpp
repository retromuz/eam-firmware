#include "dme_signals.h"

#include "ds2_kline.h"  // for ramPos()

// clang-format off
const SignalDef SIGNALS[SIG_COUNT] = {
  // name                                   source                 pos  kind              factor                offset
  {"Engine Speed [RPM]",                    DmeSource::Block03,     3, SignalKind::U16,    1.0f,                 0.0f},
  {"Relative Filling [%]",                  DmeSource::Block03,    11, SignalKind::U16,    0.1f,                 0.0f},
  {"Manifold Abs Pressure [mbar]",          DmeSource::Block23,    25, SignalKind::U16,    1.0f / 32.0f,         0.0f},
  {"Engine Temp [deg C]",                   DmeSource::Block03,    14, SignalKind::U8,     1.0f,               -48.0f},
  {"Oil Temp [deg C]",                      DmeSource::Block03,    15, SignalKind::U8,     1.0f,               -48.0f},
  {"Intake Air Temp [deg C]",               DmeSource::Block03,    13, SignalKind::U8,     1.0f,               -48.0f},
  {"Pedal Angle 1 [%]",                     DmeSource::Block03,    26, SignalKind::S16,    0.1f,                 0.0f},
  {"Throttle Angle: Actual [%]",            DmeSource::Block03,    30, SignalKind::S16,    0.1f,                 0.0f},
  {"Throttle Angle: Target [%]",            DmeSource::Block03,    34, SignalKind::S16,    0.1f,                 0.0f},
  {"Vehicle Speed [km/h]",                  DmeSource::Block13,     3, SignalKind::U16,    1.0f,                 0.0f},
  {"Lambda Integrator (Bank 1) [-]",        DmeSource::Block13,    43, SignalKind::U16,    1.0f / 32768.0f,      0.0f},
  {"Lambda Integrator (Bank 2) [-]",        DmeSource::Block13,    45, SignalKind::U16,    1.0f / 32768.0f,      0.0f},
  {"Intake VANOS: Actual (Bank 1) [deg]",   DmeSource::Block23,     5, SignalKind::S16,    0.1f,                 0.0f},
  {"Intake VANOS: Target (Bank 1) [deg]",   DmeSource::Block23,     7, SignalKind::S16,    0.1f,                 0.0f},
  {"Exhaust VANOS: Actual (Bank 1) [deg]",  DmeSource::Block23,     9, SignalKind::S16,    0.1f,                 0.0f},
  {"Exhaust VANOS: Target (Bank 1) [deg]",  DmeSource::Block23,    11, SignalKind::S16,    0.1f,                 0.0f},
  // Live knock retard per cylinder = TZ_VE[n] - TZ[n], same as "tzdiff" in mss54_logger.py.
  {"Knock Retard (Cylinder 1) [deg]",       DmeSource::RamIgn,  ramPos(0xFF81FC + 2 * 0), SignalKind::TzDiff, 0.1f, 0.0f},
  {"Knock Retard (Cylinder 2) [deg]",       DmeSource::RamIgn,  ramPos(0xFF81FC + 2 * 1), SignalKind::TzDiff, 0.1f, 0.0f},
  {"Knock Retard (Cylinder 3) [deg]",       DmeSource::RamIgn,  ramPos(0xFF81FC + 2 * 2), SignalKind::TzDiff, 0.1f, 0.0f},
  {"Knock Retard (Cylinder 4) [deg]",       DmeSource::RamIgn,  ramPos(0xFF81FC + 2 * 3), SignalKind::TzDiff, 0.1f, 0.0f},
  {"Knock Retard (Cylinder 5) [deg]",       DmeSource::RamIgn,  ramPos(0xFF81FC + 2 * 4), SignalKind::TzDiff, 0.1f, 0.0f},
  {"Knock Retard (Cylinder 6) [deg]",       DmeSource::RamIgn,  ramPos(0xFF81FC + 2 * 5), SignalKind::TzDiff, 0.1f, 0.0f},
  // Learned knock adaptation (block 0x16): int32, 0.1 deg / 16384 per bit.
  {"Knock Adaptation (Cylinder 1) [deg]",   DmeSource::Block16, 51 + 4 * 0, SignalKind::S32, 6.103515625e-06f, 0.0f},
  {"Knock Adaptation (Cylinder 2) [deg]",   DmeSource::Block16, 51 + 4 * 1, SignalKind::S32, 6.103515625e-06f, 0.0f},
  {"Knock Adaptation (Cylinder 3) [deg]",   DmeSource::Block16, 51 + 4 * 2, SignalKind::S32, 6.103515625e-06f, 0.0f},
  {"Knock Adaptation (Cylinder 4) [deg]",   DmeSource::Block16, 51 + 4 * 3, SignalKind::S32, 6.103515625e-06f, 0.0f},
  {"Knock Adaptation (Cylinder 5) [deg]",   DmeSource::Block16, 51 + 4 * 4, SignalKind::S32, 6.103515625e-06f, 0.0f},
  {"Knock Adaptation (Cylinder 6) [deg]",   DmeSource::Block16, 51 + 4 * 5, SignalKind::S32, 6.103515625e-06f, 0.0f},
};
// clang-format on

int32_t decodeRaw(const uint8_t *buf, uint8_t pos, SignalKind kind) {
  switch (kind) {
    case SignalKind::U8:
      return buf[pos];
    case SignalKind::S8: {
      int32_t v = buf[pos];
      return v >= 0x80 ? v - 0x100 : v;
    }
    case SignalKind::S32:
      return static_cast<int32_t>((static_cast<uint32_t>(buf[pos]) << 24) |
                                   (static_cast<uint32_t>(buf[pos + 1]) << 16) |
                                   (static_cast<uint32_t>(buf[pos + 2]) << 8) |
                                   static_cast<uint32_t>(buf[pos + 3]));
    case SignalKind::TzDiff:
      // TZ_VE[n] sits 16 bytes after TZ[n].
      return decodeRaw(buf, pos + 0x10, SignalKind::S16) - decodeRaw(buf, pos, SignalKind::S16);
    case SignalKind::U16:
    case SignalKind::S16:
    default: {
      uint16_t v = (static_cast<uint16_t>(buf[pos]) << 8) | buf[pos + 1];
      if (kind == SignalKind::S16 && v >= 0x8000) return static_cast<int32_t>(v) - 0x10000;
      return v;
    }
  }
}

const uint8_t *DmeBlocks::bufferFor(DmeSource source) const {
  switch (source) {
    case DmeSource::Block03: return block03;
    case DmeSource::Block13: return block13;
    case DmeSource::Block23: return block23;
    case DmeSource::Block16: return block16;
    case DmeSource::RamIgn: return ramIgn;
  }
  return nullptr;
}

float decodeSignal(const SignalDef &def, const DmeBlocks &blocks) {
  const uint8_t *buf = blocks.bufferFor(def.source);
  float raw = static_cast<float>(decodeRaw(buf, def.pos, def.kind));
  return raw * def.factor + def.offset;
}
