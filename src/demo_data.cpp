#include "demo_data.h"

#include <math.h>

namespace {
// E46 M3 (S54, 6-speed) figures, close enough for a believable display.
constexpr float GEAR_RATIOS[6] = {4.23f, 2.53f, 1.67f, 1.23f, 1.00f, 0.83f};
constexpr float FINAL_DRIVE = 3.62f;
constexpr float TYRE_CIRCUMFERENCE_M = 2.0f;
constexpr float IDLE_RPM = 850.0f;

// One 40 s loop: idle, four full-throttle gear pulls, a cruise, a coast back to idle.
constexpr uint32_t CYCLE_MS = 40000;

struct State {
  bool started = false;
  uint32_t startMs = 0;
  uint32_t lastMs = 0;
  float throttle = 0.0f;  // actual, lags the target
  float intakeVanos = 0.0f, exhaustVanos = 0.0f;
  float knock[6] = {};
  uint32_t rng = 0x2545F491u;
} s;

float rand01() {
  s.rng ^= s.rng << 13;
  s.rng ^= s.rng >> 17;
  s.rng ^= s.rng << 5;
  return static_cast<float>(s.rng & 0xFFFFFF) / 16777216.0f;
}

float approach(float current, float target, float dtS, float timeConstantS) {
  return current + (target - current) * (1.0f - expf(-dtS / timeConstantS));
}

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Engine speed, gear and pedal for a point in the cycle.
void driveCycle(uint32_t tMs, float &rpm, int &gear, float &pedal) {
  float t = static_cast<float>(tMs) / 1000.0f;
  if (t < 4.0f) {  // idle
    rpm = IDLE_RPM + 15.0f * sinf(t * 7.0f);
    gear = 0;
    pedal = 0.0f;
  } else if (t < 24.0f) {  // gears 1-4 at full throttle, 5 s each, 3200 -> 7800 rpm
    float u = t - 4.0f;
    gear = 1 + static_cast<int>(u / 5.0f);
    float within = fmodf(u, 5.0f) / 5.0f;
    float start = gear == 1 ? 2500.0f : 4700.0f;
    rpm = start + (7800.0f - start) * within;
    pedal = within > 0.96f ? 0.0f : 100.0f;  // lift for the shift
  } else if (t < 34.0f) {  // cruise in 5th with small pedal changes
    gear = 5;
    pedal = 22.0f + 6.0f * sinf((t - 24.0f) * 0.9f);
    rpm = 3300.0f + 120.0f * sinf((t - 24.0f) * 0.6f);
  } else {  // coast down to idle
    float u = (t - 34.0f) / 6.0f;
    gear = u < 0.7f ? 3 : 0;
    pedal = 0.0f;
    rpm = 3300.0f + (IDLE_RPM - 3300.0f) * clampf(u * 1.3f, 0.0f, 1.0f);
  }
}
}  // namespace

void demoUpdate(uint32_t nowMs, DemoData &out) {
  if (!s.started) {
    s.started = true;
    s.startMs = nowMs;
    s.lastMs = nowMs;
  }
  float dtS = static_cast<float>(nowMs - s.lastMs) / 1000.0f;
  s.lastMs = nowMs;
  uint32_t sinceStart = nowMs - s.startMs;
  float minutes = static_cast<float>(sinceStart) / 60000.0f;

  float rpm, pedal;
  int gear;
  driveCycle(sinceStart % CYCLE_MS, rpm, gear, pedal);
  float load = pedal / 100.0f;

  float speedKmh = 0.0f;
  if (gear > 0) {
    speedKmh = rpm / (GEAR_RATIOS[gear - 1] * FINAL_DRIVE) * TYRE_CIRCUMFERENCE_M * 60.0f / 1000.0f;
  }

  s.throttle = approach(s.throttle, pedal, dtS, 0.15f);

  // Warm-up: coolant 30 -> 90 C over ~4 minutes, oil 30 -> 100 C over ~8.
  float coolant = 90.0f - 60.0f * expf(-minutes / 1.5f);
  float oil = 100.0f - 70.0f * expf(-minutes / 3.0f);
  float intakeAir = 32.0f + 6.0f * load;

  // MAP: ~300 mbar at idle/overrun, ~1000 mbar wide open (naturally aspirated).
  float map = 300.0f + 700.0f * clampf(s.throttle / 100.0f, 0.0f, 1.0f) +
              30.0f * sinf(static_cast<float>(nowMs) / 700.0f);

  // VANOS: targets from rpm and load, actuals follow with a short lag.
  float intakeTarget = clampf(30.0f + 25.0f * load + 8.0f * sinf(rpm / 1200.0f), 0.0f, 60.0f);
  float exhaustTarget = clampf(18.0f + 20.0f * load - rpm / 1000.0f, 0.0f, 45.0f);
  s.intakeVanos = approach(s.intakeVanos, intakeTarget, dtS, 0.4f);
  s.exhaustVanos = approach(s.exhaustVanos, exhaustTarget, dtS, 0.4f);

  // Knock retard: mostly zero, the odd event on one cylinder at high load and rpm,
  // decaying back over a few seconds (shown as negative degrees).
  for (float &k : s.knock) k = approach(k, 0.0f, dtS, 1.2f);
  if (load > 0.9f && rpm > 5500.0f && rand01() < 0.08f) {
    int cyl = static_cast<int>(rand01() * 6.0f) % 6;
    s.knock[cyl] = -(1.0f + 2.0f * rand01());
  }

  float *sig = out.signals;
  for (uint8_t i = 0; i < SIG_COUNT; i++) sig[i] = 0.0f;
  sig[SIG_ENGINE_SPEED] = rpm;
  sig[SIG_RELATIVE_FILLING] = 18.0f + 80.0f * clampf(s.throttle / 100.0f, 0.0f, 1.0f);
  sig[SIG_MANIFOLD_ABS_PRESSURE] = map;
  sig[SIG_ENGINE_TEMP] = coolant;
  sig[SIG_OIL_TEMP] = oil;
  sig[SIG_INTAKE_AIR_TEMP] = intakeAir;
  sig[SIG_PEDAL_ANGLE_1] = pedal;
  sig[SIG_THROTTLE_TARGET] = pedal;
  sig[SIG_THROTTLE_ACTUAL] = s.throttle;
  sig[SIG_VEHICLE_SPEED] = speedKmh;
  sig[SIG_LAMBDA_INTEGRATOR_BANK_1] = 1.0f + 0.03f * sinf(static_cast<float>(nowMs) / 900.0f);
  sig[SIG_LAMBDA_INTEGRATOR_BANK_2] = 1.0f + 0.03f * sinf(static_cast<float>(nowMs) / 1100.0f + 1.0f);
  sig[SIG_INTAKE_VANOS_TARGET_BANK_1] = intakeTarget;
  sig[SIG_INTAKE_VANOS_ACTUAL_BANK_1] = s.intakeVanos;
  sig[SIG_EXHAUST_VANOS_TARGET_BANK_1] = exhaustTarget;
  sig[SIG_EXHAUST_VANOS_ACTUAL_BANK_1] = s.exhaustVanos;
  static const float ADAPT[6] = {-0.12f, 0.05f, -0.30f, 0.0f, -0.08f, 0.10f};
  for (int c = 0; c < 6; c++) {
    sig[SIG_KNOCK_RETARD_1 + c] = s.knock[c];
    sig[SIG_KNOCK_ADAPT_1 + c] = ADAPT[c];
  }

  // I-Bus cluster broadcast.
  out.ike.tempValid = true;
  out.ike.ambientTempC = 24;
  out.ike.coolantTempC = static_cast<int8_t>(coolant);
  out.ike.tempUpdateMs = nowMs;
  out.ike.speedRpmValid = true;
  out.ike.speedKmh = static_cast<uint16_t>(speedKmh + 0.5f);
  out.ike.rpm = static_cast<uint16_t>(rpm);
  out.ike.speedRpmUpdateMs = nowMs;

  // PT-CAN torque: S54-like curve (365 Nm peak at 4900 rpm), scaled by load.
  float x = (rpm - 4900.0f) / 4500.0f;
  float fullLoad = clampf(365.0f * (1.0f - x * x), 150.0f, 365.0f);
  out.torque.valid = true;
  out.torque.torqueNm = clampf(fullLoad * clampf(s.throttle / 100.0f, 0.0f, 1.0f), 0.0f, 400.0f);
  out.torque.updateMs = nowMs;

  // USB-C PD: a phone on a 9 V contract, charging current wandering around 2 A.
  out.pd = PdStatus{};
  out.pd.state = PdState::Contract;
  out.pd.outputOn = true;
  out.pd.voltageMv = 9000;
  out.pd.contractMa = 2220;
  out.pd.currentValid = true;
  out.pd.currentMa = static_cast<uint16_t>(1900.0f + 250.0f * sinf(static_cast<float>(nowMs) / 5000.0f));
  out.pd.powerMw = static_cast<uint32_t>(out.pd.voltageMv) * out.pd.currentMa / 1000;
  out.pd.ccPin = 1;
  out.pd.requestSeen = true;
  out.pd.requestAccepted = true;
  out.pd.requestedProfile = 2;
  out.pd.requestedMv = 9000;
  out.pd.requestedMa = 2220;
  out.pd.requestedMaxMa = 2220;
  out.pd.currentLimitMa = 3300;
}
