#pragma once

// Display units, chosen in Settings > Units and kept in flash (main.cpp). Only what the
// pages show changes: the firmware works, logs (SD card CSV) and reports to the phone in
// deg C and km/h throughout. Distances in the NAV page come from the phone, already in
// its own units.

extern bool g_unitsFahrenheit;  // temperatures in deg F (else deg C)
extern bool g_unitsMiles;       // speeds in mph (else km/h)

// deg C -> the chosen unit (NAN stays NAN).
inline float displayTemp(float c) { return g_unitsFahrenheit ? c * 9.0f / 5.0f + 32.0f : c; }
// km/h -> the chosen unit (NAN stays NAN).
inline float displaySpeed(float kmh) { return g_unitsMiles ? kmh / 1.609344f : kmh; }
inline const char *tempUnitLetter() { return g_unitsFahrenheit ? "F" : "C"; }
inline const char *speedUnitName() { return g_unitsMiles ? "mph" : "km/h"; }
