// Fault memory for the phone app (E46 Nav's Fault memory screen).
//
// The app sends one request at a time to a control unit address (NavBle DIAG,
// docs/nav_ble_protocol.md), and the raw reply goes back to the app, which knows the
// control units and their fault names. Two routes, by address:
//   - the powertrain (DME 0x12, SMG/EGS 0x32) and the cluster (0x80, which answers on its
//     own diagnosis line, not the K-Bus): the K-Line, run by the K-Line task between the
//     DME's live samples;
//   - every other unit is on the I/K-Bus: the request goes there directly from the
//     diagnosis address 0x3F (IBusClient::diagStart), as the cluster passes on INPA's
//     requests from OBD pin 8 - whichever way the OBD flap is.
//   - KWP2000 (the DSC MK60, 0x29): the K-Line too.
// Only these requests are let through, so the phone can't code or program anything:
//   DS2       00 identification (the app's scan), 04 xx read fault memory,
//             05 clear fault memory
//   KWP2000   1A 80 identification, 18 02 FF FF list the faults, 17 hi lo one fault's
//             details, 14 FF FF clear the faults
// Clearing only with the engine stopped (DIAG_CLEAR_MAX_RPM).
#pragma once

#include <stdint.h>

#include "ds2_kline.h"
#include "ibus_client.h"
#include "nav_ble.h"

// True for the requests sent over the K-Line (the rest go over the I-Bus).
bool diagViaKline(const NavDiagRequest &req);
bool diagViaIbus(const NavDiagRequest &req);

// True if the request is one of those above.
bool diagRequestAllowed(const NavDiagRequest &req);
// True for the clear requests.
bool diagRequestClears(const NavDiagRequest &req);

// From the K-Line task: runs the phone's request, if one is waiting, and answers it.
// linkOff: Settings > DME link off (the K-Line is left alone). rpm: engine speed now.
// Returns true if it used the K-Line.
bool diagKlineService(Ds2Client &kline, NavBle &ble, bool linkOff, float rpm);

// From loop(), after IBusClient::poll(): starts the phone's request for an I-Bus unit, and
// answers it when the reply (or the timeout) comes.
void diagIbusService(IBusClient &ibus, NavBle &ble, float rpm);
