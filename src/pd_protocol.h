// USB Power Delivery message encoding/decoding used by pd_source.* - just the handful of
// messages a fixed-supply source needs. Pure functions with no hardware access, so they
// can be compiled and tested on a PC.
//
// Layouts follow the USB PD specification (revision 2.0 messaging):
//   Header (16 bit): [14:12] number of data objects, [11:9] message ID, [8] power role
//     (1 = source), [7:6] spec revision (01b = 2.0), [5] data role (1 = DFP), [4:0] type.
//   Fixed-supply PDO (32 bit): [31:30] = 00b, [27] unconstrained power, [19:10] voltage
//     in 50 mV units, [9:0] maximum current in 10 mA units.
//   Fixed-supply Request (RDO, 32 bit): [30:28] object position (1-based), [26]
//     capability mismatch, [19:10] operating current, [9:0] maximum operating current,
//     both in 10 mA units.
#pragma once

#include <stdint.h>

namespace pd {

// Control messages (no data objects).
constexpr uint8_t CTRL_GOOD_CRC = 1;
constexpr uint8_t CTRL_ACCEPT = 3;
constexpr uint8_t CTRL_REJECT = 4;
constexpr uint8_t CTRL_PS_RDY = 6;
constexpr uint8_t CTRL_GET_SOURCE_CAP = 7;
constexpr uint8_t CTRL_GET_SINK_CAP = 8;
constexpr uint8_t CTRL_DR_SWAP = 9;
constexpr uint8_t CTRL_PR_SWAP = 10;
constexpr uint8_t CTRL_VCONN_SWAP = 11;
constexpr uint8_t CTRL_SOFT_RESET = 13;

// Data messages (one or more data objects).
constexpr uint8_t DATA_SOURCE_CAPABILITIES = 1;
constexpr uint8_t DATA_REQUEST = 2;

constexpr uint8_t MAX_DATA_OBJECTS = 7;

// Header for a message sent by this port: source, DFP, PD revision 2.0.
constexpr uint16_t makeHeader(uint8_t type, uint8_t messageId, uint8_t objectCount) {
  return static_cast<uint16_t>((type & 0x1F) | (1u << 5) | (1u << 6) | (1u << 8) |
                               ((messageId & 0x7u) << 9) | ((objectCount & 0x7u) << 12));
}

constexpr uint8_t headerType(uint16_t header) { return header & 0x1F; }
constexpr uint8_t headerMessageId(uint16_t header) { return (header >> 9) & 0x7; }
constexpr uint8_t headerObjectCount(uint16_t header) { return (header >> 12) & 0x7; }

// Fixed-supply PDO. `first` adds the flags that only the 5 V object carries; this port
// sets "unconstrained power" (it runs from the car, not from a battery of its own).
constexpr uint32_t makeFixedPdo(uint16_t millivolts, uint16_t milliamps, bool first) {
  return (static_cast<uint32_t>(millivolts / 50) << 10) | (milliamps / 10) |
         (first ? (1ul << 27) : 0ul);
}

struct Request {
  uint8_t objectPosition;      // 1-based index into the Source_Capabilities list
  uint16_t operatingMa;
  uint16_t maxOperatingMa;
  bool capabilityMismatch;
};

constexpr Request parseRequest(uint32_t rdo) {
  return Request{static_cast<uint8_t>((rdo >> 28) & 0x7),
                 static_cast<uint16_t>(((rdo >> 10) & 0x3FF) * 10),
                 static_cast<uint16_t>((rdo & 0x3FF) * 10), ((rdo >> 26) & 1) != 0};
}

// Compile-time checks against well-known encodings: a 5 V / 3 A fixed PDO is 0x0001912C
// before flags, 20 V / 3 A is 0x0006412C, and a one-object Source_Capabilities header
// from a source/DFP at revision 2.0 with message ID 0 is 0x1161.
static_assert(makeFixedPdo(5000, 3000, false) == 0x0001912Cul, "5 V PDO encoding");
static_assert(makeFixedPdo(5000, 3000, true) == 0x0801912Cul, "first PDO flag");
static_assert(makeFixedPdo(20000, 3000, false) == 0x0006412Cul, "20 V PDO encoding");
static_assert(makeHeader(DATA_SOURCE_CAPABILITIES, 0, 1) == 0x1161, "header encoding");
static_assert(headerObjectCount(makeHeader(DATA_REQUEST, 3, 1)) == 1, "header object count");
static_assert(headerMessageId(makeHeader(DATA_REQUEST, 3, 1)) == 3, "header message id");
// Request for object 5 (20 V), 3.00 A operating and maximum: 0x5004B12C.
static_assert(parseRequest(0x5004B12Cul).objectPosition == 5, "RDO position");
static_assert(parseRequest(0x5004B12Cul).operatingMa == 3000, "RDO operating current");
static_assert(parseRequest(0x5004B12Cul).maxOperatingMa == 3000, "RDO max current");

}  // namespace pd
