// BMW DS2 over K-Line transport (read-only), talking to the MSS54HP DME through the
// carrier board's L9637D K-Line transceiver (U2).
//
// This is a C++/Arduino port of the protocol implemented in mss54-logger/mss54_logger.py
// (open_kline/ds2_request/read_block/xor_checksum). Frame shape and error handling match
// the Python reference exactly:
//   Request frame:  [addr][len][payload...][xor checksum], len counts the whole frame.
//   K-Line is single-wire/half-duplex: our own transmitted bytes are read back first
//   (hardware echo through the transceiver) before the DME's actual reply arrives.
#pragma once

#include <Arduino.h>

enum class Ds2Status : uint8_t {
  Ok = 0,
  Timeout,       // did not receive the expected number of bytes in time
  EchoMismatch,  // echoed bytes did not match what we transmitted
  BadLength,     // response claimed an implausible frame length
  ChecksumError, // XOR checksum did not match
  Rejected,      // DME replied with a status byte other than STATUS_OK
};

const char *ds2StatusName(Ds2Status status);

class Ds2Client {
 public:
  // uartNum selects one of the ESP32-P4's hardware UARTs; this project uses UART1 (see
  // KLINE_UART_NUM in board_config.h).
  explicit Ds2Client(uint8_t uartNum);

  // Starts the K-Line UART at 9600 8E1, matching mss54_logger.py's open_kline().
  void begin(int rxPin, int txPin);

  // Raw DS2 request/response exchange. respCap is the caller's buffer size; respLen is
  // set to the number of bytes actually received (including the address/length/status
  // header and trailing checksum byte) on success.
  bool request(const uint8_t *payload, uint8_t payloadLen, uint8_t *resp, uint8_t respCap,
               uint8_t &respLen, Ds2Status &status);
  // The same to any control unit on the K-Line (diagnosis from the phone, diag_kline.h).
  // On a checksum error or a rejection respLen still holds the reply's length.
  bool requestTo(uint8_t address, const uint8_t *payload, uint8_t payloadLen, uint8_t *resp,
                 uint8_t respCap, uint8_t &respLen, Ds2Status &status);

  // BMW KWP2000 on the same K-Line (9600 8E1, no init), as INPA talks to the DSC MK60:
  //   request  B8 <address> F1 <n> <n data bytes> <xor checksum>
  //   reply    B8 F1 <address> <n> <n data bytes> <xor checksum>
  // A negative reply (7F ...) is Rejected; respLen still holds what arrived.
  bool kwpRequest(uint8_t address, const uint8_t *data, uint8_t dataLen, uint8_t *resp,
                  uint8_t respCap, uint8_t &respLen, Ds2Status &status);

  // DS2 "status block read" (request 0x0B <selection>), e.g. selection 0x03/0x13/0x23/0x16.
  bool readBlock(uint8_t selection, uint8_t *resp, uint8_t respCap, uint8_t &respLen,
                 Ds2Status &status);

  // DS2 RAM window read (request 0x06) for the live ignition-angle table (TZ[]/TZ_VE[]
  // starting at 0xFF81FC), used to derive live knock retard. Mirrors RAM_READS[RAM_IGN]
  // in mss54_logger.py.
  bool readIgnitionRam(uint8_t *resp, uint8_t respCap, uint8_t &respLen, Ds2Status &status);

  // DS2 identification request (0x00); copies the printable identification text into
  // textOut (NUL-terminated, truncated to textOutCap - 1).
  bool readIdent(char *textOut, size_t textOutCap);

  // Called repeatedly (not on any fixed schedule) while readExact() is waiting on the
  // K-Line - lets the caller keep servicing buttons/other buses responsive even while a
  // single DS2 exchange is blocked for up to KLINE_TIMEOUT_MS waiting on a DME that may
  // never reply (e.g. ignition off/no DME wired up). See main.cpp's registration of this
  // in setup() for why: without it, a single unresponsive request can stall loop() for
  // ~2s, and a full page sample can stack several of these back to back, long enough
  // that a quick button press goes completely unnoticed (see readExact() in ds2_kline.cpp).
  using IdleHook = void (*)();
  void setIdleHook(IdleHook hook) { _idleHook = hook; }

 private:
  uint32_t _lastExchangeEndMs = 0;  // end of the last reply (or failure)
  bool exchange(uint8_t address, const uint8_t *payload, uint8_t payloadLen, uint8_t *resp,
                uint8_t respCap, uint8_t &respLen, Ds2Status &status);
  bool readExact(uint8_t *buf, size_t count, uint32_t timeoutMs = 0);  // 0: KLINE_TIMEOUT_MS
  static uint8_t xorChecksum(const uint8_t *data, size_t len);

  HardwareSerial _serial;
  IdleHook _idleHook = nullptr;
};

// DS2 ignition RAM window layout (see RAM_IGN_START / ram_pos in mss54_logger.py).
constexpr uint32_t RAM_IGN_START = 0xFF81FCu;
inline uint8_t ramPos(uint32_t address) { return 3 + static_cast<uint8_t>(address - RAM_IGN_START); }
