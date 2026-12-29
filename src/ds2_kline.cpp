#include "ds2_kline.h"

#include <driver/gpio.h>

#include <cstring>

#include "board_config.h"

namespace {
constexpr uint8_t MAX_REQ_LEN = 16;
constexpr uint32_t KLINE_TIMEOUT_MS = DS2_RESPONSE_TIMEOUT_MS;  // board_config.h
}  // namespace

const char *ds2StatusName(Ds2Status status) {
  switch (status) {
    case Ds2Status::Ok: return "OK";
    case Ds2Status::Timeout: return "No response from DME (ignition on?)";
    case Ds2Status::EchoMismatch: return "Echo mismatch (check cable/ignition)";
    case Ds2Status::BadLength: return "Bad response length";
    case Ds2Status::ChecksumError: return "Response checksum error";
    case Ds2Status::Rejected: return "DME rejected request";
  }
  return "Unknown error";
}

Ds2Client::Ds2Client(uint8_t uartNum) : _serial(uartNum) {}

void Ds2Client::begin(int rxPin, int txPin) {
  _serial.begin(KLINE_BAUD, KLINE_SERIAL_CONFIG, rxPin, txPin);
  // Attaching a UART's RX (core 3.3.x / IDF 5.4+) only enables the pad's input and leaves
  // its output driver as it was. Make sure it is off, as on the I-Bus (GPIO37 was left
  // driving low there); the input route to UART1 is unaffected.
  gpio_set_direction(static_cast<gpio_num_t>(rxPin), GPIO_MODE_INPUT);
  // Note: readExact() below implements its own KLINE_TIMEOUT_MS deadline (so it can
  // interleave _idleHook() calls while waiting) rather than relying on
  // HardwareSerial::readBytes()'s built-in timeout, but setTimeout() is still harmless
  // to set here for any other Stream method callers might use in the future.
  _serial.setTimeout(KLINE_TIMEOUT_MS);
}

bool Ds2Client::readExact(uint8_t *buf, size_t count, uint32_t timeoutMs) {
  size_t got = 0;
  uint32_t deadline = millis() + (timeoutMs != 0 ? timeoutMs : KLINE_TIMEOUT_MS);
  while (got < count) {
    int c = _serial.read();
    if (c >= 0) {
      buf[got++] = static_cast<uint8_t>(c);
      continue;
    }
    if (static_cast<int32_t>(millis() - deadline) >= 0) break;  // no data before deadline
    if (_idleHook) _idleHook();
  }
  return got == count;
}

uint8_t Ds2Client::xorChecksum(const uint8_t *data, size_t len) {
  uint8_t cs = 0;
  for (size_t i = 0; i < len; i++) cs ^= data[i];
  return cs;
}

bool Ds2Client::request(const uint8_t *payload, uint8_t payloadLen, uint8_t *resp,
                         uint8_t respCap, uint8_t &respLen, Ds2Status &status) {
  return requestTo(DME_ADDRESS, payload, payloadLen, resp, respCap, respLen, status);
}

bool Ds2Client::requestTo(uint8_t address, const uint8_t *payload, uint8_t payloadLen,
                           uint8_t *resp, uint8_t respCap, uint8_t &respLen, Ds2Status &status) {
  bool ok = exchange(address, payload, payloadLen, resp, respCap, respLen, status);
  _lastExchangeEndMs = millis();
  if (_lastExchangeEndMs == 0) _lastExchangeEndMs = 1;
  return ok;
}

bool Ds2Client::exchange(uint8_t address, const uint8_t *payload, uint8_t payloadLen,
                          uint8_t *resp, uint8_t respCap, uint8_t &respLen, Ds2Status &status) {
  status = Ds2Status::Ok;

  uint8_t frameLen = payloadLen + 3;  // addr + len + payload + checksum
  if (frameLen > MAX_REQ_LEN) {
    status = Ds2Status::BadLength;
    return false;
  }

  uint8_t frame[MAX_REQ_LEN];
  frame[0] = address;
  frame[1] = frameLen;
  memcpy(&frame[2], payload, payloadLen);
  frame[frameLen - 1] = xorChecksum(frame, frameLen - 1);

  // A pause after the last reply: the DME's is enough for it (DS2_REQUEST_GAP_MS); other
  // units only take a request after a longer quiet line (DIAG_REQUEST_GAP_MS).
  uint32_t gapMs = address == DME_ADDRESS ? DS2_REQUEST_GAP_MS : DIAG_REQUEST_GAP_MS;
  while (_lastExchangeEndMs != 0 && millis() - _lastExchangeEndMs < gapMs) {
    if (_idleHook) _idleHook();
  }

  // Half-duplex K-line: flush stale bytes, then write and expect our own frame echoed
  // back before the DME's real reply (mirrors ds2_request()'s reset_input_buffer()).
  while (_serial.available()) _serial.read();
  _serial.write(frame, frameLen);
  _serial.flush();

  uint8_t echo[MAX_REQ_LEN];
  if (!readExact(echo, frameLen)) {
    status = Ds2Status::Timeout;
    return false;
  }
  if (memcmp(echo, frame, frameLen) != 0) {
    status = Ds2Status::EchoMismatch;
    return false;
  }

  uint8_t header[2];
  if (!readExact(header, 2)) {
    status = Ds2Status::Timeout;
    return false;
  }
  // A reply from another address is a late one to an earlier request (e.g. the DME's,
  // slowed down through the OBD flap's resistor), not this one's.
  if (header[0] != address) {
    Serial.printf("DS2: asked %02X, a reply from %02X came - a late one, dropped\n", address, header[0]);
    uint32_t until = millis() + 50;  // let the rest of it pass
    while (static_cast<int32_t>(millis() - until) < 0) {
      while (_serial.available()) _serial.read();
      if (_idleHook) _idleHook();
    }
    status = Ds2Status::BadLength;
    return false;
  }
  uint8_t length = header[1];
  if (length < 4 || length > respCap) {
    Serial.printf("DS2: reply to request %02X %02X starts %02X %02X - length %u, room for %u\n",
                  payload[0], payloadLen > 1 ? payload[1] : 0, header[0], header[1], length,
                  respCap);
    status = Ds2Status::BadLength;
    return false;
  }

  resp[0] = header[0];
  resp[1] = header[1];
  if (!readExact(&resp[2], length - 2)) {
    status = Ds2Status::Timeout;
    return false;
  }

  respLen = length;  // also on a checksum error or a rejection
  if (xorChecksum(resp, length - 1) != resp[length - 1]) {
    status = Ds2Status::ChecksumError;
    return false;
  }
  if (resp[2] != DME_STATUS_OK) {
    status = Ds2Status::Rejected;
    return false;
  }

  respLen = length;
  return true;
}

bool Ds2Client::kwpRequest(uint8_t address, const uint8_t *data, uint8_t dataLen, uint8_t *resp,
                           uint8_t respCap, uint8_t &respLen, Ds2Status &status) {
  status = Ds2Status::Ok;
  respLen = 0;
  uint8_t frameLen = dataLen + 5;  // B8 addr F1 n ... checksum
  uint8_t frame[MAX_REQ_LEN + 3];
  if (frameLen > sizeof(frame) || respCap < 6) {
    status = Ds2Status::BadLength;
    return false;
  }
  frame[0] = 0xB8;
  frame[1] = address;
  frame[2] = 0xF1;
  frame[3] = dataLen;
  memcpy(&frame[4], data, dataLen);
  frame[frameLen - 1] = xorChecksum(frame, frameLen - 1);

  while (_lastExchangeEndMs != 0 && millis() - _lastExchangeEndMs < DIAG_REQUEST_GAP_MS) {
    if (_idleHook) _idleHook();
  }
  bool ok = false;
  do {
    while (_serial.available()) _serial.read();
    _serial.write(frame, frameLen);
    _serial.flush();
    uint8_t echo[sizeof(frame)];
    if (!readExact(echo, frameLen)) {
      status = Ds2Status::Timeout;
      break;
    }
    if (memcmp(echo, frame, frameLen) != 0) {
      status = Ds2Status::EchoMismatch;
      break;
    }
    // INPA allows the DSC MK60 a second to start its reply (DSC_MK60.prg's line setup).
    if (!readExact(resp, 4, KWP_RESPONSE_TIMEOUT_MS)) {
      status = Ds2Status::Timeout;
      break;
    }
    uint16_t total = 5 + resp[3];
    if (resp[0] != 0xB8 || resp[1] != 0xF1 || resp[2] != address || resp[3] == 0 ||
        total > respCap) {
      Serial.printf("KWP: reply to %02X %02X starts %02X %02X %02X %02X\n", address, data[0],
                    resp[0], resp[1], resp[2], resp[3]);
      status = Ds2Status::BadLength;
      break;
    }
    if (!readExact(resp + 4, total - 4)) {
      status = Ds2Status::Timeout;
      break;
    }
    respLen = static_cast<uint8_t>(total);
    if (xorChecksum(resp, total - 1) != resp[total - 1]) {
      status = Ds2Status::ChecksumError;
      break;
    }
    if (resp[4] == 0x7F) {
      status = Ds2Status::Rejected;
      break;
    }
    ok = true;
  } while (false);
  _lastExchangeEndMs = millis();
  if (_lastExchangeEndMs == 0) _lastExchangeEndMs = 1;
  return ok;
}

bool Ds2Client::readBlock(uint8_t selection, uint8_t *resp, uint8_t respCap, uint8_t &respLen,
                           Ds2Status &status) {
  const uint8_t payload[2] = {0x0B, selection};
  return request(payload, sizeof(payload), resp, respCap, respLen, status);
}

bool Ds2Client::readIgnitionRam(uint8_t *resp, uint8_t respCap, uint8_t &respLen,
                                 Ds2Status &status) {
  // RAM read: segment 0x01 (0xFFxxxx RAM), address 0xFF81FC, count 0x62 (98) bytes -
  // identical to RAM_READS[RAM_IGN] in mss54_logger.py.
  const uint8_t payload[6] = {0x06, 0x01, 0xFF, 0x81, 0xFC, 0x62};
  return request(payload, sizeof(payload), resp, respCap, respLen, status);
}

bool Ds2Client::readIdent(char *textOut, size_t textOutCap) {
  uint8_t resp[64];
  uint8_t respLen = 0;
  Ds2Status status;
  const uint8_t payload[1] = {0x00};
  if (!request(payload, sizeof(payload), resp, sizeof(resp), respLen, status)) {
    textOut[0] = '\0';
    return false;
  }
  size_t n = 0;
  for (uint8_t i = 3; i + 1 < respLen && n + 1 < textOutCap; i++) {
    uint8_t b = resp[i];
    textOut[n++] = (b >= 0x20 && b < 0x7F) ? static_cast<char>(b) : '.';
  }
  textOut[n] = '\0';
  return true;
}
