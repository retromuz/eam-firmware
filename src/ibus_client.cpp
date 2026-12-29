#include "ibus_client.h"

#include <driver/gpio.h>

#include <ctype.h>
#include <string.h>

#include "board_config.h"

namespace {
// Message types/sub-IDs, cross-checked against github.com/cgart/OpenBM's ibus.h,
// github.com/tedsalmon/BlueBus's ibus.c/ibus.h and the github.com/emdzej/xbusx protocol
// docs - all three independently agree on these byte layouts.
constexpr uint8_t MSG_DIAG_STATUS_REQ = 0x0B;      // diagnostic status request (LCM: battery)
constexpr uint8_t MSG_DIA_ACK = 0xA0;               // diagnostic acknowledge/reply
constexpr uint8_t DIA_ACK_SUBID_LIGHT_STATE = 0xC1; // reply sub-id for the light/dimmer state
constexpr uint8_t DIMMER_BYTE_INDEX_IN_DATA = 16;   // DATA[16] in the 0xC1 reply payload

// The LCM's own instrument backlight (terminal 58G) message: D0 05 BF 5C <level> 00 <cs>,
// level 0xFF = full brightness, lower = dimmer (github.com/piersholt/wilhelm-docs,
// lcm/5c.md). 0x5D asks the LCM to send it. This is what the board follows; the 0xC1
// diagnostic reply above is still accepted but wasn't seen on a real E46.
constexpr uint8_t MSG_LCM_BACKLIGHT = 0x5C;
constexpr uint8_t MSG_LCM_BACKLIGHT_REQ = 0x5D;

// IKE (instrument cluster) free broadcasts - no query needed, see ibus_client.h.
constexpr uint8_t MSG_IKE_SPEED_RPM = 0x18;  // DATA[1]*2 = km/h, DATA[2]*100 = RPM
constexpr uint8_t MSG_IKE_TEMP = 0x19;       // DATA[1] = ambient degC (signed), DATA[2] = coolant degC
// OBC input (GT -> cluster): sets the clock (field 1: hour, minute) and the date (field 2:
// day, month, two-digit year). github.com/piersholt/wilhelm-docs gt/40.md.
constexpr uint8_t MSG_OBC_INPUT = 0x40;
constexpr uint8_t OBC_FIELD_TIME = 0x01;
constexpr uint8_t OBC_FIELD_DATE = 0x02;

// Dashboard clock. The IKE sends "update display text" (0x24) to the display modules
// (ANZV, 0xE7) with DATA[1] = field (0x01 time, 0x02 date), DATA[2] = flags and the text
// from DATA[3] on, e.g. 80 0C E7 24 01 00 "17:49  " and 80 0F E7 24 02 00 "21.11.2026".
// It sends them when they change and in answer to an on-board computer data request
// (0x41) with DATA[1] = field and DATA[2] = 0x01 "current value". Layout from the
// xoutpost.com and BlueBus I-Bus logs; see README "I-Bus".
constexpr uint8_t MSG_IKE_TEXT_UPDATE = 0x24;
constexpr uint8_t MSG_OBC_DATA_REQ = 0x41;
constexpr uint8_t CLOCK_FIELD_TIME = 0x01;
constexpr uint8_t CLOCK_FIELD_DATE = 0x02;
constexpr uint8_t OBC_REQ_CURRENT_VALUE = 0x01;

// Reads an unsigned number from text[i..], skipping leading spaces. Returns false if
// there is no digit.
bool readNumber(const uint8_t *text, uint8_t len, uint8_t &i, uint16_t &value) {
  while (i < len && text[i] == ' ') i++;
  if (i >= len || !isdigit(text[i])) return false;
  value = 0;
  uint8_t digits = 0;
  while (i < len && isdigit(text[i]) && digits < 5) {
    value = value * 10 + (text[i] - '0');
    i++;
    digits++;
  }
  return true;
}
}  // namespace

IBusClient::IBusClient(uint8_t uartNum) : _serial(uartNum) {}

void IBusClient::begin(int rxPin, int txPin) {
  _serial.begin(IBUS_BAUD, IBUS_SERIAL_CONFIG, rxPin, txPin);
  // GPIO37 comes out of the boot ROM as UART0 TX (its boot log), output driver on.
  // Attaching UART2's RX (core 3.3.x / IDF 5.4+) only enables the pad's input, so it kept
  // driving 0 and held the transceiver's RX line low: no I-Bus byte was ever received.
  // Switch the output driver off; the input route to UART2 is unaffected.
  gpio_set_direction(static_cast<gpio_num_t>(rxPin), GPIO_MODE_INPUT);
  _lastByteMs = millis();
}

uint8_t IBusClient::xorChecksum(const uint8_t *data, size_t len) {
  uint8_t cs = 0;
  for (size_t i = 0; i < len; i++) cs ^= data[i];
  return cs;
}

void IBusClient::poll() {
  while (_serial.available()) {
    uint8_t b = _serial.read();
    _lastByteMs = millis();

    if (_bufLen >= MAX_FRAME) _bufLen = 0;  // overflow guard, resync from scratch
    _buf[_bufLen++] = b;

    if (_bufLen < 2) continue;

    uint16_t expectedTotal = _buf[1] + 2;  // SRC + LEN + (LEN bytes: DST+DATA+CHECKSUM)
    uint16_t limit = (_diagState == 2 && _buf[0] == _diagAddr) ? MAX_FRAME : MAX_NORMAL_FRAME;
    if (expectedTotal > limit || expectedTotal < 4) {
      // Implausible length byte: this wasn't really a frame start. Drop the first byte
      // and try realigning from the next one (self-resyncing, no fixed polling needed).
      memmove(_buf, _buf + 1, --_bufLen);
      continue;
    }
    if (_bufLen < expectedTotal) continue;  // frame not complete yet, keep accumulating

    if (xorChecksum(_buf, expectedTotal - 1) == _buf[expectedTotal - 1]) {
      _lastValidFrameMs = millis();
      handleFrame(_buf, expectedTotal);
      _bufLen = 0;
    } else {
      // Checksum mismatch: our sync point was wrong rather than real bus corruption.
      // Drop the first byte and retry from the next one.
      memmove(_buf, _buf + 1, --_bufLen);
    }
  }

  // A diagnosis request without a reply: once more (a frame can be lost to a collision),
  // then give up.
  if (_diagState == 2 && millis() - _diagSentMs > IBUS_DIAG_TIMEOUT_MS) {
    _diagState = _diagTries < IBUS_DIAG_TRIES ? 1 : 4;
  }

  maybeQuery();
}

bool IBusClient::diagStart(uint8_t address, const uint8_t *request, uint8_t len) {
  uint32_t now = millis();
  if (_diagState != 0 || len == 0 || len > sizeof(_diagReq)) return false;
  if (_lastValidFrameMs == 0 || now - _lastValidFrameMs > IBUS_AWAKE_WINDOW_MS) return false;
  _diagAddr = address;
  memcpy(_diagReq, request, len);
  _diagReqLen = len;
  _diagTries = 0;
  _diagState = 1;  // maybeQuery() sends it when the bus is free
  return true;
}

uint8_t IBusClient::diagPoll(uint8_t *out, uint16_t cap, uint16_t &outLen) {
  outLen = 0;
  if (_diagState == 4) {
    _diagState = 0;
    return 2;
  }
  if (_diagState != 3) return 0;
  _diagState = 0;
  // I-Bus: src len dst data.. xor  ->  DS2: address len(whole frame) data.. xor
  uint16_t dataLen = _diagReplyLen - 4;
  if (dataLen + 3 > cap || dataLen + 3 > 255) return 2;
  out[0] = _diagAddr;
  out[1] = static_cast<uint8_t>(dataLen + 3);
  memcpy(out + 2, _diagReply + 3, dataLen);
  out[dataLen + 2] = xorChecksum(out, dataLen + 2);
  outLen = dataLen + 3;
  return 1;
}

void IBusClient::handleFrame(const uint8_t *frame, uint16_t len) {
  uint8_t src = frame[0];
  uint8_t dst = frame[2];
  const uint8_t *data = &frame[3];
  uint8_t dataLen = static_cast<uint8_t>(len - 4);  // exclude SRC, LEN, DST, CHECKSUM

  // The reply to the phone's diagnosis request (diagStart()).
  if (_diagState == 2 && src == _diagAddr && dst == IBUS_DEV_DIAG) {
    memcpy(_diagReply, frame, len);
    _diagReplyLen = len;
    _diagState = 3;
    return;
  }


  if (src == IBUS_DEV_LCM) {
    handleLcmFrame(dst, data, dataLen);
  } else if (src == IBUS_DEV_IKE) {
    handleIkeFrame(dst, data, dataLen);
  }
}

void IBusClient::handleLcmFrame(uint8_t dst, const uint8_t *data, uint8_t dataLen) {
  // Diagnostic status reply to our 0x0B: the battery voltage (IBUS_BATTERY_QUERY_MS).
  if (dst == IBUS_DEV_DIAG && dataLen > LCM_BATTERY_DATA_INDEX && data[0] == MSG_DIA_ACK &&
      data[1] != DIA_ACK_SUBID_LIGHT_STATE) {
    uint8_t raw = data[LCM_BATTERY_DATA_INDEX];
    _batteryVolts = raw * LCM_BATTERY_VOLTS_PER_STEP + LCM_BATTERY_OFFSET_V;
    if (IBUS_DATA_LOG_ENABLED && raw != _batteryRaw) {
      Serial.printf("I-Bus battery raw=0x%02X = %.2f V\n", raw, static_cast<double>(_batteryVolts));
    }
    _batteryRaw = raw;
    _batteryValid = true;
    _batteryUpdateMs = millis();
    return;
  }
  uint8_t level;
  if (dataLen >= 2 && data[0] == MSG_LCM_BACKLIGHT) {
    level = data[1];  // broadcast, or the answer to our 0x5D request
  } else if (dst == IBUS_DEV_DIAG && dataLen > DIMMER_BYTE_INDEX_IN_DATA &&
             data[0] == MSG_DIA_ACK && data[1] == DIA_ACK_SUBID_LIGHT_STATE) {
    level = data[DIMMER_BYTE_INDEX_IN_DATA];
  } else {
    return;
  }
  if (IBUS_DATA_LOG_ENABLED && (!_dimmerValid || level != _dimmerRaw)) {
    Serial.printf("I-Bus dimmer raw=0x%02X\n", level);
  }
  _dimmerRaw = level;
  _dimmerValid = true;
  _lastUpdateMs = millis();
}

void IBusClient::handleIkeFrame(uint8_t dst, const uint8_t *data, uint8_t dataLen) {
  // Clock text goes to the display modules (0xE7), whoever asked for it.
  if (dataLen >= 4 && data[0] == MSG_IKE_TEXT_UPDATE &&
      (data[1] == CLOCK_FIELD_TIME || data[1] == CLOCK_FIELD_DATE)) {
    handleClockText(data[1], data + 3, dataLen - 3);
    return;
  }

  // Speed/RPM and temperature go to GLO (0xBF) - free, no query needed.
  if (dst != IBUS_DEV_GLO || dataLen < 3) return;

  if (data[0] == MSG_IKE_SPEED_RPM) {
    _ike.speedKmh = static_cast<uint16_t>(data[1]) * 2;
    _ike.rpm = static_cast<uint16_t>(data[2]) * 100;
    _ike.speedRpmValid = true;
    _ike.speedRpmUpdateMs = millis();
    if (IBUS_DATA_LOG_ENABLED) Serial.printf("I-Bus IKE speed=%u km/h rpm=%u\n", _ike.speedKmh, _ike.rpm);
  } else if (data[0] == MSG_IKE_TEMP) {
    _ike.ambientTempC = static_cast<int8_t>(data[1]);
    _ike.coolantTempC = static_cast<int8_t>(data[2]);
    _ike.tempValid = true;
    _ike.tempUpdateMs = millis();
    if (IBUS_DATA_LOG_ENABLED) {
      Serial.printf("I-Bus IKE ambient=%d C coolant=%d C\n", _ike.ambientTempC, _ike.coolantTempC);
    }
  }
}

void IBusClient::handleClockText(uint8_t field, const uint8_t *text, uint8_t textLen) {
  char shown[24];
  uint8_t n = textLen < sizeof(shown) - 1 ? textLen : sizeof(shown) - 1;
  for (uint8_t k = 0; k < n; k++) shown[k] = isprint(text[k]) ? static_cast<char>(text[k]) : '?';
  shown[n] = '\0';

  uint8_t i = 0;
  if (field == CLOCK_FIELD_TIME) {
    // "17:49", " 5:49PM", "05:49 PM" ...
    uint16_t hour, minute;
    bool ok = readNumber(text, textLen, i, hour) && i < textLen && text[i] == ':';
    if (ok) {
      i++;
      ok = readNumber(text, textLen, i, minute);
    }
    bool pm = false, am = false;
    for (uint8_t k = i; ok && k < textLen; k++) {
      if (text[k] == 'P' || text[k] == 'p') pm = true;
      if (text[k] == 'A' || text[k] == 'a') am = true;
    }
    bool twelve = am || pm;
    if (ok && twelve) {
      ok = hour >= 1 && hour <= 12;
      if (hour == 12) hour = 0;
      if (pm) hour += 12;
    }
    if (!ok || hour > 23 || minute > 59) {
      if (_clock.timeValid) Serial.printf("I-Bus IKE time \"%s\" - no valid time\n", shown);
      _clock.timeValid = false;
      return;
    }

    uint32_t now = millis();
    // A message one minute after the previous one, which arrived recently, means the
    // minute changed between the two: the seconds are close to zero right now.
    bool nextMinute = false;
    if (_clock.timeValid && now - _clock.timeUpdateMs < 65000) {
      uint16_t before = _clock.hour * 60 + _clock.minute;
      uint16_t after = hour * 60 + minute;
      nextMinute = after == (before + 1) % 1440;
    }
    _clock.hour = static_cast<uint8_t>(hour);
    _clock.minute = static_cast<uint8_t>(minute);
    _clock.twelveHour = twelve;
    _clock.timeValid = true;
    _clock.timeUpdateMs = now;
    _clock.minuteStarted = nextMinute;
    _clock.timeSeq++;
    if (nextMinute) _minuteEdgeSeen = true;
    if (IBUS_DATA_LOG_ENABLED) Serial.printf("I-Bus IKE time \"%s\" = %02u:%02u%s\n", shown, hour, minute,
                  nextMinute ? " (minute just started)" : "");
  } else {
    // "21.11.2026" (day first) or "11/21/2026" (month first).
    uint16_t a, b, year;
    char sep = 0;
    bool ok = readNumber(text, textLen, i, a) && i < textLen;
    if (ok) {
      sep = static_cast<char>(text[i++]);
      ok = (sep == '.' || sep == '/' || sep == '-') && readNumber(text, textLen, i, b) &&
           i < textLen && text[i] == static_cast<uint8_t>(sep);
    }
    if (ok) {
      i++;
      ok = readNumber(text, textLen, i, year);
    }
    uint16_t day = sep == '/' ? b : a;
    uint16_t month = sep == '/' ? a : b;
    if (ok && year < 100) year += 2000;
    static const uint8_t DAYS_IN_MONTH[12] = {31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (!ok || month < 1 || month > 12 || day < 1 || day > DAYS_IN_MONTH[month - 1] ||
        year < 2000 || year > 2099) {
      // E.g. "--.--.2026": the cluster has no date (never set). Counted as none, so it is
      // set from the phone (main.cpp: syncClockFromPhone()).
      if (_clock.dateValid) Serial.printf("I-Bus IKE date \"%s\" - no valid date\n", shown);
      _clock.dateValid = false;
      return;
    }
    _clock.day = static_cast<uint8_t>(day);
    _clock.month = static_cast<uint8_t>(month);
    _clock.year = year;
    _clock.dateValid = true;
    _clock.monthFirst = sep == '/';
    _clock.dateSeq++;
    if (IBUS_DATA_LOG_ENABLED) Serial.printf("I-Bus IKE date \"%s\" = %04u-%02u-%02u\n", shown, year, month, day);
  }
}

bool IBusClient::sendFrame(uint8_t dst, const uint8_t *data, uint8_t dataLen, uint8_t src) {
  uint8_t frame[16];  // the longest we send: the date (40 02 day month year), 9 bytes
  uint8_t frameLen = dataLen + 4;  // SRC + LEN + DST + data + CHECKSUM
  if (frameLen > sizeof(frame)) {
    Serial.printf("I-Bus: frame to %02X too long to send (%u bytes)\n", dst, frameLen);
    return false;
  }

  frame[0] = src;
  frame[1] = dataLen + 2;  // DST + data + CHECKSUM
  frame[2] = dst;
  memcpy(&frame[3], data, dataLen);
  frame[frameLen - 1] = xorChecksum(frame, frameLen - 1);

  _serial.write(frame, frameLen);
  _serial.flush();
  // Our own write loops back on this shared bus and will be parsed by poll() above
  // like any other frame - harmless, since it won't match the LCM reply pattern.
  return true;
}

void IBusClient::setClusterClock(uint16_t year, uint8_t month, uint8_t day, uint8_t hour,
                                 uint8_t minute) {
  _setDate[0] = day;
  _setDate[1] = month;
  _setDate[2] = static_cast<uint8_t>(year % 100);
  uint8_t h = hour;
  if (_clock.twelveHour) {
    h = hour % 12 == 0 ? 12 : hour % 12;
    if (hour >= 12) h |= 0x80;  // PM
  }
  _setTime[0] = h;
  _setTime[1] = minute;
  _clockSetStep = 1;
}

// At most one request per call, each only after the bus has been quiet for a moment and
// not straight after our previous one.
void IBusClient::maybeQuery() {
  uint32_t now = millis();
  // Listen first: only talk while the car is already talking. Any frame on the I/K-Bus
  // wakes the cluster, radio and the rest, so a board running from USB (or a constant
  // 12 V feed) with the car asleep must stay silent.
  if (_lastValidFrameMs == 0 || now - _lastValidFrameMs > IBUS_AWAKE_WINDOW_MS) return;
  if (now - _lastByteMs < IBUS_MIN_IDLE_MS) return;  // bus busy, don't risk a collision
  if (now - _lastSendMs < IBUS_SEND_GAP_MS) return;

  // The phone's diagnosis request first; nothing else while its reply is awaited (the
  // light module's battery reply would come to the same diagnosis address).
  if (_diagState == 1) {
    sendFrame(_diagAddr, _diagReq, _diagReqLen, IBUS_DEV_DIAG);
    _diagTries++;
    _diagState = 2;
    _diagSentMs = _lastSendMs = now;
    return;
  }
  if (_diagState == 2) return;

  // setClusterClock(): the date, then the time (OBC input from the GT), then read back.
  if (_clockSetStep != 0) {
    uint8_t payload[5] = {MSG_OBC_INPUT, 0, 0, 0, 0};
    uint8_t len;
    if (_clockSetStep == 1) {
      payload[1] = OBC_FIELD_DATE;
      memcpy(payload + 2, _setDate, 3);
      len = 5;
      _clockSetStep = 2;
    } else {
      payload[1] = OBC_FIELD_TIME;
      memcpy(payload + 2, _setTime, 2);
      len = 4;
      _clockSetStep = 0;
      _lastTimeQueryMs = _lastDateQueryMs = 0;  // read them back straight away
      _minuteEdgeSeen = false;
    }
    sendFrame(IBUS_DEV_IKE, payload, len, IBUS_DEV_GT);
    _lastSendMs = now;
    return;
  }

  // Battery voltage: the light module's diagnostic status (see IBUS_BATTERY_QUERY_MS).
  if (now - _lastBatteryQueryMs >= IBUS_BATTERY_QUERY_MS) {
    const uint8_t payload[1] = {MSG_DIAG_STATUS_REQ};
    if (sendFrame(IBUS_DEV_LCM, payload, sizeof(payload))) _lastBatteryQueryMs = _lastSendMs = now;
    return;
  }

  // LCM dimmer level.
  if (now - _lastQueryMs >= IBUS_QUERY_INTERVAL_MS) {
    const uint8_t payload[1] = {MSG_LCM_BACKLIGHT_REQ};
    if (sendFrame(IBUS_DEV_LCM, payload, sizeof(payload))) _lastQueryMs = _lastSendMs = now;
    return;
  }

  // Clock time: asked often until a minute change has been seen (that is what pins down
  // the seconds), then now and again to catch the clock being set.
  uint32_t timeInterval = _minuteEdgeSeen     ? IBUS_CLOCK_QUERY_INTERVAL_MS
                          : _clock.timeValid ? IBUS_CLOCK_SYNC_INTERVAL_MS
                                             : IBUS_CLOCK_RETRY_INTERVAL_MS;
  if (now - _lastTimeQueryMs >= timeInterval) {
    const uint8_t payload[3] = {MSG_OBC_DATA_REQ, CLOCK_FIELD_TIME, OBC_REQ_CURRENT_VALUE};
    if (sendFrame(IBUS_DEV_IKE, payload, sizeof(payload))) _lastTimeQueryMs = _lastSendMs = now;
    return;
  }

  // Clock date.
  uint32_t dateInterval =
      _clock.dateValid ? IBUS_DATE_QUERY_INTERVAL_MS : IBUS_CLOCK_RETRY_INTERVAL_MS;
  if (now - _lastDateQueryMs >= dateInterval) {
    const uint8_t payload[3] = {MSG_OBC_DATA_REQ, CLOCK_FIELD_DATE, OBC_REQ_CURRENT_VALUE};
    if (sendFrame(IBUS_DEV_IKE, payload, sizeof(payload))) _lastDateQueryMs = _lastSendMs = now;
  }
}
