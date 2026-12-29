// BMW I-Bus client - reads the Light Control Module's dimmer level (for backlight sync),
// passively listens for the Instrument Cluster Electronics' (IKE) free broadcasts:
// ambient/coolant temperature and vehicle speed/RPM, and asks the IKE for the dashboard
// clock's time and date (car_clock.* sets the board's own clock from them).
//
// This is a *different bus* from the DME's K-Line (ds2_kline.*): same electrical style
// (single-wire, 9600 8E1, open-drain) and even the same framing idea
// ([SRC][LEN][DST][DATA...][XOR checksum]), but a different physical wire in the car and
// a different (shared, multi-master) transceiver circuit. Frame layout and device
// addresses are cross-checked against the OpenBM project (github.com/cgart/OpenBM), the
// BlueBus project (github.com/tedsalmon/BlueBus) and the xbusx protocol docs
// (github.com/emdzej/xbusx) - all independently agree on the byte layouts used here.
//
// Unlike the DME's point-to-point DS2 link, the I-Bus is a shared bus with other BMW
// modules already talking on it, so this client is passive-first: it continuously
// parses whatever frames go by (self-resyncing on the LEN byte + checksum, no fixed
// polling needed). The IKE's speed/RPM (0x18) and temperature (0x19) broadcasts need no
// query at all - they're sent by the cluster on its own. The LCM's dimmer level and the
// cluster clock's time and date are asked for: one short request at a time, only after
// the bus has been idle for a short while (see maybeQuery()).
#pragma once

#include <Arduino.h>

#include "board_config.h"

// Snapshot of the IKE's free broadcasts. Each half is independently valid/stale - the
// cluster broadcasts temperature and speed/RPM on its own schedules.
struct IkeTelemetry {
  bool tempValid = false;
  int8_t ambientTempC = 0;
  int8_t coolantTempC = 0;
  uint32_t tempUpdateMs = 0;

  bool speedRpmValid = false;
  uint16_t speedKmh = 0;
  uint16_t rpm = 0;
  uint32_t speedRpmUpdateMs = 0;
};

// The cluster clock as the IKE last reported it. The IKE sends the time and date as text
// formatted the way the cluster is set up: "17:49" or " 5:49PM", and "21.11.2026" or
// "11/21/2026". Both are parsed into numbers here; the hour is always 0-23.
struct IkeClock {
  bool timeValid = false;
  uint8_t hour = 0;           // 0-23
  uint8_t minute = 0;
  bool twelveHour = false;    // the cluster shows a 12-hour clock (AM/PM)
  uint32_t timeUpdateMs = 0;  // millis() when the time last arrived
  uint32_t timeSeq = 0;       // +1 for every time message, so a reader can spot new ones
  bool minuteStarted = false; // that message showed a new minute: the seconds were ~0 then

  bool dateValid = false;
  uint8_t day = 0;
  uint8_t month = 0;
  uint16_t year = 0;
  bool monthFirst = false;    // the cluster writes the date month first ("12/25/2026")
  uint32_t dateSeq = 0;       // +1 for every date message
};

class IBusClient {
 public:
  explicit IBusClient(uint8_t uartNum);

  void begin(int rxPin, int txPin);

  // Call every loop() iteration. Non-blocking: parses whatever bytes are available and,
  // if the dimmer reading is missing or stale, opportunistically queries the LCM.
  void poll();

  bool dimmerValid() const { return _dimmerValid; }
  uint8_t dimmerRaw() const { return _dimmerRaw; }
  uint32_t lastUpdateMs() const { return _lastUpdateMs; }

  // Snapshot of the IKE's latest free broadcasts (see IkeTelemetry above).
  const IkeTelemetry &ike() const { return _ike; }

  // The cluster clock's time and date (see IkeClock above).
  const IkeClock &clock() const { return _clock; }

  // Timestamp of the last successfully checksummed frame from ANY device (not just the
  // ones we decode) - a simple "is something talking on this bus at all" signal, used by
  // main.cpp for the overall I-Bus connection indicator.
  uint32_t lastFrameMs() const { return _lastValidFrameMs; }

  // Sets the cluster's clock and date the way the navigation computer does: OBC input
  // (0x40) from the GT (0x3B) to the cluster, 40 02 <day> <month> <year % 100> and
  // 40 01 <hour> <minute> (github.com/piersholt/wilhelm-docs gt/40.md; in 12-hour mode
  // the hour is 1-12 with 0x80 for PM). Sent while the car is awake, then the cluster's
  // time and date are asked for again.
  void setClusterClock(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t minute);

  // Battery voltage from the light module (see IBUS_BATTERY_QUERY_MS in board_config.h).
  // Diagnosis from the phone over the I/K-Bus (diag_kline.h): a DS2 request to a body
  // control unit, sent from the diagnosis address (0x3F) as the cluster passes on INPA's
  // requests from OBD pin 8. False if one is still running or the car is asleep.
  bool diagStart(uint8_t address, const uint8_t *request, uint8_t len);
  // 0: still waiting; 1: the reply is in `out` as a DS2 frame (address, length, data,
  // checksum); 2: no reply.
  uint8_t diagPoll(uint8_t *out, uint16_t cap, uint16_t &outLen);

  bool batteryValid() const { return _batteryValid; }
  float batteryVolts() const { return _batteryVolts; }
  uint32_t batteryUpdateMs() const { return _batteryUpdateMs; }

 private:
  // Ordinary frames are short; a longer length byte is taken as a lost sync. Only the
  // reply to a diagnosis request may be long (up to the I-Bus maximum).
  static constexpr uint16_t MAX_NORMAL_FRAME = 48;
  static constexpr uint16_t MAX_FRAME = 257;

  void handleFrame(const uint8_t *frame, uint16_t len);
  void handleLcmFrame(uint8_t dst, const uint8_t *data, uint8_t dataLen);
  void handleIkeFrame(uint8_t dst, const uint8_t *data, uint8_t dataLen);
  void handleClockText(uint8_t field, const uint8_t *text, uint8_t textLen);
  void maybeQuery();
  bool sendFrame(uint8_t dst, const uint8_t *data, uint8_t dataLen,
                 uint8_t src = IBUS_DEV_DIAG);
  static uint8_t xorChecksum(const uint8_t *data, size_t len);

  HardwareSerial _serial;
  uint8_t _buf[MAX_FRAME];
  uint16_t _bufLen = 0;
  uint32_t _lastByteMs = 0;

  uint8_t _dimmerRaw = 0;
  bool _dimmerValid = false;
  uint32_t _lastUpdateMs = 0;
  uint32_t _lastQueryMs = 0;
  uint32_t _lastBatteryQueryMs = 0;
  float _batteryVolts = 0.0f;
  uint8_t _batteryRaw = 0;
  bool _batteryValid = false;
  uint32_t _batteryUpdateMs = 0;
  uint32_t _lastValidFrameMs = 0;
  uint32_t _lastSendMs = 0;
  uint32_t _lastTimeQueryMs = 0;
  uint32_t _lastDateQueryMs = 0;
  bool _minuteEdgeSeen = false;  // a time message has shown the minute changing
  // setClusterClock(): 0 nothing to send, 1 the date next, 2 the time next
  uint8_t _clockSetStep = 0;
  uint8_t _setDate[3] = {};  // day, month, year % 100
  uint8_t _setTime[2] = {};  // hour byte (12-hour form already applied), minute

  // diagStart(): 0 idle, 1 to send, 2 waiting for the reply, 3 reply in, 4 no reply
  uint8_t _diagState = 0;
  uint8_t _diagAddr = 0;
  uint8_t _diagReq[2] = {};
  uint8_t _diagReqLen = 0;
  uint8_t _diagTries = 0;
  uint32_t _diagSentMs = 0;
  uint8_t _diagReply[MAX_FRAME] = {};
  uint16_t _diagReplyLen = 0;

  IkeTelemetry _ike;
  IkeClock _clock;
};
