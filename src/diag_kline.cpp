#include "diag_kline.h"

#include <Arduino.h>

#include "board_config.h"

bool diagRequestAllowed(const NavDiagRequest &req) {
  const uint8_t *r = req.request;
  uint8_t len = req.length;
  if (req.protocol == NAV_DIAG_KWP) {
    if (len == 2 && r[0] == 0x1A && r[1] == 0x80) return true;
    if (len == 4 && r[0] == 0x18 && r[1] == 0x02 && r[2] == 0xFF && r[3] == 0xFF) return true;
    if (len == 3 && r[0] == 0x17) return true;
    return len == 3 && r[0] == 0x14 && r[1] == 0xFF && r[2] == 0xFF;
  }
  // 04 alone: read the fault memory, as the rain / light sensor (RLS_DS2) takes it.
  if (len == 1 && (r[0] == 0x00 || r[0] == 0x04 || r[0] == 0x05)) return true;
  // 05 00 00: clear, as the body module (ZKE5) takes it (INPA's FS_LOESCHEN).
  if (len == 3 && r[0] == 0x05 && r[1] == 0x00 && r[2] == 0x00) return true;
  // 05 01 ... 05 08: clear one block, as the light module (LSZ_2) takes it.
  if (len == 2 && r[0] == 0x05 && r[1] >= 0x01 && r[1] <= 0x08) return true;
  return len == 2 && r[0] == 0x04;
}

bool diagRequestClears(const NavDiagRequest &req) {
  if (req.protocol == NAV_DIAG_KWP) return req.length >= 1 && req.request[0] == 0x14;
  return req.length >= 1 && req.request[0] == 0x05;
}

bool diagViaKline(const NavDiagRequest &req) {
  if (req.protocol == NAV_DIAG_KWP) return true;
  uint8_t a = req.address;
  return a == DME_ADDRESS || a == DIAG_GEARBOX_ADDRESS || a == DIAG_CLUSTER_ADDRESS;
}
bool diagViaIbus(const NavDiagRequest &req) { return !diagViaKline(req); }

namespace {
const char *diagWhat(const NavDiagRequest &req) {
  bool kwp = req.protocol == NAV_DIAG_KWP;
  if (diagRequestClears(req)) return "clear faults";
  if (kwp) return req.request[0] == 0x18 ? "list faults" : req.request[0] == 0x17 ? "fault details" : "ident";
  return req.request[0] == 0x04 ? "read faults" : "ident";
}
}  // namespace

namespace {
// Log text for a diagnosis reply (ds2StatusName() names the DME, this is any unit).
const char *diagStatusText(Ds2Status status) {
  switch (status) {
    case Ds2Status::Ok: return "OK";
    case Ds2Status::Timeout: return "no reply";
    case Ds2Status::EchoMismatch: return "echo mismatch";
    case Ds2Status::BadLength: return "bad reply length";
    case Ds2Status::ChecksumError: return "checksum error";
    case Ds2Status::Rejected: return "rejected";
  }
  return "error";
}

// For a rejected KWP reply (... 7F <service> <code> cs), " (7F 14 22)"; otherwise "".
const char *diagNrcText(Ds2Status status, const uint8_t *resp, uint8_t len) {
  static char text[20];
  text[0] = 0;
  if (status == Ds2Status::Rejected && len >= 7 && resp[4] == 0x7F) {
    snprintf(text, sizeof(text), " (7F %02X %02X)", resp[5], resp[6]);
  }
  return text;
}

uint8_t resultOf(Ds2Status status) {
  switch (status) {
    case Ds2Status::Ok: return NAV_DIAG_OK;
    case Ds2Status::Timeout: return NAV_DIAG_TIMEOUT;
    case Ds2Status::EchoMismatch: return NAV_DIAG_ECHO;
    case Ds2Status::BadLength: return NAV_DIAG_BAD_LENGTH;
    case Ds2Status::ChecksumError: return NAV_DIAG_CHECKSUM;
    case Ds2Status::Rejected: return NAV_DIAG_REJECTED;
  }
  return NAV_DIAG_BAD_LENGTH;
}
}  // namespace

bool diagKlineService(Ds2Client &kline, NavBle &ble, bool linkOff, float rpm) {
  NavDiagRequest req;
  if (!ble.takeDiagRequest(req, diagViaKline)) return false;
  if (!diagRequestAllowed(req)) {
    Serial.printf("Diag: request %02X to %02X not allowed\n", req.request[0], req.address);
    ble.sendDiagReply(req.seq, NAV_DIAG_NOT_ALLOWED, nullptr, 0);
    return false;
  }
  if (linkOff) {
    ble.sendDiagReply(req.seq, NAV_DIAG_LINK_OFF, nullptr, 0);
    return false;
  }
  bool clears = diagRequestClears(req);
  if (clears && rpm > DIAG_CLEAR_MAX_RPM) {
    Serial.printf("Diag: not clearing %02X - engine running (%.0f rpm)\n", req.address, rpm);
    ble.sendDiagReply(req.seq, NAV_DIAG_ENGINE_RUNNING, nullptr, 0);
    return false;
  }
  uint8_t resp[255];
  uint8_t respLen = 0;
  Ds2Status status;
  bool ok = true;
  if (clears && req.protocol == NAV_DIAG_KWP) {
    // KWP2000 units (the DSC MK60) only clear their fault memory inside a diagnostic
    // session: INPA's FS_LOESCHEN sends StartDiagnosticSession 10 87 first, then 14 FF FF.
    static const uint8_t SESSION[] = {0x10, 0x87};
    ok = kline.kwpRequest(req.address, SESSION, sizeof(SESSION), resp, sizeof(resp), respLen, status);
    if (!ok) {
      Serial.printf("Diag: %02X diagnostic session -> %s%s\n", req.address, diagStatusText(status),
                    diagNrcText(status, resp, respLen));
    }
  }
  if (ok) {
    ok = req.protocol == NAV_DIAG_KWP
             ? kline.kwpRequest(req.address, req.request, req.length, resp, sizeof(resp), respLen, status)
             : kline.requestTo(req.address, req.request, req.length, resp, sizeof(resp), respLen, status);
  }
  uint8_t result = ok ? NAV_DIAG_OK : resultOf(status);
  bool withData = ok || status == Ds2Status::Rejected || status == Ds2Status::ChecksumError;
  if (clears || DIAG_KLINE_LOG) {
    Serial.printf("Diag: %02X %s -> %s%s (%u bytes)\n", req.address, diagWhat(req), diagStatusText(status),
                  diagNrcText(status, resp, respLen), withData ? respLen : 0);
  }
  ble.sendDiagReply(req.seq, result, withData ? resp : nullptr, withData ? respLen : 0);
  return true;
}

void diagIbusService(IBusClient &ibus, NavBle &ble, float rpm) {
  static bool active = false;
  static NavDiagRequest req;
  if (!active) {
    if (!ble.takeDiagRequest(req, diagViaIbus)) return;
    if (!diagRequestAllowed(req)) {
      Serial.printf("Diag: request %02X to %02X not allowed\n", req.request[0], req.address);
      ble.sendDiagReply(req.seq, NAV_DIAG_NOT_ALLOWED, nullptr, 0);
      return;
    }
    if (diagRequestClears(req) && rpm > DIAG_CLEAR_MAX_RPM) {
      ble.sendDiagReply(req.seq, NAV_DIAG_ENGINE_RUNNING, nullptr, 0);
      return;
    }
    if (!ibus.diagStart(req.address, req.request, req.length)) {
      ble.sendDiagReply(req.seq, NAV_DIAG_TIMEOUT, nullptr, 0);  // the car is asleep
      return;
    }
    active = true;
    return;
  }
  uint8_t resp[255];
  uint16_t len = 0;
  uint8_t r = ibus.diagPoll(resp, sizeof(resp), len);
  if (r == 0) return;
  active = false;
  uint8_t result = r == 2 ? NAV_DIAG_TIMEOUT : resp[2] == DME_STATUS_OK ? NAV_DIAG_OK : NAV_DIAG_REJECTED;
  bool clears = diagRequestClears(req);
  if (clears || DIAG_KLINE_LOG) {
    Serial.printf("Diag: %02X %s over the I-Bus -> %s (%u bytes)\n", req.address,
                  diagWhat(req),
                  r == 2 ? "no reply" : result == NAV_DIAG_OK ? "OK" : "rejected", len);
  }
  ble.sendDiagReply(req.seq, result, len > 0 ? resp : nullptr, len);
}
