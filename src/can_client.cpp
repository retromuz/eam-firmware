#include "can_client.h"

#include "board_config.h"

bool CanClient::begin(uint8_t controllerId, int txPin, int rxPin, int stbPin, uint32_t bitrate) {
  return _port.begin(controllerId, txPin, rxPin, stbPin, bitrate, /*listenOnly=*/true, "CAN");
}

void CanClient::poll() {
  twai_message_t message;
  while (_port.receive(message)) handleMessage(message);
}

void CanClient::handleMessage(const twai_message_t &message) {
  _lastFrameMs = millis();

  if (CAN_SNIFF_LOG_ENABLED) _port.logForSniffing(message);

  if (message.identifier == CAN_DME1_ID && !message.rtr && message.data_length_code >= 4) {
    uint16_t raw = static_cast<uint16_t>(message.data[2] | (message.data[3] << 8));
    _engine.rpm = static_cast<float>(raw) / 6.4f;
    _engine.rpmValid = true;
    _engine.rpmUpdateMs = millis();
  }
  if (message.identifier == CAN_DME2_ID && !message.rtr && message.data_length_code >= 6) {
    _engine.coolantC = message.data[1] * 0.75f - 48.0f;
    _engine.pedalPercent = message.data[5] * (100.0f / 254.0f);
    _engine.dme2Valid = true;
    _engine.dme2UpdateMs = millis();
  }
  if (message.identifier == CAN_DME4_ID && !message.rtr && message.data_length_code >= 5) {
    _engine.oilC = static_cast<float>(message.data[4]) - 48.0f;
    _engine.oilValid = true;
    _engine.oilUpdateMs = millis();
  }

  if (CAN_TORQUE_ID != 0 && message.identifier == CAN_TORQUE_ID && !message.rtr) {
    uint8_t pos = CAN_TORQUE_BYTE_OFFSET;
    uint8_t width = CAN_TORQUE_IS_16BIT ? 2 : 1;
    if (pos + width <= message.data_length_code) {
      uint32_t raw = message.data[pos];
      if (CAN_TORQUE_IS_16BIT) raw = (raw << 8) | message.data[pos + 1];
      _torque.torqueNm = static_cast<float>(raw) * CAN_TORQUE_SCALE + CAN_TORQUE_OFFSET;
      _torque.valid = true;
      _torque.updateMs = millis();
    }
  }
}
