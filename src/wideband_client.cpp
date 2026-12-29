#include "wideband_client.h"

#include "board_config.h"

bool WidebandClient::begin(uint8_t controllerId, int txPin, int rxPin, int stbPin,
                           uint32_t bitrate, bool listenOnly) {
  return _port.begin(controllerId, txPin, rxPin, stbPin, bitrate, listenOnly, "Wideband");
}

void WidebandClient::poll() {
  twai_message_t message;
  while (_port.receive(message)) handleMessage(message);
}

void WidebandClient::handleMessage(const twai_message_t &message) {
  _lastFrameMs = millis();

  if (CAN_SNIFF_LOG_ENABLED) _port.logForSniffing(message);

  if (message.identifier != WIDEBAND_LAMBDA_ID || message.rtr) return;
  if (message.data_length_code <= WIDEBAND_STATUS_BYTE_OFFSET) return;  // short/malformed

  uint32_t rawLambda = (static_cast<uint32_t>(message.data[WIDEBAND_LAMBDA_BYTE_OFFSET]) << 8) |
                       message.data[WIDEBAND_LAMBDA_BYTE_OFFSET + 1];
  uint8_t status = message.data[WIDEBAND_STATUS_BYTE_OFFSET];

  _lambda.lambda = static_cast<float>(rawLambda) * WIDEBAND_LAMBDA_SCALE + WIDEBAND_LAMBDA_OFFSET;
  _lambda.sensorTempC =
      static_cast<float>(message.data[WIDEBAND_TEMP_BYTE_OFFSET]) * WIDEBAND_TEMP_SCALE;
  _lambda.status = status;
  // Only trust the Lambda reading once the Spartan 3 itself reports normal operation.
  _lambda.valid = (status == WIDEBAND_STATUS_VALID);
  _lambda.updateMs = millis();
}
