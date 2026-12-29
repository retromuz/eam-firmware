// Sends log output that normally goes to UART0 (GPIO37/38, not connected on this board)
// to the USB serial console instead:
//   - ESP-IDF's ESP_LOGx() lines (SD/SPI drivers, ESP-Hosted, ...);
//   - the Arduino core's log_x() / ets_printf() output.
// Only error-level lines are compiled into the precompiled libraries. Safe to call more
// than once; the first call prints a note on the console.
#pragma once

void routeLogsToSerial();
