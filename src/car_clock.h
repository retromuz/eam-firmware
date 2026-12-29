// The board's own clock, set from the car. The ESP32-P4 has no battery-backed clock, so
// at power-on it does not know the time. The instrument cluster does: ibus_client.* asks
// it for the dashboard clock's time and date over the I-Bus, and this class sets the
// system clock from them (settimeofday()). From then on time() is the car's local time,
// which also gives files written to the SD card the right date.
//
// The cluster only reports hours and minutes. The seconds are lined up when the cluster's
// minute is seen to change (exact() turns true, within IBUS_CLOCK_SYNC_INTERVAL_MS);
// until then they start at zero. If the cluster clock is set to a different time, the
// next reading moves the board's clock with it.
//
// The time is kept as if it were UTC (no time zone is set), so time(), gmtime() and the
// file dates all show the car's local time as it is.
#pragma once

#include <Arduino.h>
#include <time.h>

#include "ibus_client.h"

class CarClock {
 public:
  // Call from loop(). Cheap when nothing new has arrived from the cluster. Once the phone
  // has set the clock (setFromPhone()), the cluster no longer moves it - it may be wrong
  // until main.cpp has corrected it - but still decides the 12-hour / date format.
  void update(const IkeClock &ike);

  // Sets the clock from the phone's local time (seconds since 1970 as if UTC, like
  // epochOf()); from then on the phone is the reference.
  void setFromPhone(int64_t epochSeconds);
  bool fromPhone() const { return _fromPhone; }

  // A calendar date and time as seconds since 1970, the way the board keeps it.
  static int64_t epochOf(int year, unsigned month, unsigned day, unsigned hour, unsigned minute,
                         unsigned second);

  // True once both the time and the date have been read from the cluster.
  bool valid() const { return _valid; }

  // True once the seconds have been lined up with a minute change on the cluster.
  bool exact() const { return _exact; }

  // Current car time. Returns false (and leaves `out` alone) until valid().
  bool now(struct tm &out) const;

  // The time as the cluster shows it: "17:49", or "5:49PM" for a 12-hour cluster.
  // Writes "" until valid().
  void formatClock(char *buf, size_t cap) const;

  // The date as the cluster writes it: "25.12.2026" (day first) or "12/25/2026" (US style).
  // Writes "" until valid().
  void formatDate(char *buf, size_t cap) const;

  // "2026-11-21 17:49:05" for the CSV log; "" until valid().
  void formatTimestamp(char *buf, size_t cap) const;

  // "2026-11-21_1749" for log file names; "" until valid().
  void formatFileStamp(char *buf, size_t cap) const;

 private:
  void set(int64_t epochSeconds);

  bool _valid = false;
  bool _fromPhone = false;
  bool _exact = false;
  bool _twelveHour = false;
  bool _monthFirst = false;
  uint32_t _timeSeq = 0;
  uint32_t _dateSeq = 0;
};
