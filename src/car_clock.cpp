#include "car_clock.h"

#include <stdio.h>
#include <sys/time.h>

namespace {
// Days from 1970-01-01 to the given date (proleptic Gregorian calendar), without going
// through mktime() and the time zone settings.
int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = static_cast<unsigned>(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return static_cast<int64_t>(era) * 146097 + static_cast<int64_t>(doe) - 719468;
}

constexpr int64_t SECONDS_PER_DAY = 86400;
}  // namespace

void CarClock::set(int64_t epochSeconds) {
  struct timeval tv;
  tv.tv_sec = static_cast<time_t>(epochSeconds);
  tv.tv_usec = 0;
  settimeofday(&tv, nullptr);
}

int64_t CarClock::epochOf(int year, unsigned month, unsigned day, unsigned hour, unsigned minute,
                          unsigned second) {
  return daysFromCivil(year, month, day) * SECONDS_PER_DAY + hour * 3600 + minute * 60 + second;
}

void CarClock::setFromPhone(int64_t epochSeconds) {
  int64_t sys = static_cast<int64_t>(time(nullptr));
  bool jump = !_valid || sys < epochSeconds - 2 || sys > epochSeconds + 2;
  if (jump) set(epochSeconds);
  if (!_fromPhone || jump) {
    struct tm t;
    time_t tt = static_cast<time_t>(epochSeconds);
    gmtime_r(&tt, &t);
    Serial.printf("Clock: set from the phone to %04d-%02d-%02d %02d:%02d:%02d.\n", t.tm_year + 1900,
                  t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec);
  }
  _valid = true;
  _exact = true;
  _fromPhone = true;
}

void CarClock::update(const IkeClock &ike) {
  bool newTime = ike.timeSeq != _timeSeq;
  bool newDate = ike.dateSeq != _dateSeq;
  if (!newTime && !newDate) return;
  _timeSeq = ike.timeSeq;
  _dateSeq = ike.dateSeq;
  if (ike.timeValid) _twelveHour = ike.twelveHour;
  if (ike.dateValid) _monthFirst = ike.monthFirst;
  if (_fromPhone) return;  // the phone's time stands; the cluster gets corrected instead
  if (!ike.timeValid || !ike.dateValid) return;
  int64_t carMinute = daysFromCivil(ike.year, ike.month, ike.day) * SECONDS_PER_DAY +
                      ike.hour * 3600 + ike.minute * 60;
  int64_t sinceMessage = (millis() - ike.timeUpdateMs) / 1000;
  int64_t sys = static_cast<int64_t>(time(nullptr));

  // Just after midnight the time can arrive before the new date. If the board's clock has
  // already moved on to the next day, the date is stale: count it as the next day.
  if (_valid && sys >= carMinute + SECONDS_PER_DAY - 5 && sys < carMinute + SECONDS_PER_DAY + 65) {
    carMinute += SECONDS_PER_DAY;
  }

  if (newTime && ike.minuteStarted) {
    // The cluster's minute has just changed: this pins down the seconds.
    set(carMinute + sinceMessage);
    if (!_exact) Serial.println("Clock: seconds lined up with the car's clock.");
    _valid = true;
    _exact = true;
    return;
  }

  bool fits = sys >= carMinute - 5 && sys < carMinute + 65;
  if (_valid && fits) return;

  // First reading, or the cluster clock has been set to something else.
  set(carMinute + sinceMessage);
  Serial.printf("Clock: set from the car to %04u-%02u-%02u %02u:%02u.\n", ike.year, ike.month,
                ike.day, ike.hour, ike.minute);
  _valid = true;
  _exact = false;
}

bool CarClock::now(struct tm &out) const {
  if (!_valid) return false;
  time_t t = time(nullptr);
  gmtime_r(&t, &out);
  return true;
}

void CarClock::formatClock(char *buf, size_t cap) const {
  struct tm t;
  if (!now(t)) {
    snprintf(buf, cap, "%s", "");
    return;
  }
  if (_twelveHour) {
    int h = t.tm_hour % 12;
    if (h == 0) h = 12;
    snprintf(buf, cap, "%d:%02d%s", h, t.tm_min, t.tm_hour < 12 ? "AM" : "PM");
  } else {
    snprintf(buf, cap, "%02d:%02d", t.tm_hour, t.tm_min);
  }
}

void CarClock::formatDate(char *buf, size_t cap) const {
  struct tm t;
  if (!now(t)) {
    snprintf(buf, cap, "%s", "");
    return;
  }
  if (_monthFirst) {
    snprintf(buf, cap, "%02d/%02d/%04d", t.tm_mon + 1, t.tm_mday, t.tm_year + 1900);
  } else {
    snprintf(buf, cap, "%02d.%02d.%04d", t.tm_mday, t.tm_mon + 1, t.tm_year + 1900);
  }
}

void CarClock::formatTimestamp(char *buf, size_t cap) const {
  struct tm t;
  if (!now(t)) {
    snprintf(buf, cap, "%s", "");
    return;
  }
  snprintf(buf, cap, "%04d-%02d-%02d %02d:%02d:%02d", t.tm_year + 1900, t.tm_mon + 1, t.tm_mday,
           t.tm_hour, t.tm_min, t.tm_sec);
}

void CarClock::formatFileStamp(char *buf, size_t cap) const {
  struct tm t;
  if (!now(t)) {
    snprintf(buf, cap, "%s", "");
    return;
  }
  snprintf(buf, cap, "%04d-%02d-%02d_%02d%02d", t.tm_year + 1900, t.tm_mon + 1, t.tm_mday,
           t.tm_hour, t.tm_min);
}
