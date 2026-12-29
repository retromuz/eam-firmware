#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
class __FlashStringHelper;
class String {
 public:
  String(const char *s = "") : _s(s) {}
  const char *c_str() const { return _s; }
  size_t length() const { return strlen(_s); }
 private:
  const char *_s;
};
class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t) = 0;
  virtual size_t write(const uint8_t *buf, size_t n) { size_t r = 0; while (n--) r += write(*buf++); return r; }
  size_t write(const char *s) { return write((const uint8_t *)s, strlen(s)); }
  size_t print(const char *s) { return write(s); }
  size_t print(const String &s) { return write(s.c_str()); }
  size_t print(const __FlashStringHelper *s) { return write((const char *)s); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(int v, int = 10) { char b[16]; snprintf(b, 16, "%d", v); return write(b); }
  size_t print(unsigned v, int = 10) { char b[16]; snprintf(b, 16, "%u", v); return write(b); }
  size_t print(long v, int = 10) { char b[24]; snprintf(b, 24, "%ld", v); return write(b); }
  size_t print(unsigned long v, int = 10) { char b[24]; snprintf(b, 24, "%lu", v); return write(b); }
  size_t print(double v, int d = 2) { char b[32]; snprintf(b, 32, "%.*f", d, v); return write(b); }
  size_t println(const char *s = "") { return write(s) + write("\r\n"); }
  size_t printf(const char *fmt, ...) { char b[256]; va_list a; va_start(a, fmt); vsnprintf(b, 256, fmt, a); va_end(a); return write(b); }
};
