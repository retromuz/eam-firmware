#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <algorithm>
using std::min; using std::max;
#define PROGMEM
#define PGM_P const char *
#define pgm_read_byte(a) (*(const uint8_t *)(a))
#define pgm_read_word(a) (*(const uint16_t *)(a))
#define pgm_read_dword(a) (*(const uint32_t *)(a))
#define pgm_read_pointer(a) (*(void * const *)(a))
#ifndef PI
#define PI 3.1415926535897932384626433832795
#endif
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define INPUT_PULLUP 2
#define DEC 10
#define HEX 16
#define SERIAL_8E1 0x800001e
#define SERIAL_8N1 0x800001c
typedef bool boolean;
typedef uint8_t byte;
extern uint32_t g_fakeMillis;
inline uint32_t millis() { return g_fakeMillis; }
inline uint32_t micros() { return g_fakeMillis * 1000; }
inline void delay(uint32_t) {}
inline void yield() {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return 0; }
inline void ledcWrite(int, uint32_t) {}
inline bool ledcAttach(int, uint32_t, uint8_t) { return true; }
#include "Print.h"
class HardwareSerial : public Print {
 public:
  HardwareSerial(int = 0) {}
  size_t write(uint8_t c) override { return 1; }
  void begin(unsigned long, uint32_t = 0, int = -1, int = -1) {}
  int available() { return 0; }
  int read() { return -1; }
};
extern HardwareSerial Serial;
