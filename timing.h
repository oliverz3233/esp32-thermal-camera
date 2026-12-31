#pragma once
#include <Arduino.h>

#if ENABLE_TIMING

const int TARGET_PAIRS = 10;

struct Stats {
  uint32_t count = 0;
  uint64_t wait = 0, read = 0, calc = 0, map = 0, spi = 0, pair = 0;
};
static Stats stats;

struct ScopedTimer {
  uint64_t &total;
  uint32_t start;
  ScopedTimer(uint64_t &t) : total(t), start(micros()) {}
  ~ScopedTimer() { total += micros() - start; }
};
#define TIME_SCOPE(field) ScopedTimer scopedTimer(stats.field)

static void timingFrameDone() {
  if (++stats.count < TARGET_PAIRS) return;

  const double d = stats.count * 1000.0;   // average, in ms
  Serial.printf("Pairs: %lu\n", (unsigned long)stats.count);
  Serial.printf("Wait:  %.1f ms\n", stats.wait / d);
  Serial.printf("Read:  %.1f ms\n", stats.read / d);
  Serial.printf("Calc:  %.1f ms\n", stats.calc / d);
  Serial.printf("Map:   %.1f ms\n", stats.map / d);
  Serial.printf("SPI:   %.1f ms\n", stats.spi / d);
  Serial.printf("Total: %.1f ms\n", stats.pair / d);

  while (true) delay(1000);                // test finished, stop here
}

#else

#define TIME_SCOPE(field)
static inline void timingFrameDone() {}    // normal build runs forever

#endif