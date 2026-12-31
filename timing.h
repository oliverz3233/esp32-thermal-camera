#pragma once
#include <Arduino.h>

// Define ENABLE_TIMING (0 or 1) BEFORE including this file.

#if ENABLE_TIMING

const uint32_t TARGET_FRAMES = 10;

struct Stats {
  uint32_t sensorFrames = 0, displayFrames = 0;
  uint64_t wait = 0, read = 0, calc = 0;   // added by the sensor task
  uint64_t map = 0, spi = 0;               // added by the display task
};
static Stats stats;
static portMUX_TYPE statsMux = portMUX_INITIALIZER_UNLOCKED;  // both cores use stats

struct ScopedTimer {
  uint64_t &total;
  uint32_t start;
  ScopedTimer(uint64_t &t) : total(t), start(micros()) {}
  ~ScopedTimer() {
    uint32_t elapsed = micros() - start;
    portENTER_CRITICAL(&statsMux);
    total += elapsed;
    portEXIT_CRITICAL(&statsMux);
  }
};
#define TIME_SCOPE(field) ScopedTimer scopedTimer(stats.field)

// Sensor task: call once per complete sensor frame
static void timingSensorFrameDone() {
  portENTER_CRITICAL(&statsMux);
  stats.sensorFrames++;
  portEXIT_CRITICAL(&statsMux);
}

// Display task: call once per frame drawn
static void timingDisplayFrameDone() {
  static bool started = false;
  static uint32_t startUs = 0;

  if (!started) {                  // skip the first frame, start measuring here
    started = true;
    portENTER_CRITICAL(&statsMux);
    stats = Stats();
    portEXIT_CRITICAL(&statsMux);
    startUs = micros();
    return;
  }

  if (++stats.displayFrames < TARGET_FRAMES) return;

  const uint32_t totalUs = micros() - startUs;
  portENTER_CRITICAL(&statsMux);
  const Stats s = stats;           // copy, since the sensor task is still running
  portEXIT_CRITICAL(&statsMux);

  const double sensorMs = (s.sensorFrames ? s.sensorFrames : 1) * 1000.0;
  const double displayMs = s.displayFrames * 1000.0;
  const double frameMs = totalUs / displayMs;

  Serial.println("\n=== Timing Summary (averages per frame) ===");
  Serial.printf("Sensor task (%lu frames)\n", (unsigned long)s.sensorFrames);
  Serial.printf("  Wait: %.1f ms\n", s.wait / sensorMs);
  Serial.printf("  Read: %.1f ms\n", s.read / sensorMs);
  Serial.printf("  Calc: %.1f ms\n", s.calc / sensorMs);
  Serial.printf("Display task (%lu frames)\n", (unsigned long)s.displayFrames);
  Serial.printf("  Map:  %.1f ms\n", s.map / displayMs);
  Serial.printf("  SPI:  %.1f ms\n", s.spi / displayMs);
  Serial.printf("Frame interval: %.1f ms (%.1f fps)\n", frameMs, 1000.0 / frameMs);

  while (true) delay(1000);        // report done, display stops here
}

#else

#define TIME_SCOPE(field)
static inline void timingSensorFrameDone() {}
static inline void timingDisplayFrameDone() {}

#endif