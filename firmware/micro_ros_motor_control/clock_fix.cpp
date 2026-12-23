// Clock fix for micro-ROS on Arduino-ESP32 core 3.x - do not remove this file.
// The precompiled micro-ROS library was built with a 32-bit time_t, but core 3.x uses 64-bit.
// Its clock then only advances in 1 s steps, so every short timeout can block for up to 1 s.
// These four functions replace the library's own versions.
#include <stdint.h>
#include "esp_timer.h"

extern "C" {
int64_t uxr_millis(void) { return esp_timer_get_time() / 1000; }
int64_t uxr_nanos(void)  { return esp_timer_get_time() * 1000; }
int rcutils_system_time_now(int64_t *now) { *now = esp_timer_get_time() * 1000; return 0; }
int rcutils_steady_time_now(int64_t *now) { *now = esp_timer_get_time() * 1000; return 0; }
}
