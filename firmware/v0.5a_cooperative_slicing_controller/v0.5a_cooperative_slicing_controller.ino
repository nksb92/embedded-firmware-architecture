// ============================================================================
// Another German Engineer — Embedded Firmware Architecture (Part 4 / Video #4)
// Version 0.5a (Act 1 Variant): Cooperative 8-Page Time Slicing
// Eliminates HalDelayMs(20) and slices the 1024-byte SSD1306 framebuffer into
// eight 128-byte horizontal pages (~12.5 ms at 100 kHz / ~3 ms at 400 kHz) so
// the 50 Hz (20 ms) WS2812B LED animation slots cleanly between display slices.
// Build Settings (Arduino IDE): Tools -> Operating System -> None
// ============================================================================

#include "app_controller.h"

void setup() {
  AppInit();
}

void loop() {
  AppUpdate();
}
