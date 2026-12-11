// ============================================================================
// Another German Engineer — Embedded Firmware Architecture (Part 3 / Video #3)
// Version 0.4: Hardware GPIO Interrupts & Lock-Free SPSC Ring Buffer
// Thin entry point delegating directly to application lifecycle functions.
// Note: Layer 2 Drivers (drv_led, drv_ssd1306) are 100% unchanged from v0.2/v0.3.
// ============================================================================

#include "app_controller.h"

void setup() {
  AppInit();
}

void loop() {
  AppUpdate();
}
