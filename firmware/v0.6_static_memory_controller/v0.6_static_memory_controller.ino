// ============================================================================
// Another German Engineer — Embedded Firmware Architecture (Part 5 / Video #5)
// Version 0.6: Deterministic Static RAM, Stack Watermarks & Hardware Watchdog
//
// Architecture:
//   - Layer 3 HAL: RP2040 I2C0 DMA + WS2812B PIO + Hardware Watchdog (2 s)
//   - Layer 2 Drivers: Zero-heap SSD1306 (snprintf + static audit ring buffer)
//                      + PIO-backed WS2812B LED driver
//   - Layer 1 App: 3 statically allocated FreeRTOS tasks in .bss pinned to Core 0
//       * TaskInputFsm (Prio 3, High):   256 words (1 KB), ISR-notified
//       * TaskLedAnim  (Prio 2, Med-Hi): 256 words (1 KB), exact 50 Hz cadence
//       * TaskDisplay  (Prio 1, Low):    512 words (2 KB), async DMA OLED
//     Synchronized via a static priority-inheriting mutex, audited by a
//     cooperative 3-task heartbeat supervisor in loop().
//
// Bench Demo Controls (Serial Monitor @ 115200 baud):
//   - Rapidly spin encoder / toggle modes: 0 post-boot heap allocations
//   - Send 'd' to inject a simulated TaskLedAnim deadlock -> ~2 s WDT reboot
//
// Build Settings (Arduino IDE):
//   Board:            Raspberry Pi Pico
//   Operating System: FreeRTOS SMP   <-- REQUIRED!
// ============================================================================

#ifndef __FREERTOS
#error "v0.6_static_memory_controller requires FreeRTOS: in Arduino IDE select Tools -> Operating System -> FreeRTOS SMP"
#endif

#include <FreeRTOS.h>
#include <task.h>
#include "app_controller.h"

void setup() {
  AppInit();
}

void loop() {
  // Audits cooperative task heartbeats before refreshing the hardware watchdog
  // and prints periodic stack watermark + heap telemetry over Serial.
  AppSupervisorTick();
  vTaskDelay(pdMS_TO_TICKS(250));
}
