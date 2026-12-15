// ============================================================================
// Another German Engineer — Embedded Firmware Architecture (Part 4 / Video #4)
// Version 0.5 (Canonical): RP2040 DMA + PIO Offload + FreeRTOS Preemptive Tasks
//
// Architecture:
//   - Layer 3 HAL: RP2040 I2C0 DMA (DREQ_I2C0_TX) + WS2812B PIO (8-word TX FIFO)
//   - Layer 2 Drivers: Async DMA SSD1306 (with dynamic String UI formatting that
//     seeds the Part 5 heap-fragmentation cliffhanger) + PIO-backed LED driver
//   - Layer 1 App: 3 priority-isolated FreeRTOS tasks pinned to Core 0
//       * TaskInputFsm (Prio 3, High):   Woken by GPIO ISR notification
//       * TaskLedAnim  (Prio 2, Med-Hi): Exact 50 Hz (20 ms) vTaskDelayUntil
//       * TaskDisplay  (Prio 1, Low):    Async DMA OLED refresh
//     Synchronized via a priority-inheriting FreeRTOS mutex.
//
// Build Settings (Arduino IDE):
//   Board:            Raspberry Pi Pico
  // Operating System: FreeRTOS SMP   <-- REQUIRED!
// ============================================================================

#ifndef __FREERTOS
#error "v0.5_dma_rtos_controller requires FreeRTOS: in Arduino IDE select Tools -> Operating System -> FreeRTOS SMP"
#endif

#include <FreeRTOS.h>
#include <task.h>
#include "app_controller.h"

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 1500u) {
    delay(10);
  }
  Serial.println("[BOOT] v0.5 DMA+RTOS Controller (dynamic heap demo)");
  AppInit();
}

void loop() {
  // All work runs inside the 3 priority-isolated FreeRTOS tasks started by AppInit().
  vTaskDelay(pdMS_TO_TICKS(1000));
}
