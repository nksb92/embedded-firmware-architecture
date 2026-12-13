// ============================================================================
// Another German Engineer — Embedded Firmware Architecture (Part 4 / Video #4)
// Version 0.5b (Act 2 Variant): Bare-Metal RP2040 I2C DMA + WS2812B PIO Offload
// Offloads the 1024-byte OLED I2C transfer to an RP2040 DMA channel (DREQ_I2C0_TX)
// and offloads 800 kHz WS2812B timing to an RP2040 PIO state machine with an
// 8-word joined TX FIFO (zero disabled interrupts, microsecond CPU pulses).
// Build Settings (Arduino IDE): Tools -> Operating System -> None
// ============================================================================

#include "app_controller.h"

void setup() {
  AppInit();
}

void loop() {
  AppUpdate();
}
