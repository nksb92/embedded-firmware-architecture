#ifndef HAL_INTERFACE_H
#define HAL_INTERFACE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// LAYER 3 CONTRACT: HARDWARE ABSTRACTION LAYER (HAL)
// Extended in v0.5 with non-blocking async I2C DMA primitives:
//   - HalI2cWriteAsync()
//   - HalI2cIsBusy()
// Application and Driver layers stay 100% blind to DMA channels & PIO registers.
// ============================================================================

typedef enum {
  kHalPinEncA = 0,
  kHalPinEncB,
  kHalPinEncSw,
  kHalPinFaultBtn,
  kHalPinDbgDisplay,
  kHalPinDbgLed,
  kHalPinDbgInput
} HalGpioPin;

typedef enum {
  kHalGpioLow  = 0,
  kHalGpioHigh = 1
} HalGpioLevel;

typedef enum {
  kHalIrqFalling = 0,
  kHalIrqRising,
  kHalIrqBoth
} HalGpioIrqEdge;

typedef void (*HalGpioIrqCallback)(void);

void HalInit(void);

HalGpioLevel HalGpioGet(HalGpioPin pin);
void HalGpioSet(HalGpioPin pin, HalGpioLevel level);
void HalGpioIrqAttach(HalGpioPin pin, HalGpioIrqEdge edge, HalGpioIrqCallback cb);

// Blocking I2C write (used during one-time peripheral initialization)
bool HalI2cWrite(uint8_t addr_7bit, const uint8_t *data, size_t len);

// Non-blocking DMA-backed I2C write (returns false immediately if bus is busy)
bool HalI2cWriteAsync(uint8_t addr_7bit, const uint8_t *data, size_t len);
bool HalI2cIsBusy(void);

// Hardware PIO-backed WS2812B output (zero IRQ masking, ~3 us CPU load for 8 LEDs)
void HalWs2812Write(const uint8_t *grb_data, size_t num_pixels);

uint32_t HalTimeMsGet(void);
void HalDelayMs(uint32_t ms);

static inline void HalMemoryBarrier(void) {
#if defined(__arm__) || defined(__thumb__)
  __asm__ volatile ("dmb" ::: "memory");
#elif defined(__riscv)
  __asm__ volatile ("fence rw, rw" ::: "memory");
#else
  __sync_synchronize();
#endif
}

#ifdef __cplusplus
}
#endif

#endif // HAL_INTERFACE_H
