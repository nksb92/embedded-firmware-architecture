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
// Hardware-independent interface for GPIO, GPIO Interrupts, I2C,
// Addressable LEDs, Time, and Memory Barriers.
// Application and Driver layers include ONLY this header, never chip headers!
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

bool HalI2cWrite(uint8_t addr_7bit, const uint8_t *data, size_t len);

void HalWs2812Write(const uint8_t *grb_data, size_t num_pixels);

uint32_t HalTimeMsGet(void);
void HalDelayMs(uint32_t ms);

// Hardware data memory barrier (emits ARM __dmb() on Cortex-M, FENCE on RISC-V).
// Ensures all prior memory accesses complete before any subsequent memory access,
// protecting lock-free SPSC ring buffers across both ISR preemption and dual cores.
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
