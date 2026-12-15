#ifndef HAL_INTERFACE_H
#define HAL_INTERFACE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// LAYER 3 CONTRACT: HARDWARE ABSTRACTION LAYER (HAL) — v0.6
// Extended in v0.6 with hardware watchdog and diagnostic telemetry primitives:
//   - HalWatchdogInit()
//   - HalWatchdogRefresh()
//   - HalWatchdogCausedReboot()
//   - HalLogPrint() / HalLogReadChar()
//   - HalHeapFreeBytesGet()
// Application and Driver layers remain 100% MCU-agnostic.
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

// Hardware Watchdog Timer fail-safe recovery
void HalWatchdogInit(uint32_t timeout_ms);
void HalWatchdogRefresh(void);
bool HalWatchdogCausedReboot(void);

// Serial telemetry & bench fault-injection helpers (zero dynamic allocation)
void HalLogPrint(const char *msg);
bool HalLogReadChar(char *out_ch);
size_t HalHeapFreeBytesGet(void);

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
