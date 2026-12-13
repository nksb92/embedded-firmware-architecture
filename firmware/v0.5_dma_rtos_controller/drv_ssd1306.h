#ifndef DRV_SSD1306_H
#define DRV_SSD1306_H

#include <stdint.h>
#include <stdbool.h>
#include "hal_interface.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// LAYER 2 (DRIVER): ASYNC DMA-BACKED SSD1306 OLED DRIVER (v0.5)
// Uses HalI2cIsBusy() + HalI2cWriteAsync() for microsecond CPU offload.
// Intentionally retains dynamic heap String UI formatting (Part 5 cliffhanger
// seed -> eliminated in v0.6_static_memory).
// ============================================================================

void DrvSsd1306Init(void);
void DrvSsd1306Render(uint8_t screen_mode, bool is_output_on, int16_t brightness, bool is_locked);

#ifdef __cplusplus
}
#endif

#endif // DRV_SSD1306_H
