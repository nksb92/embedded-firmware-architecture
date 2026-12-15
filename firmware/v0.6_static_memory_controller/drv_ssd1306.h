#ifndef DRV_SSD1306_H
#define DRV_SSD1306_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "hal_interface.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// LAYER 2 (DRIVER): ZERO-HEAP ASYNC DMA SSD1306 OLED DRIVER (v0.6)
// - Eliminates all runtime Arduino String concatenation and pvPortMalloc().
// - Formats text into bounded stack char buffers via snprintf().
// - Records UI state/brightness changes into a fixed-capacity static ring
//   buffer in .bss (constant RAM usage forever).
// ============================================================================

void DrvSsd1306Init(void);
void DrvSsd1306Render(uint8_t screen_mode, bool is_output_on, int16_t brightness, bool is_locked);
uint32_t DrvSsd1306AuditCountGet(void);

#ifdef __cplusplus
}
#endif

#endif // DRV_SSD1306_H
