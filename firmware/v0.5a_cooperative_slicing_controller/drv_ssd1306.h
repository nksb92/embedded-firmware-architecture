#ifndef DRV_SSD1306_H
#define DRV_SSD1306_H

#include <stdint.h>
#include <stdbool.h>
#include "hal_interface.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// LAYER 2 (DRIVER): HARDWARE-AGNOSTIC SSD1306 OLED DRIVER
// Act 1 Cooperative 8-Page Slicing: each call to DrvSsd1306Render() transmits
// exactly ONE 128-byte horizontal page (~12.5 ms @ 100 kHz / ~3 ms @ 400 kHz)
// instead of blocking for the entire 1024-byte framebuffer.
// ============================================================================

void DrvSsd1306Init(void);
void DrvSsd1306Render(uint8_t screen_mode, bool is_output_on, int16_t brightness, bool is_locked);

#ifdef __cplusplus
}
#endif

#endif // DRV_SSD1306_H
