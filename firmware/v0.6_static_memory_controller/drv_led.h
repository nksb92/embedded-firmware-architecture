#ifndef DRV_LED_H
#define DRV_LED_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DRV_LED_NUM_PIXELS 8

void DrvLedInit(void);
void DrvLedBrightnessSet(int16_t percent);
int16_t DrvLedBrightnessGet(void);
void DrvLedFrameRender(bool is_output_on);

#ifdef __cplusplus
}
#endif

#endif // DRV_LED_H
