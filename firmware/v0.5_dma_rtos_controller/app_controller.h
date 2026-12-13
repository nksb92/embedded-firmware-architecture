#ifndef APP_CONTROLLER_H
#define APP_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// LAYER 1: APPLICATION CONTROLLER (v0.5 FreeRTOS + DMA + PIO)
// AppInit() initializes HAL, Drivers, FSM, priority-inheriting state mutex,
// GPIO IRQs, and launches 3 priority-isolated FreeRTOS tasks on Core 0.
// ============================================================================

void AppInit(void);

#ifdef __cplusplus
}
#endif

#endif // APP_CONTROLLER_H
