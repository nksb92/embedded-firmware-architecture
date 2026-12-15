#ifndef APP_CONTROLLER_H
#define APP_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// LAYER 1: APPLICATION CONTROLLER (v0.6 Static RAM + Stack Watermarks + WDT)
// - AppInit() initializes HAL, Drivers, FSM, static FreeRTOS kernel objects,
//   GPIO IRQs, logs watchdog recovery status, and arms the hardware watchdog.
// - AppSupervisorTick() runs periodically from loop() to audit cooperative
//   task heartbeats before refreshing the watchdog and to print telemetry.
// ============================================================================

void AppInit(void);
void AppSupervisorTick(void);

#ifdef __cplusplus
}
#endif

#endif // APP_CONTROLLER_H
