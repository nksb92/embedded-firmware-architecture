#include "app_controller.h"
#include "drv_led.h"
#include "drv_ssd1306.h"
#include "hal_interface.h"

#include <stdio.h>
#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>

#if (configSUPPORT_STATIC_ALLOCATION != 1)
#error "v0.6_static_memory_controller requires configSUPPORT_STATIC_ALLOCATION == 1"
#endif

// ============================================================================
// LAYER 1: APPLICATION CONTROLLER — STATIC RAM + WATERMARKS + WATCHDOG (v0.6)
// - Preserves the v0.4 FSM and lock-free SPSC ring buffer untouched.
// - Eliminates all runtime FreeRTOS heap calls by declaring task control blocks,
//   right-sized task stacks, and the priority-inheriting mutex statically in .bss.
// - Probes per-task stack high-water marks via uxTaskGetStackHighWaterMark().
// - Refreshes the RP2040 hardware watchdog cooperatively via a 3-task heartbeat
//   bitmask audited in AppSupervisorTick() (called from loop()).
// ============================================================================

#define APP_EVENT_QUEUE_CAPACITY 16u
#define APP_EVENT_QUEUE_MASK     (APP_EVENT_QUEUE_CAPACITY - 1u)
#define APP_LOCK_HOLD_MS         1000u
#define APP_BTN_DEBOUNCE_MS      30u
#define APP_ENC_STEPS_PER_DETENT 4
#define APP_LED_PERIOD_MS        20u // 50 Hz LED animation cadence

#define TASK_PRIO_INPUT_FSM      3
#define TASK_PRIO_LED_ANIM       2
#define TASK_PRIO_DISPLAY        1

// Right-sized static stacks (words; 1 word = 4 bytes on ARM Cortex-M0+)
// Measured via uxTaskGetStackHighWaterMark() under worst-case stress:
//   - InputFSM & Led50Hz are lightweight -> 256 words (1,024 B) each
//   - OledDma runs snprintf() + GFX canvas rendering -> 512 words (2,048 B)
#define TASK_STACK_INPUT_WORDS   256u
#define TASK_STACK_LED_WORDS     256u
#define TASK_STACK_DISPLAY_WORDS 512u

#define CORE0_AFFINITY_MASK      (1u << 0)

// Cooperative hardware watchdog heartbeat bitmask
#define WDT_TIMEOUT_MS           2000u
#define WDT_BIT_INPUT_FSM        (1u << 0)
#define WDT_BIT_LED_ANIM         (1u << 1)
#define WDT_BIT_DISPLAY          (1u << 2)
#define WDT_BIT_ALL_TASKS        (WDT_BIT_INPUT_FSM | WDT_BIT_LED_ANIM | WDT_BIT_DISPLAY)

#define TELEMETRY_PERIOD_MS      2000u

_Static_assert((APP_EVENT_QUEUE_CAPACITY & (APP_EVENT_QUEUE_CAPACITY - 1u)) == 0u,
               "APP_EVENT_QUEUE_CAPACITY must be a power of two");

typedef enum {
  kAppStateRunning = 0,
  kAppStateEditing,
  kAppStateLocked,
  kAppStateFault
} AppState;

typedef enum {
  kEvtEncCw = 0,
  kEvtEncCcw,
  kEvtEncSwPressed,
  kEvtEncSwReleased,
  kEvtEncShortPress,
  kEvtLockToggle,
  kEvtFaultToggle
} AppEvent;

// ----------------------------------------------------------------------------
// LOCK-FREE SPSC RING BUFFER (UNCHANGED FROM v0.4)
// ----------------------------------------------------------------------------
typedef struct {
  AppEvent         buffer[APP_EVENT_QUEUE_CAPACITY];
  volatile uint8_t head;
  volatile uint8_t tail;
} AppEventQueue;

static AppEventQueue event_queue;

static void EventQueueInit(void) {
  event_queue.head = 0u;
  event_queue.tail = 0u;
}

static bool EventQueuePush(AppEvent evt) {
  uint8_t tail = event_queue.tail;
  uint8_t next = (uint8_t)((tail + 1u) & APP_EVENT_QUEUE_MASK);
  if (next == event_queue.head) {
    return false;
  }
  event_queue.buffer[tail] = evt;
  HalMemoryBarrier();
  event_queue.tail = next;
  return true;
}

static bool EventQueuePop(AppEvent *evt) {
  uint8_t head = event_queue.head;
  if (head == event_queue.tail) {
    return false;
  }
  HalMemoryBarrier();
  *evt = event_queue.buffer[head];
  HalMemoryBarrier();
  event_queue.head = (uint8_t)((head + 1u) & APP_EVENT_QUEUE_MASK);
  return true;
}

// ----------------------------------------------------------------------------
// STATIC FREERTOS KERNEL STORAGE (.bss — ZERO DYNAMIC RTOS ALLOCATION)
// ----------------------------------------------------------------------------
static StaticTask_t      s_input_tcb;
static StaticTask_t      s_led_tcb;
static StaticTask_t      s_display_tcb;

static StackType_t       s_input_stack[TASK_STACK_INPUT_WORDS];
static StackType_t       s_led_stack[TASK_STACK_LED_WORDS];
static StackType_t       s_display_stack[TASK_STACK_DISPLAY_WORDS];

static StaticSemaphore_t s_state_mutex_buf;

static TaskHandle_t      s_input_task_handle   = NULL;
static TaskHandle_t      s_led_task_handle     = NULL;
static TaskHandle_t      s_display_task_handle = NULL;
static SemaphoreHandle_t s_state_mutex         = NULL;

// ----------------------------------------------------------------------------
// WATCHDOG SUPERVISOR & BENCH TELEMETRY STATE
// ----------------------------------------------------------------------------
static volatile uint32_t s_wdt_heartbeat_mask  = 0u;
static volatile bool     s_simulate_deadlock   = false;
static size_t            s_boot_free_heap      = 0u;
static uint32_t          s_last_telemetry_ms   = 0u;

static void WatchdogTaskCheckIn(uint32_t task_bit) {
  taskENTER_CRITICAL();
  s_wdt_heartbeat_mask |= task_bit;
  taskEXIT_CRITICAL();
}

// ----------------------------------------------------------------------------
// ISR-OWNED INPUT CONTEXT
// ----------------------------------------------------------------------------
typedef struct {
  uint8_t      enc_quad_state;
  int8_t       enc_quad_accum;
  uint32_t     last_sw_ms;
  uint32_t     last_fault_ms;
  HalGpioLevel last_sw_level;
} IsrInputContext;

static IsrInputContext isr_ctx;

static const int8_t kQuadLut[16] = {
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};

// ----------------------------------------------------------------------------
// APPLICATION STATE CONTEXT (GUARDED BY PRIORITY-INHERITING s_state_mutex)
// ----------------------------------------------------------------------------
typedef struct {
  AppState current_state;
  uint8_t  screen_mode;
  bool     sw_is_pressed;
  uint32_t sw_press_start_ms;
  bool     sw_long_press_handled;
} AppContext;

static AppContext app_ctx;

// ----------------------------------------------------------------------------
// HARDWARE GPIO INTERRUPT HANDLERS (PUSH TO RING BUFFER + WAKE INPUT TASK)
// ----------------------------------------------------------------------------
static void NotifyInputTaskFromIsr(void) {
  if (s_input_task_handle != NULL) {
    BaseType_t higher_prio_woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_input_task_handle, &higher_prio_woken);
    portYIELD_FROM_ISR(higher_prio_woken);
  }
}

static uint8_t ReadEncQuadState(void) {
  uint8_t a = (HalGpioGet(kHalPinEncA) == kHalGpioHigh) ? 1u : 0u;
  uint8_t b = (HalGpioGet(kHalPinEncB) == kHalGpioHigh) ? 1u : 0u;
  return (uint8_t)((a << 1u) | b);
}

static void OnEncQuadIsr(void) {
  uint8_t curr_state = ReadEncQuadState();
  uint8_t idx = (uint8_t)((isr_ctx.enc_quad_state << 2u) | curr_state);
  isr_ctx.enc_quad_state = curr_state;

  int8_t delta = kQuadLut[idx];
  if (delta == 0) {
    return;
  }

  isr_ctx.enc_quad_accum = (int8_t)(isr_ctx.enc_quad_accum + delta);
  if (isr_ctx.enc_quad_accum >= APP_ENC_STEPS_PER_DETENT) {
    isr_ctx.enc_quad_accum = 0;
    if (EventQueuePush(kEvtEncCw)) {
      NotifyInputTaskFromIsr();
    }
  } else if (isr_ctx.enc_quad_accum <= -APP_ENC_STEPS_PER_DETENT) {
    isr_ctx.enc_quad_accum = 0;
    if (EventQueuePush(kEvtEncCcw)) {
      NotifyInputTaskFromIsr();
    }
  }
}

static void OnFaultBtnIsr(void) {
  uint32_t now_ms = HalTimeMsGet();
  if ((now_ms - isr_ctx.last_fault_ms) < APP_BTN_DEBOUNCE_MS) {
    return;
  }
  isr_ctx.last_fault_ms = now_ms;
  if (EventQueuePush(kEvtFaultToggle)) {
    NotifyInputTaskFromIsr();
  }
}

static void OnEncSwIsr(void) {
  HalGpioLevel level = HalGpioGet(kHalPinEncSw);
  if (level == isr_ctx.last_sw_level) {
    return;
  }

  uint32_t now_ms = HalTimeMsGet();
  if ((now_ms - isr_ctx.last_sw_ms) < APP_BTN_DEBOUNCE_MS) {
    return;
  }
  isr_ctx.last_sw_ms    = now_ms;
  isr_ctx.last_sw_level = level;

  bool pushed = (level == kHalGpioLow)
                    ? EventQueuePush(kEvtEncSwPressed)
                    : EventQueuePush(kEvtEncSwReleased);
  if (pushed) {
    NotifyInputTaskFromIsr();
  }
}

// ----------------------------------------------------------------------------
// FSM ENGINE (UNCHANGED FROM v0.4 — CALLED UNDER s_state_mutex)
// ----------------------------------------------------------------------------
static void StateOnExit(AppState state) {
  switch (state) {
    case kAppStateRunning:
    case kAppStateEditing:
    case kAppStateLocked:
    case kAppStateFault:
      break;
  }
}

static void StateOnEnter(AppState state) {
  switch (state) {
    case kAppStateRunning:
      app_ctx.screen_mode = 0;
      break;
    case kAppStateEditing:
      app_ctx.screen_mode = 1;
      break;
    case kAppStateLocked:
      app_ctx.screen_mode = 0;
      break;
    case kAppStateFault:
      app_ctx.screen_mode = 2;
      DrvLedFrameRender(false);
      break;
  }
}

static void StateTransitionTo(AppState next_state) {
  if (app_ctx.current_state == next_state) {
    return;
  }
  StateOnExit(app_ctx.current_state);
  app_ctx.current_state = next_state;
  StateOnEnter(next_state);
}

static void FsmDispatch(AppEvent evt) {
  if (app_ctx.current_state != kAppStateFault && evt == kEvtFaultToggle) {
    StateTransitionTo(kAppStateFault);
    return;
  }

  switch (app_ctx.current_state) {
    case kAppStateRunning:
      if (evt == kEvtEncShortPress) {
        StateTransitionTo(kAppStateEditing);
      } else if (evt == kEvtLockToggle) {
        StateTransitionTo(kAppStateLocked);
      }
      break;

    case kAppStateEditing:
      if (evt == kEvtEncShortPress) {
        StateTransitionTo(kAppStateRunning);
      } else if (evt == kEvtEncCw) {
        DrvLedBrightnessSet(DrvLedBrightnessGet() + 10);
      } else if (evt == kEvtEncCcw) {
        DrvLedBrightnessSet(DrvLedBrightnessGet() - 10);
      }
      break;

    case kAppStateLocked:
      if (evt == kEvtLockToggle) {
        StateTransitionTo(kAppStateRunning);
      }
      break;

    case kAppStateFault:
      if (evt == kEvtFaultToggle) {
        StateTransitionTo(kAppStateRunning);
      }
      break;
  }
}

// ----------------------------------------------------------------------------
// FREERTOS TASKS (STATICALLY ALLOCATED, PINNED TO CORE 0)
// ----------------------------------------------------------------------------
static void TaskInputFsm(void *param) {
  (void)param;
  for (;;) {
    // Sleep until woken by GPIO ISR (or 50 ms timeout to check 1 s lock hold)
    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));

    if (xSemaphoreTake(s_state_mutex, portMAX_DELAY) == pdTRUE) {
      AppEvent evt;
      while (EventQueuePop(&evt)) {
        if (evt == kEvtEncSwPressed) {
          app_ctx.sw_is_pressed         = true;
          app_ctx.sw_press_start_ms     = HalTimeMsGet();
          app_ctx.sw_long_press_handled = false;
        } else if (evt == kEvtEncSwReleased) {
          if (app_ctx.sw_is_pressed) {
            app_ctx.sw_is_pressed = false;
            if (!app_ctx.sw_long_press_handled) {
              if ((HalTimeMsGet() - app_ctx.sw_press_start_ms) >= APP_LOCK_HOLD_MS) {
                app_ctx.sw_long_press_handled = true;
                FsmDispatch(kEvtLockToggle);
              } else {
                FsmDispatch(kEvtEncShortPress);
              }
            }
          }
        } else {
          FsmDispatch(evt);
        }
      }

      if (app_ctx.sw_is_pressed && !app_ctx.sw_long_press_handled) {
        if ((HalTimeMsGet() - app_ctx.sw_press_start_ms) >= APP_LOCK_HOLD_MS) {
          app_ctx.sw_long_press_handled = true;
          FsmDispatch(kEvtLockToggle);
        }
      }

      xSemaphoreGive(s_state_mutex);
    }

    WatchdogTaskCheckIn(WDT_BIT_INPUT_FSM);
  }
}

static void TaskLedAnim(void *param) {
  (void)param;
  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period_ticks = pdMS_TO_TICKS(APP_LED_PERIOD_MS);

  for (;;) {
    // Deliberate bench fault injection (triggered by sending 'd' over Serial):
    // stalls TaskLedAnim without checking in so the cooperative watchdog resets
    // the RP2040 cleanly in ~2 seconds even while other tasks stay alive.
    if (s_simulate_deadlock) {
      for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
      }
    }

    if (xSemaphoreTake(s_state_mutex, portMAX_DELAY) == pdTRUE) {
      bool is_output_on = (app_ctx.current_state != kAppStateFault);
      DrvLedFrameRender(is_output_on);
      xSemaphoreGive(s_state_mutex);
    }

    WatchdogTaskCheckIn(WDT_BIT_LED_ANIM);
    vTaskDelayUntil(&last_wake, period_ticks);
  }
}

static void TaskDisplay(void *param) {
  (void)param;
  bool     was_busy      = false;
  uint32_t busy_start_ms = 0u;

  for (;;) {
    if (HalI2cIsBusy()) {
      uint32_t now_ms = HalTimeMsGet();
      if (!was_busy) {
        was_busy      = true;
        busy_start_ms = now_ms;
      }
      // Only check in during a bounded I2C transfer window; if the bus remains
      // permanently wedged past 500 ms, let the cooperative watchdog reset the MCU.
      if ((now_ms - busy_start_ms) < 500u) {
        WatchdogTaskCheckIn(WDT_BIT_DISPLAY);
      }
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    was_busy = false;

    uint8_t screen_mode  = 0;
    bool    is_output_on = true;
    int16_t brightness   = 50;
    bool    is_locked    = false;

    if (xSemaphoreTake(s_state_mutex, portMAX_DELAY) == pdTRUE) {
      screen_mode  = app_ctx.screen_mode;
      is_output_on = (app_ctx.current_state != kAppStateFault);
      brightness   = DrvLedBrightnessGet();
      is_locked    = (app_ctx.current_state == kAppStateLocked);
      xSemaphoreGive(s_state_mutex);
    }

    DrvSsd1306Render(screen_mode, is_output_on, brightness, is_locked);
    WatchdogTaskCheckIn(WDT_BIT_DISPLAY);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ----------------------------------------------------------------------------
// STACK WATERMARK & HEAP TELEMETRY (ZERO HEAP ALLOCATION)
// ----------------------------------------------------------------------------
static void PrintMemoryTelemetry(void) {
  char line[192];
  size_t free_heap = HalHeapFreeBytesGet();
  int32_t heap_delta = (int32_t)s_boot_free_heap - (int32_t)free_heap;

#if (INCLUDE_uxTaskGetStackHighWaterMark == 1)
  UBaseType_t hwm_in   = uxTaskGetStackHighWaterMark(s_input_task_handle);
  UBaseType_t hwm_led  = uxTaskGetStackHighWaterMark(s_led_task_handle);
  UBaseType_t hwm_disp = uxTaskGetStackHighWaterMark(s_display_task_handle);

  snprintf(
      line,
      sizeof(line),
      "[MEM] HeapFree=%uB (postBootAlloc=%ldB) | HWM(words/B): Input=%u/%u Led=%u/%u Oled=%u/%u | AuditSeq=%lu\r\n",
      (unsigned)free_heap,
      (long)heap_delta,
      (unsigned)hwm_in,   (unsigned)(hwm_in   * sizeof(StackType_t)),
      (unsigned)hwm_led,  (unsigned)(hwm_led  * sizeof(StackType_t)),
      (unsigned)hwm_disp, (unsigned)(hwm_disp * sizeof(StackType_t)),
      (unsigned long)DrvSsd1306AuditCountGet()
  );
#else
  snprintf(
      line,
      sizeof(line),
      "[MEM] HeapFree=%uB (postBootAlloc=%ldB) | AuditSeq=%lu\r\n",
      (unsigned)free_heap,
      (long)heap_delta,
      (unsigned long)DrvSsd1306AuditCountGet()
  );
#endif

  HalLogPrint(line);
}

// ----------------------------------------------------------------------------
// PUBLIC APPLICATION LIFECYCLE
// ----------------------------------------------------------------------------
void AppInit(void) {
  HalInit();

  bool wdt_reboot = HalWatchdogCausedReboot();

  // Initialize outputs into a safe, known state immediately after boot/recovery
  DrvLedInit();
  DrvSsd1306Init();

  EventQueueInit();

  uint32_t now_ms = HalTimeMsGet();
  isr_ctx.enc_quad_state = ReadEncQuadState();
  isr_ctx.enc_quad_accum = 0;
  isr_ctx.last_sw_ms     = now_ms - APP_BTN_DEBOUNCE_MS;
  isr_ctx.last_fault_ms  = now_ms - APP_BTN_DEBOUNCE_MS;
  isr_ctx.last_sw_level  = HalGpioGet(kHalPinEncSw);

  app_ctx.current_state         = kAppStateRunning;
  app_ctx.screen_mode           = 0;
  app_ctx.sw_is_pressed         = false;
  app_ctx.sw_press_start_ms     = 0;
  app_ctx.sw_long_press_handled = false;

  s_wdt_heartbeat_mask = 0u;
  s_simulate_deadlock  = false;
  s_last_telemetry_ms  = now_ms;

  StateOnEnter(app_ctx.current_state);

  // Static FreeRTOS kernel objects in .bss (zero heap allocation)
  s_state_mutex = xSemaphoreCreateMutexStatic(&s_state_mutex_buf);

  s_input_task_handle = xTaskCreateStatic(
      TaskInputFsm, "InputFSM", TASK_STACK_INPUT_WORDS, NULL,
      TASK_PRIO_INPUT_FSM, s_input_stack, &s_input_tcb);

  s_led_task_handle = xTaskCreateStatic(
      TaskLedAnim, "Led50Hz", TASK_STACK_LED_WORDS, NULL,
      TASK_PRIO_LED_ANIM, s_led_stack, &s_led_tcb);

  s_display_task_handle = xTaskCreateStatic(
      TaskDisplay, "OledDma", TASK_STACK_DISPLAY_WORDS, NULL,
      TASK_PRIO_DISPLAY, s_display_stack, &s_display_tcb);

#if (configUSE_CORE_AFFINITY == 1)
  vTaskCoreAffinitySet(s_input_task_handle,   CORE0_AFFINITY_MASK);
  vTaskCoreAffinitySet(s_led_task_handle,     CORE0_AFFINITY_MASK);
  vTaskCoreAffinitySet(s_display_task_handle, CORE0_AFFINITY_MASK);
#endif

  // Publish initialized tasks and queue state before enabling hardware GPIO IRQs
  HalMemoryBarrier();
  HalGpioIrqAttach(kHalPinEncA,     kHalIrqBoth,    OnEncQuadIsr);
  HalGpioIrqAttach(kHalPinEncB,     kHalIrqBoth,    OnEncQuadIsr);
  HalGpioIrqAttach(kHalPinFaultBtn, kHalIrqFalling, OnFaultBtnIsr);
  HalGpioIrqAttach(kHalPinEncSw,    kHalIrqBoth,    OnEncSwIsr);

  // Capture post-boot heap baseline (should remain constant across runtime)
  s_boot_free_heap = HalHeapFreeBytesGet();

  if (wdt_reboot) {
    HalLogPrint("[BOOT] Watchdog recovery: controller rebooted after software stall.\r\n");
  } else {
    HalLogPrint("[BOOT] v0.6 Static Memory Controller ready (send 'd' to simulate task deadlock).\r\n");
  }

  // Arm RP2040 hardware watchdog (2 second recovery window)
  HalWatchdogInit(WDT_TIMEOUT_MS);
}

void AppSupervisorTick(void) {
  // Optional bench fault-injection trigger over Serial ('d' stalls TaskLedAnim)
  char ch = '\0';
  while (HalLogReadChar(&ch)) {
    if (ch == 'd' || ch == 'D') {
      s_simulate_deadlock = true;
      HalLogPrint("[TEST] Simulating TaskLedAnim deadlock... Watchdog reset expected in ~2 s.\r\n");
    }
  }

  // Cooperative Watchdog Refresh: only feed hardware WDT if all 3 tasks checked in
  bool all_healthy = false;
  taskENTER_CRITICAL();
  if ((s_wdt_heartbeat_mask & WDT_BIT_ALL_TASKS) == WDT_BIT_ALL_TASKS) {
    s_wdt_heartbeat_mask = 0u;
    all_healthy = true;
  }
  taskEXIT_CRITICAL();

  if (all_healthy) {
    HalWatchdogRefresh();
  }

  // Periodic memory & stack watermark telemetry
  uint32_t now_ms = HalTimeMsGet();
  if ((now_ms - s_last_telemetry_ms) >= TELEMETRY_PERIOD_MS) {
    s_last_telemetry_ms = now_ms;
    PrintMemoryTelemetry();
  }
}

// Note: arduino-pico FreeRTOS SMP supplies built-in stack-overflow and malloc-
// failed hooks in the core archive. In standalone FreeRTOS / Pico SDK builds,
// enable configCHECK_FOR_STACK_OVERFLOW = 2 and implement the hook below.
#if !defined(ARDUINO_ARCH_RP2040)
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for (;;) {
  }
}
#endif
