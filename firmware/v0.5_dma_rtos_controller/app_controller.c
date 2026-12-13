#include "app_controller.h"
#include "drv_led.h"
#include "drv_ssd1306.h"
#include "hal_interface.h"

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>

// ============================================================================
// LAYER 1: APPLICATION CONTROLLER — FREERTOS TASKS + DMA/PIO HAL (v0.5)
// - Preserves the v0.4 FSM and lock-free SPSC ring buffer untouched.
// - Completely blind to RP2040 DMA channels and PIO registers.
// - Splits work into 3 priority-isolated FreeRTOS tasks pinned to Core 0:
//     1. TaskInputFsm (Prio 3, High):   Woken immediately by GPIO ISR notify
//     2. TaskLedAnim  (Prio 2, Med-Hi): Exact 50 Hz (20 ms) vTaskDelayUntil
//     3. TaskDisplay  (Prio 1, Low):    Async DMA OLED refresh
// - Shared state/LED access is guarded by a priority-inheriting FreeRTOS mutex
//   (xSemaphoreCreateMutex) to prevent priority inversion.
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

#define TASK_STACK_INPUT_WORDS   512u
#define TASK_STACK_LED_WORDS     512u
#define TASK_STACK_DISPLAY_WORDS 512u

#define CORE0_AFFINITY_MASK      (1u << 0)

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
// ISR-OWNED INPUT CONTEXT & FREERTOS HANDLES
// ----------------------------------------------------------------------------
typedef struct {
  uint8_t      enc_quad_state;
  int8_t       enc_quad_accum;
  uint32_t     last_sw_ms;
  uint32_t     last_fault_ms;
  HalGpioLevel last_sw_level;
} IsrInputContext;

static IsrInputContext   isr_ctx;
static TaskHandle_t      s_input_task_handle   = NULL;
static TaskHandle_t      s_led_task_handle     = NULL;
static TaskHandle_t      s_display_task_handle = NULL;
static SemaphoreHandle_t s_state_mutex         = NULL;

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
// FREERTOS TASKS (PINNED TO CORE 0 FOR SINGLE-CORE PREEMPTION BENCHMARKING)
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
  }
}

static void TaskLedAnim(void *param) {
  (void)param;
  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period_ticks = pdMS_TO_TICKS(APP_LED_PERIOD_MS);

  for (;;) {
    if (xSemaphoreTake(s_state_mutex, portMAX_DELAY) == pdTRUE) {
      bool is_output_on = (app_ctx.current_state != kAppStateFault);
      DrvLedFrameRender(is_output_on);
      xSemaphoreGive(s_state_mutex);
    }
    vTaskDelayUntil(&last_wake, period_ticks);
  }
}

static void TaskDisplay(void *param) {
  (void)param;
  for (;;) {
    if (HalI2cIsBusy()) {
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    uint8_t screen_mode = 0;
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
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ----------------------------------------------------------------------------
// PUBLIC APPLICATION LIFECYCLE
// ----------------------------------------------------------------------------
void AppInit(void) {
  HalInit();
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

  StateOnEnter(app_ctx.current_state);

  // True mutex (not binary semaphore) so FreeRTOS enables Priority Inheritance
  s_state_mutex = xSemaphoreCreateMutex();

  xTaskCreate(TaskInputFsm, "InputFSM", TASK_STACK_INPUT_WORDS,   NULL, TASK_PRIO_INPUT_FSM, &s_input_task_handle);
  xTaskCreate(TaskLedAnim,  "Led50Hz",  TASK_STACK_LED_WORDS,     NULL, TASK_PRIO_LED_ANIM,  &s_led_task_handle);
  xTaskCreate(TaskDisplay,  "OledDma",  TASK_STACK_DISPLAY_WORDS, NULL, TASK_PRIO_DISPLAY,   &s_display_task_handle);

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
}
