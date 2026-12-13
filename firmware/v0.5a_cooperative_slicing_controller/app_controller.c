#include "app_controller.h"
#include "drv_led.h"
#include "drv_ssd1306.h"
#include "hal_interface.h"

// ============================================================================
// LAYER 1: APPLICATION CONTROLLER — COOPERATIVE 8-PAGE TIME SLICING (v0.5a)
// Preserves v0.4 FSM and lock-free SPSC ring buffer untouched.
// Deletes HalDelayMs(20) and paces the 50 Hz (20 ms) WS2812B LED animation
// with non-blocking HalTimeMsGet() checks interleaved between 1-page OLED
// slices (~12.5 ms @ 100 kHz / ~3 ms @ 400 kHz).
// ============================================================================

#define APP_EVENT_QUEUE_CAPACITY 16u
#define APP_EVENT_QUEUE_MASK     (APP_EVENT_QUEUE_CAPACITY - 1u)
#define APP_LOCK_HOLD_MS         1000u
#define APP_BTN_DEBOUNCE_MS      30u
#define APP_ENC_STEPS_PER_DETENT 4
#define APP_LED_PERIOD_MS        20u // 50 Hz LED animation cadence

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

typedef struct {
  AppState current_state;
  uint8_t  screen_mode;
  bool     sw_is_pressed;
  uint32_t sw_press_start_ms;
  bool     sw_long_press_handled;
  uint32_t last_led_ms;
} AppContext;

static AppContext app_ctx;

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
    EventQueuePush(kEvtEncCw);
  } else if (isr_ctx.enc_quad_accum <= -APP_ENC_STEPS_PER_DETENT) {
    isr_ctx.enc_quad_accum = 0;
    EventQueuePush(kEvtEncCcw);
  }
}

static void OnFaultBtnIsr(void) {
  uint32_t now_ms = HalTimeMsGet();
  if ((now_ms - isr_ctx.last_fault_ms) < APP_BTN_DEBOUNCE_MS) {
    return;
  }
  isr_ctx.last_fault_ms = now_ms;
  EventQueuePush(kEvtFaultToggle);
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

  if (level == kHalGpioLow) {
    EventQueuePush(kEvtEncSwPressed);
  } else {
    EventQueuePush(kEvtEncSwReleased);
  }
}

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
  app_ctx.last_led_ms           = now_ms;

  StateOnEnter(app_ctx.current_state);

  HalMemoryBarrier();
  HalGpioIrqAttach(kHalPinEncA,     kHalIrqBoth,    OnEncQuadIsr);
  HalGpioIrqAttach(kHalPinEncB,     kHalIrqBoth,    OnEncQuadIsr);
  HalGpioIrqAttach(kHalPinFaultBtn, kHalIrqFalling, OnFaultBtnIsr);
  HalGpioIrqAttach(kHalPinEncSw,    kHalIrqBoth,    OnEncSwIsr);
}

void AppUpdate(void) {
  // Stage 1: Drain lock-free SPSC ring buffer into FSM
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

  // Stage 2: Ongoing 1-second lock hold timer
  uint32_t now_ms = HalTimeMsGet();
  if (app_ctx.sw_is_pressed && !app_ctx.sw_long_press_handled) {
    if ((now_ms - app_ctx.sw_press_start_ms) >= APP_LOCK_HOLD_MS) {
      app_ctx.sw_long_press_handled = true;
      FsmDispatch(kEvtLockToggle);
    }
  }

  bool is_output_on = (app_ctx.current_state != kAppStateFault);
  bool is_locked    = (app_ctx.current_state == kAppStateLocked);

  // Stage 3: Non-blocking 50 Hz (20 ms) LED pacing — no HalDelayMs(20)!
  if ((now_ms - app_ctx.last_led_ms) >= APP_LED_PERIOD_MS) {
    app_ctx.last_led_ms = now_ms;
    DrvLedFrameRender(is_output_on);
  }

  // Stage 4: Cooperative 1-page OLED slice (~12.5 ms @ 100 kHz / ~3 ms @ 400 kHz)
  DrvSsd1306Render(app_ctx.screen_mode, is_output_on, DrvLedBrightnessGet(), is_locked);
}
