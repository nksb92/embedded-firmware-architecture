#include "app_controller.h"
#include "drv_led.h"
#include "drv_ssd1306.h"
#include "hal_interface.h"

// ============================================================================
// LAYER 1: APPLICATION CONTROLLER — HARDWARE ISRs & LOCK-FREE SPSC RING BUFFER
// Refactored from v0.3 (polled input scanner + shared count FIFO queue) into
// hardware GPIO interrupts feeding a lock-free single-producer, single-consumer
// ring buffer with dual-core safe memory barriers (ARM DMB).
// Zero lines modified in drv_led or drv_ssd1306.
// ============================================================================

#define APP_EVENT_QUEUE_CAPACITY 16u
#define APP_EVENT_QUEUE_MASK     (APP_EVENT_QUEUE_CAPACITY - 1u)
#define APP_LOCK_HOLD_MS         1000u
#define APP_BTN_DEBOUNCE_MS      30u
#define APP_ENC_STEPS_PER_DETENT 4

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
// LOCK-FREE SPSC RING BUFFER (POWER-OF-TWO, 1 GUARD SLOT -> 15 EVENTS MAX)
// - Shared `count` field from v0.3 is deleted to eliminate RMW tearing.
// - Single-writer ownership: ONLY GPIO ISRs write `tail`; ONLY main loop writes `head`.
// - Power-of-two bitmask wrapping (& 15) avoids Cortex-M0+ software modulo.
// - Drop-newest policy on full preserves single-writer ownership of `head`.
// - `volatile` indices + HalMemoryBarrier() (ARM __dmb()) ensure both compiler
//   freshness and hardware store/load ordering across ISR preemption and dual cores.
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
    return false; // Queue full (1 guard slot; drop newest to keep head main-only)
  }
  event_queue.buffer[tail] = evt;
  HalMemoryBarrier(); // Release barrier (ARM __dmb()): payload lands before tail updates
  event_queue.tail = next;
  return true;
}

static bool EventQueuePop(AppEvent *evt) {
  uint8_t head = event_queue.head;
  if (head == event_queue.tail) {
    return false; // Queue empty
  }
  HalMemoryBarrier(); // Acquire barrier (ARM __dmb()): read tail before payload
  *evt = event_queue.buffer[head];
  HalMemoryBarrier(); // Release barrier (ARM __dmb()): finish payload read before freeing slot
  event_queue.head = (uint8_t)((head + 1u) & APP_EVENT_QUEUE_MASK);
  return true;
}

// ----------------------------------------------------------------------------
// ISR-OWNED INPUT CONTEXT (WRITTEN ONLY INSIDE SHARED IO_IRQ_BANK0)
// ----------------------------------------------------------------------------
typedef struct {
  uint8_t      enc_quad_state;
  int8_t       enc_quad_accum;
  uint32_t     last_sw_ms;
  uint32_t     last_fault_ms;
  HalGpioLevel last_sw_level;
} IsrInputContext;

static IsrInputContext isr_ctx;

// 4-state Gray-code quadrature transition table indexed by (prev << 2) | curr,
// where each 2-bit state is (ENC_A << 1) | ENC_B.
// CW detent:  11 -> 01 -> 00 -> 10 -> 11 (+4)
// CCW detent: 11 -> 10 -> 00 -> 01 -> 11 (-4)
// Contact bounce oscillates between adjacent states (+1/-1) and cancels to 0.
static const int8_t kQuadLut[16] = {
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};

// ----------------------------------------------------------------------------
// MAIN-LOOP APPLICATION CONTEXT (WRITTEN ONLY IN AppInit / AppUpdate)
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
// HARDWARE GPIO INTERRUPT HANDLERS (SOLE PRODUCER -> EventQueuePush)
// Short (~2 us), non-blocking. Encoder uses 4-state Gray-code quadrature
// decoding (immune to contact bounce without timers); buttons use timestamp
// debounce lockout. All pins share RP2040's single non-preempting IO_IRQ_BANK0
// vector, forming one unified producer.
// ----------------------------------------------------------------------------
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
    return; // Ignore bounce back to prior settled level without arming lockout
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

// ----------------------------------------------------------------------------
// FSM ENTRY / EXIT ACTIONS & CENTRALIZED TRANSITION HELPER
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
      app_ctx.screen_mode = 0; // Normal status screen
      break;

    case kAppStateEditing:
      app_ctx.screen_mode = 1; // Edit brightness screen
      break;

    case kAppStateLocked:
      app_ctx.screen_mode = 0; // Normal status screen with LOCKED indicator
      break;

    case kAppStateFault:
      app_ctx.screen_mode = 2; // Fault alert screen
      // Immediately kill LED output on fault entry regardless of prior state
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

// ----------------------------------------------------------------------------
// FSM DISPATCHER (CONSUMER)
// Hybrid architecture: readable switch/case state handlers with an HSM-style
// parent OPERATIONAL superstate guard catching FAULT_TOGGLE in one place.
// ----------------------------------------------------------------------------
static void FsmDispatch(AppEvent evt) {
  // Parent OPERATIONAL superstate guard: any non-fault state jumps to FAULT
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
      // Only a fault-clear press leaves FAULT; encoder events are ignored
      if (evt == kEvtFaultToggle) {
        StateTransitionTo(kAppStateRunning);
      }
      break;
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

  // Publish initialized queue/context state before enabling hardware GPIO IRQs
  HalMemoryBarrier();
  HalGpioIrqAttach(kHalPinEncA,     kHalIrqBoth,    OnEncQuadIsr);
  HalGpioIrqAttach(kHalPinEncB,     kHalIrqBoth,    OnEncQuadIsr);
  HalGpioIrqAttach(kHalPinFaultBtn, kHalIrqFalling, OnFaultBtnIsr);
  HalGpioIrqAttach(kHalPinEncSw,    kHalIrqBoth,    OnEncSwIsr);
}

void AppUpdate(void) {
  // Stage 1: Consumer — drain lock-free SPSC ring buffer into FSM dispatcher.
  // AppUpdate() NEVER calls EventQueuePush(), preserving strict SPSC ownership.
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

  // Stage 2: Evaluate ongoing 1-second button hold straight into FsmDispatch()
  if (app_ctx.sw_is_pressed && !app_ctx.sw_long_press_handled) {
    if ((HalTimeMsGet() - app_ctx.sw_press_start_ms) >= APP_LOCK_HOLD_MS) {
      app_ctx.sw_long_press_handled = true;
      FsmDispatch(kEvtLockToggle);
    }
  }

  // Stage 3: Render LED strip and OLED from settled state.
  // NOTE (Act 5 Cliffhanger): Every input edge is now captured in ~2 us via ISR,
  // but DrvSsd1306Render() still blocks the CPU for ~100 ms over 100 kHz I2C,
  // starving the WS2812 animation below 10 Hz -> solved in v0.5 (Part 4).
  bool is_output_on = (app_ctx.current_state != kAppStateFault);
  bool is_locked    = (app_ctx.current_state == kAppStateLocked);
  DrvLedFrameRender(is_output_on);
  DrvSsd1306Render(app_ctx.screen_mode, is_output_on, DrvLedBrightnessGet(), is_locked);

  // Stage 4: Superloop delay
  HalDelayMs(20);
}
