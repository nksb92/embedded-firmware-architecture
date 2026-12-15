#include "hal_interface.h"
#include <Arduino.h>
#include <hardware/clocks.h>
#include <hardware/dma.h>
#include <hardware/gpio.h>
#include <hardware/i2c.h>
#include <hardware/irq.h>
#include <hardware/pio.h>
#include <hardware/watchdog.h>

// ============================================================================
// LAYER 3 (HAL): RP2040 DMA + PIO + HARDWARE WATCHDOG IMPLEMENTATION (v0.6)
// - I2C0 TX streams 16-bit DATA_CMD words via RP2040 DMA paced by DREQ_I2C0_TX.
// - WS2812B 800 kHz pulses are clocked by a dedicated RP2040 PIO state machine
//   with an 8-word joined TX FIFO (zero disabled interrupts, ~3 us CPU cost).
// - Hardware Watchdog uses Pico SDK hardware_watchdog (1 MHz clk_ref timer,
//   max ~8.3 s timeout on RP2040 due to RP2040-E1 errata).
// ============================================================================

#define PIN_SDA          4
#define PIN_SCL          5
#define PIN_ENC_A        10
#define PIN_ENC_B        11
#define PIN_ENC_SW       12
#define PIN_FAULT_BTN    13
#define PIN_WS2812       15
#define PIN_DBG_DISPLAY  18
#define PIN_DBG_LED      19
#define PIN_DBG_INPUT    20

#define MAX_WS2812_LEDS  8u
#define RP2040_GPIO_CNT  30u
#define HAL_I2C_CLOCK_HZ 100000u
#define I2C_DMA_MAX_LEN  1056u
// 9 SCL clocks per byte (8 data + ACK) -> ~90 us/byte at 100 kHz
#define I2C_US_PER_BYTE  ((9u * 1000000u) / HAL_I2C_CLOCK_HZ)
// RP2040 watchdog_enable() hardware ceiling (~8.388 s)
#define RP2040_WDT_MAX_MS 8000u

// ----------------------------------------------------------------------------
// RP2040 PIO WS2812B PROGRAM (pioasm verified: T1=3, T2=3, T3=4 @ 800 kHz)
// 10 cycles/bit -> 375 ns T0H / 750 ns T1H
// ----------------------------------------------------------------------------
#define WS2812_PIO_T1 3
#define WS2812_PIO_T2 3
#define WS2812_PIO_T3 4

static const uint16_t kWs2812PioInstructions[] = {
  0x6321, // 0: out    x, 1     side 0 [3]
  0x1223, // 1: jmp    !x, 3    side 1 [2]
  0x1200, // 2: jmp    0        side 1 [2]
  0xa242  // 3: nop             side 0 [2]
};

static const struct pio_program kWs2812PioProgram = {
  .instructions = kWs2812PioInstructions,
  .length       = 4,
  .origin       = -1,
  .pio_version  = 0,
#if PICO_PIO_VERSION > 0
  .used_gpio_ranges = 0
#endif
};

static PIO  s_ws2812_pio = pio0;
static uint s_ws2812_sm  = 0;

// ----------------------------------------------------------------------------
// RP2040 I2C0 DMA STATE
// ----------------------------------------------------------------------------
static int              s_i2c_dma_chan       = -1;
static volatile bool    s_i2c_dma_active     = false;
static uint32_t         s_i2c_dma_start_ms   = 0u;
static uint32_t         s_i2c_dma_timeout_ms = 0u;
static uint16_t         s_i2c_dma_tx_buf[I2C_DMA_MAX_LEN];

static HalGpioIrqCallback irq_callbacks[RP2040_GPIO_CNT] = { NULL };

static int Rp2040PinGet(HalGpioPin pin) {
  switch (pin) {
    case kHalPinEncA:       return PIN_ENC_A;
    case kHalPinEncB:       return PIN_ENC_B;
    case kHalPinEncSw:      return PIN_ENC_SW;
    case kHalPinFaultBtn:   return PIN_FAULT_BTN;
    case kHalPinDbgDisplay: return PIN_DBG_DISPLAY;
    case kHalPinDbgLed:     return PIN_DBG_LED;
    case kHalPinDbgInput:   return PIN_DBG_INPUT;
    default:                return -1;
  }
}

static void GpioIsrDispatch(uint gpio, uint32_t events) {
  (void)events;
  gpio_put(PIN_DBG_INPUT, 1);
  if (gpio < RP2040_GPIO_CNT && irq_callbacks[gpio] != NULL) {
    irq_callbacks[gpio]();
  }
  gpio_put(PIN_DBG_INPUT, 0);
}

static void I2cDmaAbortClean(void) {
  if (s_i2c_dma_chan >= 0) {
    uint ch = (uint)s_i2c_dma_chan;
    dma_channel_set_irq0_enabled(ch, false);
    if (dma_channel_is_busy(ch)) {
      dma_channel_abort(ch);
    }
    dma_hw->ints0 = 1u << ch;
    dma_channel_set_irq0_enabled(ch, true);
  }
  s_i2c_dma_active = false;
}

// Force the DesignWare controller and any stalled slave to release the I2C bus.
static void I2cBusRecover(void) {
  I2cDmaAbortClean();
  s_i2c_dma_timeout_ms = 0u;

  if (i2c0_hw->status & I2C_IC_STATUS_MST_ACTIVITY_BITS) {
    i2c0_hw->enable = I2C_IC_ENABLE_ENABLE_BITS | I2C_IC_ENABLE_ABORT_BITS;
    uint32_t start_ms = millis();
    while ((i2c0_hw->enable & I2C_IC_ENABLE_ABORT_BITS) && ((millis() - start_ms) < 5u)) {
    }
  }
  (void)i2c0_hw->clr_tx_abrt;
  (void)i2c0_hw->clr_stop_det;

  // Release I2C0 peripheral and bit-bang up to 9 SCL pulses + STOP to free a slave holding SDA low.
  i2c_deinit(i2c0);

  gpio_set_function(PIN_SDA, GPIO_FUNC_SIO);
  gpio_set_function(PIN_SCL, GPIO_FUNC_SIO);
  gpio_pull_up(PIN_SDA);
  gpio_pull_up(PIN_SCL);
  gpio_set_dir(PIN_SDA, GPIO_IN);
  gpio_set_dir(PIN_SCL, GPIO_IN);
  delayMicroseconds(5);

  for (uint8_t i = 0u; i < 9u && !gpio_get(PIN_SDA); i++) {
    gpio_put(PIN_SCL, 0);
    gpio_set_dir(PIN_SCL, GPIO_OUT);
    delayMicroseconds(5);
    gpio_set_dir(PIN_SCL, GPIO_IN);
    delayMicroseconds(5);
  }

  // Generate STOP condition (SDA low -> SCL high -> SDA high) using open-drain transitions.
  gpio_put(PIN_SDA, 0);
  gpio_set_dir(PIN_SDA, GPIO_OUT);
  delayMicroseconds(5);
  gpio_set_dir(PIN_SCL, GPIO_IN);
  delayMicroseconds(5);
  gpio_set_dir(PIN_SDA, GPIO_IN);
  delayMicroseconds(5);

  // Re-initialize I2C0 peripheral and restore I2C pin muxing.
  i2c_init(i2c0, HAL_I2C_CLOCK_HZ);
  gpio_set_function(PIN_SDA, GPIO_FUNC_I2C);
  gpio_set_function(PIN_SCL, GPIO_FUNC_I2C);
  gpio_pull_up(PIN_SDA);
  gpio_pull_up(PIN_SCL);
}

static void I2cDmaIrqHandler(void) {
  if (s_i2c_dma_chan < 0) {
    return;
  }
  uint32_t mask = 1u << (uint)s_i2c_dma_chan;
  if (dma_hw->ints0 & mask) {
    dma_hw->ints0 = mask;
    s_i2c_dma_active = false;
  }
}

static void Ws2812PioInit(void) {
  s_ws2812_pio = pio0;
  s_ws2812_sm  = (uint)pio_claim_unused_sm(s_ws2812_pio, true);
  uint offset  = pio_add_program(s_ws2812_pio, &kWs2812PioProgram);

  pio_gpio_init(s_ws2812_pio, PIN_WS2812);
  pio_sm_set_consecutive_pindirs(s_ws2812_pio, s_ws2812_sm, PIN_WS2812, 1, true);

  pio_sm_config c = pio_get_default_sm_config();
  sm_config_set_wrap(&c, offset + 0, offset + 3);
  sm_config_set_sideset(&c, 1, false, false);
  sm_config_set_sideset_pins(&c, PIN_WS2812);
  sm_config_set_out_shift(&c, false, true, 24);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);

  float cycles_per_bit = (float)(WS2812_PIO_T1 + WS2812_PIO_T2 + WS2812_PIO_T3);
  float clkdiv = (float)clock_get_hz(clk_sys) / (800000.0f * cycles_per_bit);
  sm_config_set_clkdiv(&c, clkdiv);

  pio_sm_init(s_ws2812_pio, s_ws2812_sm, offset, &c);
  pio_sm_set_enabled(s_ws2812_pio, s_ws2812_sm, true);
}

static void I2cDmaInit(void) {
  i2c_init(i2c0, HAL_I2C_CLOCK_HZ);
  gpio_set_function(PIN_SDA, GPIO_FUNC_I2C);
  gpio_set_function(PIN_SCL, GPIO_FUNC_I2C);
  gpio_pull_up(PIN_SDA);
  gpio_pull_up(PIN_SCL);

  s_i2c_dma_chan = dma_claim_unused_channel(true);
  s_i2c_dma_active = false;

  dma_channel_set_irq0_enabled((uint)s_i2c_dma_chan, true);
  irq_add_shared_handler(DMA_IRQ_0, I2cDmaIrqHandler,
                         PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
  irq_set_enabled(DMA_IRQ_0, true);
}

extern "C" {

void HalInit(void) {
  Serial.begin(115200);

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  pinMode(PIN_FAULT_BTN, INPUT_PULLUP);

  pinMode(PIN_DBG_DISPLAY, OUTPUT);
  pinMode(PIN_DBG_LED, OUTPUT);
  pinMode(PIN_DBG_INPUT, OUTPUT);

  digitalWrite(PIN_DBG_DISPLAY, LOW);
  digitalWrite(PIN_DBG_LED, LOW);
  digitalWrite(PIN_DBG_INPUT, LOW);

  I2cDmaInit();
  Ws2812PioInit();
}

HalGpioLevel HalGpioGet(HalGpioPin pin) {
  int p = Rp2040PinGet(pin);
  if (p < 0) return kHalGpioLow;
  return (digitalRead(p) == HIGH) ? kHalGpioHigh : kHalGpioLow;
}

void HalGpioSet(HalGpioPin pin, HalGpioLevel level) {
  int p = Rp2040PinGet(pin);
  if (p >= 0) {
    digitalWrite(p, (level == kHalGpioHigh) ? HIGH : LOW);
  }
}

void HalGpioIrqAttach(HalGpioPin pin, HalGpioIrqEdge edge, HalGpioIrqCallback cb) {
  int p = Rp2040PinGet(pin);
  if (p < 0 || (uint)p >= RP2040_GPIO_CNT) {
    return;
  }

  uint32_t event_mask = 0;
  switch (edge) {
    case kHalIrqFalling: event_mask = GPIO_IRQ_EDGE_FALL; break;
    case kHalIrqRising:  event_mask = GPIO_IRQ_EDGE_RISE; break;
    case kHalIrqBoth:    event_mask = GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE; break;
    default:             return;
  }

  gpio_set_irq_enabled((uint)p, GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE, false);
  irq_callbacks[(uint)p] = cb;
  if (cb != NULL) {
    gpio_set_irq_enabled_with_callback((uint)p, event_mask, true, &GpioIsrDispatch);
  }
}

bool HalI2cIsBusy(void) {
  if (i2c0_hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS) {
    I2cBusRecover();
    return false;
  }

  bool busy = s_i2c_dma_active;
  if (!busy && s_i2c_dma_chan >= 0 && dma_channel_is_busy((uint)s_i2c_dma_chan)) {
    busy = true;
  }
  if (!busy) {
    uint32_t st = i2c0_hw->status;
    if (((st & I2C_IC_STATUS_TFE_BITS) == 0u) ||
        ((st & I2C_IC_STATUS_MST_ACTIVITY_BITS) != 0u)) {
      busy = true;
    }
  }

  if (busy) {
    if (s_i2c_dma_timeout_ms > 0u &&
        (millis() - s_i2c_dma_start_ms) >= s_i2c_dma_timeout_ms) {
      I2cBusRecover();
      return false;
    }
    return true;
  }

  s_i2c_dma_timeout_ms = 0u;
  return false;
}

bool HalI2cWrite(uint8_t addr_7bit, const uint8_t *data, size_t len) {
  if (data == NULL || len == 0u) {
    return false;
  }
  uint32_t start_ms = millis();
  while (HalI2cIsBusy()) {
    if ((millis() - start_ms) > 150u) {
      return false;
    }
  }
  // Timeout scales with payload: a 1025-byte frame needs ~93 ms at 100 kHz.
  uint32_t timeout_us = 2000u + ((uint32_t)len * I2C_US_PER_BYTE * 2u);
  int rc = i2c_write_timeout_us(i2c0, addr_7bit, data, len, false, timeout_us);
  if (rc != (int)len) {
    I2cBusRecover();
    return false;
  }
  return true;
}

bool HalI2cWriteAsync(uint8_t addr_7bit, const uint8_t *data, size_t len) {
  if (data == NULL || len == 0u || len > I2C_DMA_MAX_LEN || s_i2c_dma_chan < 0) {
    return false;
  }
  if (HalI2cIsBusy()) {
    return false;
  }

  for (size_t i = 0; i < len; i++) {
    uint16_t word = (uint16_t)data[i];
    if (i == (len - 1u)) {
      word |= (uint16_t)I2C_IC_DATA_CMD_STOP_BITS;
    }
    s_i2c_dma_tx_buf[i] = word;
  }

  if (i2c0_hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS) {
    (void)i2c0_hw->clr_tx_abrt;
  }
  (void)i2c0_hw->clr_stop_det;

  if ((i2c0_hw->tar & I2C_IC_TAR_IC_TAR_BITS) != addr_7bit) {
    i2c0_hw->enable = 0;
    uint32_t start_us = micros();
    while ((i2c0_hw->enable_status & I2C_IC_ENABLE_STATUS_IC_EN_BITS) &&
           ((micros() - start_us) < 1000u)) {
    }
    i2c0_hw->tar    = addr_7bit;
    i2c0_hw->enable = 1;
  }

  uint32_t expected_ms = (uint32_t)((((uint32_t)len * I2C_US_PER_BYTE) + 999u) / 1000u);
  s_i2c_dma_start_ms   = millis();
  s_i2c_dma_timeout_ms = 50u + (expected_ms * 3u);

  dma_hw->ints0 = 1u << (uint)s_i2c_dma_chan;
  s_i2c_dma_active = true;
  HalMemoryBarrier();

  dma_channel_config cfg = dma_channel_get_default_config((uint)s_i2c_dma_chan);
  channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
  channel_config_set_read_increment(&cfg, true);
  channel_config_set_write_increment(&cfg, false);
  channel_config_set_dreq(&cfg, DREQ_I2C0_TX);

  dma_channel_configure(
      (uint)s_i2c_dma_chan,
      &cfg,
      &i2c0_hw->data_cmd,
      s_i2c_dma_tx_buf,
      len,
      true
  );

  return true;
}

void HalWs2812Write(const uint8_t *grb_data, size_t num_pixels) {
  if (grb_data == NULL) {
    return;
  }
  if (num_pixels > MAX_WS2812_LEDS) {
    num_pixels = MAX_WS2812_LEDS;
  }
  for (size_t i = 0; i < num_pixels; i++) {
    uint32_t g = grb_data[i * 3u + 0u];
    uint32_t r = grb_data[i * 3u + 1u];
    uint32_t b = grb_data[i * 3u + 2u];
    uint32_t grb24 = (g << 24u) | (r << 16u) | (b << 8u);
    pio_sm_put_blocking(s_ws2812_pio, s_ws2812_sm, grb24);
  }
}

void HalWatchdogInit(uint32_t timeout_ms) {
  if (timeout_ms == 0u) {
    return;
  }
  if (timeout_ms > RP2040_WDT_MAX_MS) {
    timeout_ms = RP2040_WDT_MAX_MS;
  }
  // pause_on_debug = true prevents unwanted resets when halted on SWD/JTAG
  watchdog_enable(timeout_ms, true);
}

void HalWatchdogRefresh(void) {
  watchdog_update();
}

bool HalWatchdogCausedReboot(void) {
  return watchdog_caused_reboot();
}

void HalLogPrint(const char *msg) {
  if (msg != NULL) {
    Serial.print(msg);
  }
}

bool HalLogReadChar(char *out_ch) {
  if (out_ch == NULL || Serial.available() <= 0) {
    return false;
  }
  int c = Serial.read();
  if (c < 0) {
    return false;
  }
  *out_ch = (char)c;
  return true;
}

size_t HalHeapFreeBytesGet(void) {
  return (size_t)rp2040.getFreeHeap();
}

uint32_t HalTimeMsGet(void) {
  return millis();
}

void HalDelayMs(uint32_t ms) {
  delay(ms);
}

} // extern "C"
