#include "hal_interface.h"

// ============================================================================
// LAYER 3 (HAL): ESP32 REFERENCE DROP-IN IMPLEMENTATION (v0.6)
// Demonstrates that swapping from RP2040 to ESP32 requires replacing ONLY this
// file — including the v0.6 Hardware Watchdog and telemetry HAL extensions.
// ============================================================================

#if defined(ESP32)

#include <stdio.h>
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ESP32_I2C_PORT       I2C_NUM_0
#define ESP32_PIN_SDA        21
#define ESP32_PIN_SCL        22
#define ESP32_PIN_ENC_A      32
#define ESP32_PIN_ENC_B      33
#define ESP32_PIN_ENC_SW     25
#define ESP32_PIN_FAULT_BTN  26
#define ESP32_PIN_DBG_DISP   16
#define ESP32_PIN_DBG_LED    17
#define ESP32_PIN_DBG_INPUT  4

static bool isr_service_installed = false;

static gpio_num_t Esp32PinGet(HalGpioPin pin) {
  switch (pin) {
    case kHalPinEncA:       return (gpio_num_t)ESP32_PIN_ENC_A;
    case kHalPinEncB:       return (gpio_num_t)ESP32_PIN_ENC_B;
    case kHalPinEncSw:      return (gpio_num_t)ESP32_PIN_ENC_SW;
    case kHalPinFaultBtn:   return (gpio_num_t)ESP32_PIN_FAULT_BTN;
    case kHalPinDbgDisplay: return (gpio_num_t)ESP32_PIN_DBG_DISP;
    case kHalPinDbgLed:     return (gpio_num_t)ESP32_PIN_DBG_LED;
    case kHalPinDbgInput:   return (gpio_num_t)ESP32_PIN_DBG_INPUT;
    default:                return GPIO_NUM_NC;
  }
}

static void IRAM_ATTR Esp32IsrWrapper(void *arg) {
  HalGpioIrqCallback cb = (HalGpioIrqCallback)arg;
  gpio_set_level((gpio_num_t)ESP32_PIN_DBG_INPUT, 1);
  if (cb != NULL) {
    cb();
  }
  gpio_set_level((gpio_num_t)ESP32_PIN_DBG_INPUT, 0);
}

void HalInit(void) {
  gpio_config_t in_conf = {
    .pin_bit_mask = (1ULL << ESP32_PIN_ENC_A) | (1ULL << ESP32_PIN_ENC_B) |
                    (1ULL << ESP32_PIN_ENC_SW) | (1ULL << ESP32_PIN_FAULT_BTN),
    .mode = GPIO_MODE_INPUT,
    .pull_up_en = GPIO_PULLUP_ENABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE
  };
  gpio_config(&in_conf);

  gpio_config_t out_conf = {
    .pin_bit_mask = (1ULL << ESP32_PIN_DBG_DISP) | (1ULL << ESP32_PIN_DBG_LED) | (1ULL << ESP32_PIN_DBG_INPUT),
    .mode = GPIO_MODE_OUTPUT,
    .pull_up_en = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE
  };
  gpio_config(&out_conf);

  i2c_config_t i2c_conf = {
    .mode = I2C_MODE_MASTER,
    .sda_io_num = ESP32_PIN_SDA,
    .scl_io_num = ESP32_PIN_SCL,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
    .master.clk_speed = 100000
  };
  i2c_param_config(ESP32_I2C_PORT, &i2c_conf);
  i2c_driver_install(ESP32_I2C_PORT, I2C_MODE_MASTER, 0, 0, 0);
}

HalGpioLevel HalGpioGet(HalGpioPin pin) {
  gpio_num_t p = Esp32PinGet(pin);
  if (p == GPIO_NUM_NC) return kHalGpioLow;
  return gpio_get_level(p) ? kHalGpioHigh : kHalGpioLow;
}

void HalGpioSet(HalGpioPin pin, HalGpioLevel level) {
  gpio_num_t p = Esp32PinGet(pin);
  if (p != GPIO_NUM_NC) {
    gpio_set_level(p, (level == kHalGpioHigh) ? 1 : 0);
  }
}

void HalGpioIrqAttach(HalGpioPin pin, HalGpioIrqEdge edge, HalGpioIrqCallback cb) {
  gpio_num_t p = Esp32PinGet(pin);
  if (p == GPIO_NUM_NC) {
    return;
  }

  if (!isr_service_installed) {
    gpio_install_isr_service(0);
    isr_service_installed = true;
  }

  gpio_int_type_t intr_type = GPIO_INTR_DISABLE;
  if (cb != NULL) {
    switch (edge) {
      case kHalIrqFalling: intr_type = GPIO_INTR_NEGEDGE; break;
      case kHalIrqRising:  intr_type = GPIO_INTR_POSEDGE; break;
      case kHalIrqBoth:    intr_type = GPIO_INTR_ANYEDGE; break;
      default:             return;
    }
  }

  gpio_isr_handler_remove(p);
  gpio_set_intr_type(p, intr_type);
  if (cb != NULL) {
    gpio_isr_handler_add(p, Esp32IsrWrapper, (void *)cb);
  }
}

bool HalI2cWrite(uint8_t addr_7bit, const uint8_t *data, size_t len) {
  esp_err_t ret = i2c_master_write_to_device(ESP32_I2C_PORT, addr_7bit, data, len, pdMS_TO_TICKS(5));
  return (ret == ESP_OK);
}

bool HalI2cWriteAsync(uint8_t addr_7bit, const uint8_t *data, size_t len) {
  // ESP-IDF v5 i2c_master_transmit async callback implementation would go here
  return HalI2cWrite(addr_7bit, data, len);
}

bool HalI2cIsBusy(void) {
  return false;
}

void HalWs2812Write(const uint8_t *grb_data, size_t num_pixels) {
  // ESP32 RMT peripheral driver implementation would go here
  (void)grb_data;
  (void)num_pixels;
}

void HalWatchdogInit(uint32_t timeout_ms) {
  uint32_t timeout_s = (timeout_ms + 999u) / 1000u;
  if (timeout_s == 0u) {
    timeout_s = 1u;
  }
  esp_task_wdt_init(timeout_s, true);
  esp_task_wdt_add(NULL);
}

void HalWatchdogRefresh(void) {
  esp_task_wdt_reset();
}

bool HalWatchdogCausedReboot(void) {
  esp_reset_reason_t reason = esp_reset_reason();
  return (reason == ESP_RST_TASK_WDT || reason == ESP_RST_INT_WDT || reason == ESP_RST_WDT);
}

void HalLogPrint(const char *msg) {
  if (msg != NULL) {
    fputs(msg, stdout);
  }
}

bool HalLogReadChar(char *out_ch) {
  (void)out_ch;
  return false;
}

size_t HalHeapFreeBytesGet(void) {
  return (size_t)esp_get_free_heap_size();
}

uint32_t HalTimeMsGet(void) {
  return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

void HalDelayMs(uint32_t ms) {
  vTaskDelay(pdMS_TO_TICKS(ms));
}

#endif // ESP32
