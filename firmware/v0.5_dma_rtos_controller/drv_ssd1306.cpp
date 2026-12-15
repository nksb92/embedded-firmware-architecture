#include "drv_ssd1306.h"
#include "hal_interface.h"
#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <FreeRTOS.h>
#include <task.h>
#include <string.h>

// ============================================================================
// LAYER 2 (DRIVER): ASYNC DMA-BACKED SSD1306 OLED DRIVER (v0.5)
// - Non-blocking I2C0 DMA via HalI2cIsBusy() + HalI2cWriteAsync().
// - PART 5 CLIFFHANGER SEED: UI lines are formatted with dynamic Arduino String
//   concatenation and each state/brightness change appends a heap-allocated UI
//   telemetry snapshot. Normal operation runs smoothly at 50 Hz, while sustained
//   rapid encoder spinning + mode toggling exhausts/fragments SRAM and triggers
//   FreeRTOS vApplicationMallocFailedHook() with no hardware watchdog -> Part 5!
// ============================================================================

#define SSD1306_I2C_ADDR                0x3C
#define SSD1306_WIDTH                   128
#define SSD1306_HEIGHT                  64
#define SSD1306_FB_BYTES                (SSD1306_WIDTH * (SSD1306_HEIGHT / 8))

// Set to 0 to disable the intentional Part 5 dynamic heap stress cliffhanger.
#define DRV_SSD1306_DYNAMIC_HEAP_DEMO   1
#define DRV_SSD1306_UI_AUDIT_CHUNK_LEN  4096u

static GFXcanvas1 canvas(SSD1306_WIDTH, SSD1306_HEIGHT);
static uint8_t    s_frame_packet[1 + SSD1306_FB_BYTES];
static uint8_t    s_last_contrast = 0xCF;

#if DRV_SSD1306_DYNAMIC_HEAP_DEMO
static uint8_t  s_prev_mode       = 0xFF;
static int16_t  s_prev_brightness = -1;
static bool     s_prev_locked     = false;
static uint32_t s_audit_seq       = 0u;
static String   s_ui_status_log;
#endif

static bool Ssd1306CmdSend(uint8_t cmd) {
  uint8_t buf[2] = { 0x00, cmd };
  return HalI2cWrite(SSD1306_I2C_ADDR, buf, sizeof(buf));
}

static void Ssd1306PackFramebuffer(void) {
  s_frame_packet[0] = 0x40; // Co=0, D/C#=1 (GDDRAM Data stream)
  const uint8_t *gfx_buf = canvas.getBuffer();
  size_t out_idx = 1;

  for (uint8_t page = 0; page < 8; page++) {
    for (uint8_t x = 0; x < SSD1306_WIDTH; x++) {
      uint8_t page_byte = 0;
      for (uint8_t bit = 0; bit < 8; bit++) {
        uint8_t y = page * 8 + bit;
        if (gfx_buf[(y * (SSD1306_WIDTH / 8)) + (x / 8)] & (0x80 >> (x & 7))) {
          page_byte |= (1u << bit);
        }
      }
      s_frame_packet[out_idx++] = page_byte;
    }
  }
}

extern "C" {

void DrvSsd1306Init(void) {
  static const uint8_t init_seq[] = {
    0xAE,       // Display OFF
    0xD5, 0x80, // Set Display Clock Divide Ratio
    0xA8, 0x3F, // Set Multiplex Ratio (64MUX)
    0xD3, 0x00, // Set Display Offset
    0x40,       // Set Start Line (0)
    0x8D, 0x14, // Enable Charge Pump
    0x20, 0x00, // Horizontal Addressing Mode
    0xA1,       // Segment Re-map
    0xC8,       // COM Output Scan Direction Remapped
    0xDA, 0x12, // COM Pins Hardware Configuration
    0x81, 0xCF, // Set Contrast Control
    0xD9, 0xF1, // Set Pre-charge Period
    0xDB, 0x40, // Set VCOMH Deselect Level
    0xA4,       // Entire Display ON (resume from RAM)
    0xA6,       // Normal Display (non-inverted)
    0xAF        // Display ON
  };
  for (size_t i = 0; i < sizeof(init_seq); i++) {
    if (!Ssd1306CmdSend(init_seq[i])) {
      break;
    }
  }

  static const uint8_t addr_cmds[] = {
    0x00,
    0x21, 0, SSD1306_WIDTH - 1,
    0x22, 0, (SSD1306_HEIGHT / 8) - 1
  };
  HalI2cWrite(SSD1306_I2C_ADDR, addr_cmds, sizeof(addr_cmds));

  canvas.fillScreen(0);
  Ssd1306PackFramebuffer();
  HalI2cWrite(SSD1306_I2C_ADDR, s_frame_packet, sizeof(s_frame_packet));
  s_last_contrast = 0xCF;
}

void DrvSsd1306Render(uint8_t screen_mode, bool is_output_on, int16_t brightness, bool is_locked) {
  if (HalI2cIsBusy()) {
    return;
  }

  HalGpioSet(kHalPinDbgDisplay, kHalGpioHigh);

  uint8_t target_contrast = 0xCF;
  if (screen_mode == 2) {
    target_contrast = 0xFF;
  } else if (screen_mode == 1) {
    target_contrast = (uint8_t)(brightness * 255 / 100);
  }

  if (target_contrast != s_last_contrast) {
    uint8_t contrast_cmd[3] = { 0x00, 0x81, target_contrast };
    if (HalI2cWriteAsync(SSD1306_I2C_ADDR, contrast_cmd, sizeof(contrast_cmd))) {
      s_last_contrast = target_contrast;
    }
    HalGpioSet(kHalPinDbgDisplay, kHalGpioLow);
    return;
  }

  // Dynamic heap String formatting (intentionally retained for Part 5 memory audit)
  String bright_line = String("Brightness: ") + String(brightness) + String("%");
  String out_line    = String("Output:     ") + String(is_output_on ? "ACTIVE" : "DISABLED");
  String state_line  = String("State:      ") + String(is_locked ? "LOCKED" : "READY");

#if DRV_SSD1306_DYNAMIC_HEAP_DEMO
  // Record a dynamic heap UI status snapshot on each user-driven state/brightness
  // change. Under sustained rapid encoder input, unbounded heap allocations
  // fragment and exhaust SRAM -> triggers FreeRTOS vApplicationMallocFailedHook().
  if (screen_mode != s_prev_mode || brightness != s_prev_brightness || is_locked != s_prev_locked) {
    s_prev_mode       = screen_mode;
    s_prev_brightness = brightness;
    s_prev_locked     = is_locked;
    s_audit_seq++;

    s_ui_status_log += String("[") + String(HalTimeMsGet()) + String("] ") + bright_line + String("\n");

    size_t free_heap = (size_t)rp2040.getFreeHeap();
    Serial.printf("[MEM] AuditSeq=%lu | HeapFree=%uB | pvPortMalloc(%u)...\r\n",
                  (unsigned long)s_audit_seq,
                  (unsigned)free_heap,
                  (unsigned)DRV_SSD1306_UI_AUDIT_CHUNK_LEN);
    Serial.flush();

    char *ui_snapshot = (char *)pvPortMalloc(DRV_SSD1306_UI_AUDIT_CHUNK_LEN);
    if (ui_snapshot != NULL) {
      strncpy(ui_snapshot, bright_line.c_str(), DRV_SSD1306_UI_AUDIT_CHUNK_LEN - 1u);
      ui_snapshot[DRV_SSD1306_UI_AUDIT_CHUNK_LEN - 1u] = '\0';
    } else {
      Serial.printf("[FATAL] pvPortMalloc(%u) returned NULL (HeapFree=%uB) -> vApplicationMallocFailedHook() HALT!\r\n",
                    (unsigned)DRV_SSD1306_UI_AUDIT_CHUNK_LEN,
                    (unsigned)rp2040.getFreeHeap());
      Serial.flush();
      taskDISABLE_INTERRUPTS();
      for (;;) {
      }
    }
  }
#endif

  canvas.fillScreen(0);
  canvas.setTextColor(1);

  if (screen_mode == 2) {
    canvas.setTextSize(2);
    canvas.setCursor(12, 0);
    canvas.println("! FAULT !");
    canvas.setTextSize(1);
    canvas.drawLine(0, 18, 127, 18, 1);
    canvas.setCursor(0, 24);
    canvas.println("OVER-TEMP / HARDWARE");
    canvas.setCursor(0, 36);
    canvas.println(String("BRIGHTNESS: ") + String(brightness) + String("%"));
    canvas.setCursor(0, 50);
    canvas.println("Press FAULT to clear");
  } else if (screen_mode == 1) {
    canvas.setTextSize(1);
    canvas.setCursor(0, 0);
    canvas.println("=== EDIT SETTINGS ===");
    canvas.drawLine(0, 10, 127, 10, 1);
    canvas.setCursor(0, 18);
    canvas.println("LED BRIGHTNESS:");
    canvas.setTextSize(2);
    canvas.setCursor(20, 32);
    canvas.println(String(brightness) + String("%"));
    canvas.setTextSize(1);
    canvas.setCursor(0, 52);
    canvas.println("Turn: Adj | SW: Exit");
  } else {
    canvas.setTextSize(1);
    canvas.setCursor(4, 0);
    canvas.println("SMART LED CONTROLLER");
    canvas.drawLine(0, 10, 127, 10, 1);
    canvas.setCursor(0, 16);
    canvas.println(out_line);
    canvas.setCursor(0, 28);
    canvas.println(bright_line);
    canvas.setCursor(0, 40);
    canvas.println(state_line);
    canvas.setCursor(0, 52);
    canvas.println("Click SW for Settings");
  }

  Ssd1306PackFramebuffer();
  HalI2cWriteAsync(SSD1306_I2C_ADDR, s_frame_packet, sizeof(s_frame_packet));

  HalGpioSet(kHalPinDbgDisplay, kHalGpioLow);
}

} // extern "C"
