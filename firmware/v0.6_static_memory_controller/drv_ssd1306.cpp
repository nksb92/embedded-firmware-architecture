#include "drv_ssd1306.h"
#include "hal_interface.h"
#include <Adafruit_GFX.h>
#include <stdio.h>
#include <string.h>

// ============================================================================
// LAYER 2 (DRIVER): ZERO-HEAP ASYNC DMA SSD1306 OLED DRIVER (v0.6)
// - Replaces v0.5 dynamic Arduino String formatting and 4 KB pvPortMalloc()
//   snapshots with fixed stack char buffers (snprintf) and a compile-time
//   static telemetry ring buffer in .bss.
// - Note: GFXcanvas1 allocates its 1,024-byte backing buffer once in its C++
//   constructor at boot; zero dynamic heap allocations occur during runtime.
// ============================================================================

#define SSD1306_I2C_ADDR            0x3C
#define SSD1306_WIDTH               128
#define SSD1306_HEIGHT              64
#define SSD1306_FB_BYTES            (SSD1306_WIDTH * (SSD1306_HEIGHT / 8))

#define DRV_SSD1306_LINE_BUF_LEN    32u
#define DRV_SSD1306_AUDIT_RING_CAP  16u
#define DRV_SSD1306_AUDIT_RING_MASK (DRV_SSD1306_AUDIT_RING_CAP - 1u)

typedef struct {
  uint32_t timestamp_ms;
  uint8_t  screen_mode;
  int16_t  brightness;
  bool     is_locked;
  char     summary[DRV_SSD1306_LINE_BUF_LEN];
} UiAuditEntry;

typedef enum {
  kRenderPhaseCmd = 0,
  kRenderPhaseFrame
} Ssd1306RenderPhase;

static GFXcanvas1         canvas(SSD1306_WIDTH, SSD1306_HEIGHT);
static uint8_t            s_frame_packet[1 + SSD1306_FB_BYTES];
static Ssd1306RenderPhase s_render_phase = kRenderPhaseCmd;

// Fixed-capacity static ring buffer in .bss (overwrites oldest entry cleanly)
static UiAuditEntry s_audit_ring[DRV_SSD1306_AUDIT_RING_CAP];
static uint32_t     s_audit_write_seq = 0u;
static uint8_t      s_prev_mode       = 0xFF;
static int16_t      s_prev_brightness = -1;
static bool         s_prev_locked     = false;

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

static void AuditRingRecord(uint8_t screen_mode, int16_t brightness, bool is_locked, const char *summary) {
  UiAuditEntry *slot = &s_audit_ring[s_audit_write_seq & DRV_SSD1306_AUDIT_RING_MASK];
  slot->timestamp_ms = HalTimeMsGet();
  slot->screen_mode  = screen_mode;
  slot->brightness   = brightness;
  slot->is_locked    = is_locked;
  snprintf(slot->summary, sizeof(slot->summary), "%s", (summary != NULL) ? summary : "");
  s_audit_write_seq++;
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

  memset(s_audit_ring, 0, sizeof(s_audit_ring));
  s_audit_write_seq = 0u;
  s_prev_mode       = 0xFF;
  s_prev_brightness = -1;
  s_prev_locked     = false;

  canvas.fillScreen(0);
  Ssd1306PackFramebuffer();
  HalI2cWrite(SSD1306_I2C_ADDR, s_frame_packet, sizeof(s_frame_packet));
  s_render_phase = kRenderPhaseCmd;
}

void DrvSsd1306Render(uint8_t screen_mode, bool is_output_on, int16_t brightness, bool is_locked) {
  if (HalI2cIsBusy()) {
    return;
  }

  HalGpioSet(kHalPinDbgDisplay, kHalGpioHigh);

  // Phase 0: Re-anchor GDDRAM column/page window, display start line, and contrast
  // before every frame so any transient I2C error self-heals on the next refresh.
  if (s_render_phase == kRenderPhaseCmd) {
    uint8_t target_contrast = 0xCF;
    if (screen_mode == 2) {
      target_contrast = 0xFF;
    } else if (screen_mode == 1) {
      target_contrast = (uint8_t)(brightness * 255 / 100);
    }

    uint8_t cmd_pkt[] = {
      0x00,
      0x21, 0, SSD1306_WIDTH - 1,
      0x22, 0, (SSD1306_HEIGHT / 8) - 1,
      0x40,
      0x8D, 0x14,
      0xAF,
      0x81, target_contrast
    };
    if (HalI2cWriteAsync(SSD1306_I2C_ADDR, cmd_pkt, sizeof(cmd_pkt))) {
      s_render_phase = kRenderPhaseFrame;
    }
    HalGpioSet(kHalPinDbgDisplay, kHalGpioLow);
    return;
  }

  // Deterministic stack-allocated text buffers (zero heap churn)
  char bright_line[DRV_SSD1306_LINE_BUF_LEN];
  char out_line[DRV_SSD1306_LINE_BUF_LEN];
  char state_line[DRV_SSD1306_LINE_BUF_LEN];

  snprintf(bright_line, sizeof(bright_line), "Brightness: %d%%", (int)brightness);
  snprintf(out_line,    sizeof(out_line),    "Output:     %s", is_output_on ? "ACTIVE" : "DISABLED");
  snprintf(state_line,  sizeof(state_line),  "State:      %s", is_locked ? "LOCKED" : "READY");

  // Record UI transitions into the bounded static ring buffer (no malloc)
  if (screen_mode != s_prev_mode || brightness != s_prev_brightness || is_locked != s_prev_locked) {
    s_prev_mode       = screen_mode;
    s_prev_brightness = brightness;
    s_prev_locked     = is_locked;
    AuditRingRecord(screen_mode, brightness, is_locked, bright_line);
  }

  canvas.fillScreen(0);
  canvas.setTextColor(1);

  if (screen_mode == 2) {
    char fault_bright[DRV_SSD1306_LINE_BUF_LEN];
    snprintf(fault_bright, sizeof(fault_bright), "BRIGHTNESS: %d%%", (int)brightness);

    canvas.setTextSize(2);
    canvas.setCursor(12, 0);
    canvas.println("! FAULT !");
    canvas.setTextSize(1);
    canvas.drawLine(0, 18, 127, 18, 1);
    canvas.setCursor(0, 24);
    canvas.println("OVER-TEMP / HARDWARE");
    canvas.setCursor(0, 36);
    canvas.println(fault_bright);
    canvas.setCursor(0, 50);
    canvas.println("Press FAULT to clear");
  } else if (screen_mode == 1) {
    char edit_bright[DRV_SSD1306_LINE_BUF_LEN];
    snprintf(edit_bright, sizeof(edit_bright), "%d%%", (int)brightness);

    canvas.setTextSize(1);
    canvas.setCursor(0, 0);
    canvas.println("=== EDIT SETTINGS ===");
    canvas.drawLine(0, 10, 127, 10, 1);
    canvas.setCursor(0, 18);
    canvas.println("LED BRIGHTNESS:");
    canvas.setTextSize(2);
    canvas.setCursor(20, 32);
    canvas.println(edit_bright);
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
  if (HalI2cWriteAsync(SSD1306_I2C_ADDR, s_frame_packet, sizeof(s_frame_packet))) {
    s_render_phase = kRenderPhaseCmd;
  }

  HalGpioSet(kHalPinDbgDisplay, kHalGpioLow);
}

uint32_t DrvSsd1306AuditCountGet(void) {
  return s_audit_write_seq;
}

} // extern "C"
