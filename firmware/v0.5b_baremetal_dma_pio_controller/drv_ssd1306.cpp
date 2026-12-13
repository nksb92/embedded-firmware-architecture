#include "drv_ssd1306.h"
#include "hal_interface.h"
#include <Adafruit_GFX.h>
#include <string.h>

// ============================================================================
// LAYER 2 (DRIVER): ASYNC DMA-BACKED SSD1306 OLED DRIVER
// Zero hardware registers or DMA channel numbers here — talks strictly to
// HalI2cIsBusy() and HalI2cWriteAsync().
// ============================================================================

#define SSD1306_I2C_ADDR  0x3C
#define SSD1306_WIDTH     128
#define SSD1306_HEIGHT    64
#define SSD1306_FB_BYTES  (SSD1306_WIDTH * (SSD1306_HEIGHT / 8))

static GFXcanvas1 canvas(SSD1306_WIDTH, SSD1306_HEIGHT);

// Static 1025-byte I2C data packet: [0x40 control byte] + [1024 GDDRAM bytes]
static uint8_t s_frame_packet[1 + SSD1306_FB_BYTES];
static uint8_t s_last_contrast = 0xCF;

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
    0x20, 0x00, // Horizontal Addressing Mode (auto-wraps col 0..127, page 0..7)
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

  // Lock column range (0..127) and page range (0..7) once in Horizontal Mode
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
  // Never overwrite the DMA transmit buffer while a prior transfer is active!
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

  // If contrast changed, fire a tiny 3-byte async command packet first;
  // the next render tick (once the 3-byte packet finishes) will stream the frame.
  if (target_contrast != s_last_contrast) {
    uint8_t contrast_cmd[3] = { 0x00, 0x81, target_contrast };
    if (HalI2cWriteAsync(SSD1306_I2C_ADDR, contrast_cmd, sizeof(contrast_cmd))) {
      s_last_contrast = target_contrast;
    }
    HalGpioSet(kHalPinDbgDisplay, kHalGpioLow);
    return;
  }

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
    canvas.print("BRIGHTNESS: ");
    canvas.print(brightness);
    canvas.println("%");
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
    canvas.print(brightness);
    canvas.println("%");
    canvas.setTextSize(1);
    canvas.setCursor(0, 52);
    canvas.println("Turn: Adj | SW: Exit");
  } else {
    canvas.setTextSize(1);
    canvas.setCursor(4, 0);
    canvas.println("SMART LED CONTROLLER");
    canvas.drawLine(0, 10, 127, 10, 1);
    canvas.setCursor(0, 16);
    canvas.print("Output:     ");
    canvas.println(is_output_on ? "ACTIVE" : "DISABLED");
    canvas.setCursor(0, 28);
    canvas.print("Brightness: ");
    canvas.print(brightness);
    canvas.println("%");
    canvas.setCursor(0, 40);
    canvas.print("State:      ");
    canvas.println(is_locked ? "LOCKED" : "READY");
    canvas.setCursor(0, 52);
    canvas.println("Click SW for Settings");
  }

  // Pack 1024-byte framebuffer and kick off autonomous I2C0 DMA transfer
  Ssd1306PackFramebuffer();
  HalI2cWriteAsync(SSD1306_I2C_ADDR, s_frame_packet, sizeof(s_frame_packet));

  HalGpioSet(kHalPinDbgDisplay, kHalGpioLow);
}

} // extern "C"
