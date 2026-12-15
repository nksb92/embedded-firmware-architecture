# embedded-firmware-architecture

Reference Embedded C firmware and Wokwi testbed evolving a monolithic RP2040 Smart LED Controller sketch (`v0.1`) into a modular HAL, FSM, ISR Ring Buffer, DMA + PIO, and FreeRTOS architecture.

## Firmware Milestones

| Folder | Episode | Execution Model | Arduino IDE OS Setting |
| :--- | :--- | :--- | :--- |
| `firmware/v0.1_spaghetti_controller` | Part 1 | Single-file blocking superloop | `None` |
| `firmware/v0.2_layered_hal_controller` | Part 1 | 3-Layer HAL + encapsulated `static` drivers | `None` |
| `firmware/v0.3_fsm_events_controller` | Part 2 | Explicit FSM + Event Queue | `None` |
| `firmware/v0.4_isr_ring_buffer_controller` | Part 3 | Hardware GPIO ISRs + Lock-Free SPSC Ring Buffer | `None` |
| `firmware/v0.5a_cooperative_slicing_controller` | Part 4 (Act 1) | Cooperative 8-page SSD1306 slicing + non-blocking 50 Hz LEDs | `None` |
| `firmware/v0.5b_baremetal_dma_pio_controller` | Part 4 (Act 2) | Bare-metal RP2040 I2C0 DMA (`DREQ_I2C0_TX`) + WS2812B PIO | `None` |
| `firmware/v0.5_dma_rtos_controller` | Part 4 (Canonical) | FreeRTOS 3-task preemption + RP2040 I2C0 DMA + WS2812B PIO | `FreeRTOS SMP` |
| `firmware/v0.6_static_memory_controller` | Part 5 | Static RAM (`.bss` FreeRTOS + zero-heap OLED), stack watermarks & cooperative RP2040 Watchdog | `FreeRTOS SMP` |

## Hardware Pinout (Raspberry Pi Pico / RP2040)

- `GP4` / `GP5`: I2C0 SDA / SCL (SSD1306 128x64 OLED at `0x3C`)
- `GP10` / `GP11` / `GP12`: Rotary Encoder A / B / SW (internal pull-ups, GPIO IRQs)
- `GP13`: Emergency Fault Button (active-low, internal pull-up, GPIO IRQ)
- `GP15`: 8-pixel WS2812B RGB LED strip
- `GP18` (`D2`): Debug Display (`GPIO_DBG_DISPLAY`)
- `GP19` (`D3`): Debug LED (`GPIO_DBG_LED`)
- `GP20` (`D4`): Debug Input / ISR (`GPIO_DBG_INPUT`)
