// Pin map and tunables for the E46 dashboard ("ashtray") monitor, carrier board V2.5.
//
// V2.5 moved the SD card to the ESP32-P4's SDMMC slot 0 (4-bit, fixed pins GPIO39-44 -
// see the SD section), and the signals that were there to the card's old SPI pins:
// K-Line to GPIO27/28, PD I2C SCL to GPIO30, FUSB302 INT to GPIO9, display G4/G5 to
// GPIO24/25. For V2.4 and earlier boards (SD card in SPI mode) use the firmware from
// before that change (git history).
//
// Every pin below was read out of the schematic sheets in
// the carrier board's schematic (MCU, DISPLAY, CAN, K-Line_IBUS, POWER, USB-C PD). If your wiring differs, this is the only file that should need to change.
//
// MCU: an ESP32-P4 core module (U1, "PCBA-ESP32-P4-Core-A": ESP32-P4 + ESP32-C6
// co-processor, in-package PSRAM). Compared with the earlier ESP32-S3 board:
//  - ONE display: a 3.99" 400x960 IPS panel (ST7701S, 3-wire SPI for init + 16 parallel
//    RGB data lines) on a 40-pin FPC (FPC1), mounted landscape (960x400).
//  - TWO CAN transceivers (TCAN1044, U8 = CAN bus 1 / PT-CAN, U4 = CAN bus 2 / wideband
//    O2), both read by the ESP32-P4's own TWAI controllers (the P4 has three) - the
//    MCP2515 SPI CAN controller is gone.
//  - K-Line (U2) and I-Bus (U3) L9637D transceivers as before, on new pins.
//  - SD card slot (U15, 4-bit SDMMC on slot 0 - see the SD section), two push buttons
//    (BTN and BOOT, both usable as the page button once running).
//  - USB-C Power Delivery source port (U20): TPS55289 buck-boost (U18) makes VBUS
//    straight from the fused 12V rail in a single stage, FUSB302B (U6) is the PD PHY,
//    and this firmware is the PD policy engine - see pd_source.*.
//
// Pins that must not be repurposed: GPIO35 is the ESP32-P4 boot-mode strap (pulled up by
// R24, pulled low by the BOOT button); GPIO34/36/37/38 are also sampled as straps at
// reset (they only matter while GPIO35 is held low). GPIO36 (BTN) must be high to enter
// download mode - R29 pulls it up, so do not hold the page button while pressing BOOT.
// GPIO24/25 are the USB-Serial-JTAG pads and GPIO26/27 the USB OTG1.1 pads; selecting
// them as GPIOs releases them from the USB PHYs (done by the ESP-IDF GPIO driver).
//
// GPIO39..GPIO48 sit in a supply domain fed by the ESP32-P4's internal LDO output 4,
// which defaults to 1.8 V; the firmware raises it to 3.3 V first thing (IO_LDO_* below,
// io_power.*). On V2.5 that domain carries the SD card (GPIO39-44, 3.3 V card with
// pull-ups to 3V3_PERIPH) and display lines B0-B3 (GPIO45-48). Module pin 74 (C6_CHIP_PU) is the ESP32-C6's enable input, not a GPIO, and
// is left unconnected.
// Module facts are from VIEWE's PCBA-ESP32-P4-Core-A datasheet.
#pragma once

#include <Arduino.h>

// ---------------------------------------------------------------------------
// Supply for GPIO39..GPIO48 (module pin 58, ESP_LDO_VO4): ESP32-P4 internal LDO channel
// 4, 1.8 V at power-on. This board needs 3.3 V there - see io_power.h.
// ---------------------------------------------------------------------------
constexpr int IO_LDO_CHANNEL = 4;
constexpr int IO_LDO_VOLTAGE_MV = 3300;

// ---------------------------------------------------------------------------
// Board layout:
//   early layout (V2.5-V2.7, and V2.8 to 3 Dec 2026): display VSYNC on GPIO2, FUSB302B INT
//     on GPIO9, SD card detect on GPIO29 (10k pull-up R25, 100 nF C82 on V2.8);
//   touch-pad layout (8 Dec 2026 on - later V2.8 boards, V2.9 and V3.x): touch electrode on
//     GPIO2, display VSYNC on GPIO9, FUSB302B INT on GPIO29 (see "Touch pad" below).
// Firmware built for the wrong one shows backlight only (no VSYNC reaches the panel).
// The board revision set in display setup decides (board_detect.h); without one, or on
// V2.8, the firmware tells them apart at power-up (board_detect.cpp). Either way it sets
// BOARD_TOUCH_PAD; build with -DBOARD_TOUCH_PAD_FORCE=0 or =1 to skip both.
// ---------------------------------------------------------------------------
#ifndef BOARD_TOUCH_PAD_FORCE
#define BOARD_TOUCH_PAD_FORCE -1  // -1 = revision/detect, 0 = early layout, 1 = touch-pad layout
#endif
extern bool g_boardTouchPad;  // set by detectBoard() before anything uses the pins below
#define BOARD_TOUCH_PAD (g_boardTouchPad)
// Boards V2.2-V2.4 (before the SD card moved to 4-bit SDMMC at V2.5): the SD card in SPI
// mode on GPIO27/28/30/24, and K-Line, PD SCL / INT and display G4/G5 on GPIO39-44
// (see each below). Only set by the board revision in display setup (board_detect.h) -
// these boards can't be told apart by probing.
extern bool g_boardLegacy;
#define BOARD_LEGACY (g_boardLegacy)

// ---------------------------------------------------------------------------
// Display: 3.99" IPS, 400 (H) x 960 (V) native, Sitronix ST7701S driver IC, on FPC1.
// FPC1 pin -> signal -> GPIO, per the panel's pin table:
//   6 RST=23, 9 SDA=21, 10 SCK=20, 11 CS=22, 12 PCLK=0, 13 DE=3, 14 VS=2 (9 on
//   touch-pad boards), 15 HS=1,
//   16 DB0=GND, 17..21 DB1..5=GPIO48,47,46,45,8, 22..27 DB6..11=GPIO7,6,5,4,24,25,
//   28 DB12=GND, 29..33 DB13..17=GPIO13,12,11,10,53.
// ---------------------------------------------------------------------------
constexpr int LCD_RST_PIN = 23;
constexpr int LCD_SPI_SDA_PIN = 21;  // 3-wire SPI (9-bit) used only to initialise the ST7701S
constexpr int LCD_SPI_SCK_PIN = 20;
constexpr int LCD_SPI_CS_PIN = 22;
constexpr int LCD_PCLK_PIN = 0;
constexpr int LCD_DE_PIN = 3;
#define LCD_VSYNC_PIN (BOARD_TOUCH_PAD ? 9 : 2)  // confirmed: swapping VS/HS blanks the panel
constexpr int LCD_HSYNC_PIN = 1;

// Data bus. The panel has 18 data lines; the firmware draws in RGB565 and the board
// wires exactly the 16 it needs. The two least significant bits it does not use (DB0,
// blue, FPC1 pin 16 and DB12, red, FPC1 pin 28) are tied to GND on the board:
//
//   DB0        blue LSB   GND
//   DB1..DB5   blue       GPIO48,47,46,45,8
//   DB6..DB11  green      GPIO7,6,5,4,24,25
//   DB12       red LSB    GND
//   DB13..DB17 red        GPIO13,12,11,10,53
//
// The order is the ST7701S datasheet's 18-line mapping (red on DB17-12, green on DB11-6,
// blue on DB5-0, selected by MDT = 1 in st7701_init.h), taking the panel's "DB0-DB17"
// to be the IC's DB0-DB17. If red and blue still come out swapped, set the BGR bit in
// the 36h entry of st7701_init.h (0x00 -> 0x08) rather than re-ordering pins.
//
// LCD_DATA_PINS is in esp_lcd order: B0..B4, G0..G5, R0..R4.
//   48, 47, 46, 45, 8,     // B0..B4 -> DB1..DB5   (FPC1 pins 17..21)
//   7,  6,  5,  4,  24, 25, // G0..G5 -> DB6..DB11  (FPC1 pins 22..27; G4/G5 on 44/43 on V2.2-V2.4)
//   13, 12, 11, 10, 53,    // R0..R4 -> DB13..DB17 (FPC1 pins 29..33)
// (g_lcdDataPins in board_detect.cpp; detectBoard() moves G4/G5 on V2.2-V2.4 boards.)
extern int g_lcdDataPins[16];
#define LCD_DATA_PINS g_lcdDataPins

// Which display panel is fitted - one firmware drives both, chosen at start-up from the
// internal flash (display_config.cpp):
//   399 - BuyDisplay ER-TFT3.99-1, 3.99" 400x960
//   340 - Good Light GL34004C40 (also sold by Topwin, Guangxinwei, HZY), 3.4" 412x960.
//         Same ST7701S, 18-bit RGB bus and FPC signal pins as the 3.99".
// To set it: hold BOOT or the touch pad for DISPLAY_SETUP_HOLD_MS (20 s), then answer two
// questions on the USB serial console (make monitor): the panel, 399 or 340, then the
// rotation, 0 or 180 (Enter alone keeps either as it is); the board saves them and
// restarts. With
// the board revision, panel and rotation not all set in display setup on this board (a new
// board, or one coming from older firmware), nothing is guessed: the display stays off and
// the board asks over serial until they are (waitForDisplaySetup, display_config.h).
// EAM_PANEL_DEFAULT is only a placeholder until then; the display is never started with it. The two builds
// (e46-ashtray-p4 / -r3) differ only by ESP32-P4 chip revision.
constexpr uint16_t EAM_PANEL_DEFAULT = 340;
extern uint16_t g_eamPanel;  // 399 or 340, set by loadDisplayConfig() before the display starts
#define EAM_PANEL (g_eamPanel)
constexpr uint32_t DISPLAY_SETUP_HOLD_MS = 20000;
constexpr uint32_t DISPLAY_SETUP_TIMEOUT_MS = 120000;  // typing window after the hold

// Native panel geometry and the landscape coordinate system all drawing code uses. The
// drawing code, the pages, videos and photos are 960x400 on every panel: on the 3.4"
// (412 columns) the display driver centres that picture, leaving LCD_PANEL_PAD black
// lines above and below it (display_panel.cpp: rotateInto(), beginYuvFrame(), pixel()).
#define LCD_PANEL_WIDTH (static_cast<int16_t>(EAM_PANEL == 340 ? 412 : 400))
constexpr int16_t LCD_PANEL_HEIGHT = 960;
constexpr int16_t SCREEN_WIDTH = 960;
constexpr int16_t SCREEN_HEIGHT = 400;
#define LCD_PANEL_PAD (static_cast<int16_t>((LCD_PANEL_WIDTH - SCREEN_HEIGHT) / 2))  // >= 0
// The ST7701S cannot rotate by 90 degrees in hardware, so landscape is done in software
// when the frame is copied to the panel, either way up. Which one is kept in the internal
// flash with the panel (display setup: rotation 0 or 180); LCD_FLIP_180_DEFAULT (180) is
// used and saved when none is stored, as before this was a setting.
constexpr bool LCD_FLIP_180_DEFAULT = true;
extern bool g_lcdFlip180;  // set by loadDisplayConfig() before the display starts
#define LCD_FLIP_180 (g_lcdFlip180)

// RGB timing. The ST7701S runs in DE mode (see st7701_init.h), so the active area is
// framed by the DE signal and the porch lengths are not critical. These are typical
// values for 400x960 glass, not from a panel datasheet (the listing has none); adjust if
// the picture is shifted, torn or rolling. The vertical porches should match register
// C1h in st7701_init.h.
// Which ST7701S register table to send (st7701_init.h): 0 = the original placeholder,
// 1 = the 400x960 bar-panel sequence found online, 2 = BuyDisplay's own sequence for the
// ER-TFT3.99-1 (EAM_PANEL 399), 3 = Good Light's sequence for the GL34004C40 3.4"
// (EAM_PANEL 340). The timing below follows the selected table.
#define DISPLAY_INIT_VARIANT (static_cast<uint8_t>(EAM_PANEL == 340 ? 3 : 2))
// Variant 3: no RGB timing in the vendor files; the 3.99"'s horizontal timing (20/20/20)
// and VSYNC pulse (3), with the vertical porches its C1h sets (back 12, front 12). A frame
// is then (412 + 60) x (960 + 27) = 472 x 987 = 465,864 clocks: 13.976 MHz = 30.00 Hz.
// Variant 2 timing is BuyDisplay's ESP32 example (LCD.h / LCD.cpp, driving the panel from
// an LT768 at a 15 MHz pixel clock): H back/front/sync 20/20/20, V back/front/sync 20/12/3,
// both syncs active low, DE active high. With these porches a frame is 460 x 995 =
// 457,700 clocks, so the refresh rate is LCD_PCLK_HZ / 457700. 13.731 MHz = 30.00 Hz:
// one refresh per frame of a 30 fps video (make video's default), so every frame stays
// up for the same time. With 16 MHz (35 Hz) a 24 fps video judders - frames alternate
// between one and two refreshes. 24 MHz (52 Hz) made the picture slip (PSRAM bandwidth,
// see below). For 24 fps videos 21.97 MHz (48 Hz, two refreshes a frame) would also be
// even. Go lower if the picture shows noise, shimmer or shifted pixels.
#define LCD_PCLK_HZ (static_cast<uint32_t>(EAM_PANEL == 340 ? 13975920 : 13731000))
// Drive strength of the 16 RGB data lines and PCLK: 0 = weakest (~5 mA) .. 3 = strongest
// (~40 mA); -1 leaves the ESP-IDF default (2, ~20 mA). Weaker edges ring and couple less
// into neighbouring lines; stronger edges help a heavily loaded or long line reach its
// level in time. -1 is fine once LCD_PCLK_ACTIVE_NEG is right (it was the cause of the
// specks; changing the drive only moved them around).
constexpr int8_t LCD_DATA_DRIVE = -1;
#define LCD_HSYNC_PULSE (static_cast<uint16_t>(DISPLAY_INIT_VARIANT >= 2 ? 20 : DISPLAY_INIT_VARIANT == 1 ? 10 : 8))
#define LCD_HSYNC_BACK_PORCH (static_cast<uint16_t>(DISPLAY_INIT_VARIANT == 1 ? 30 : 20))
#define LCD_HSYNC_FRONT_PORCH (static_cast<uint16_t>(DISPLAY_INIT_VARIANT == 1 ? 50 : 20))
#define LCD_VSYNC_PULSE (static_cast<uint16_t>(DISPLAY_INIT_VARIANT >= 2 ? 3 : 2))
#define LCD_VSYNC_BACK_PORCH                                              \
  (static_cast<uint16_t>(DISPLAY_INIT_VARIANT == 3   ? 12                 \
                         : DISPLAY_INIT_VARIANT == 2 ? 20                 \
                         : DISPLAY_INIT_VARIANT == 1 ? 15                 \
                                                     : 16))
#define LCD_VSYNC_FRONT_PORCH \
  (static_cast<uint16_t>(DISPLAY_INIT_VARIANT >= 2 ? 12 : DISPLAY_INIT_VARIANT == 1 ? 17 : 16))
// Which PCLK edge the P4 changes the data on (esp_lcd pclk_active_neg: true = falling).
// Must be false with DISPLAY_INIT_VARIANT 2: BuyDisplay's init never writes C3h, and the
// panel as fitted then reads the data on the falling edge. With true, the data changed on
// the same edge the panel read it, so pixels where many bits change at once (colour
// steps in a gradient) were sometimes read half-changed: specks and contour lines,
// mostly the top red/blue bits dropping out, which leaves green. Clean with false, at any
// drive strength; slowing PCLK did not help, which is how this differs from a speed limit.
constexpr bool LCD_PCLK_ACTIVE_NEG = false;
// TEST: run the ST7701S in HV (sync) mode instead of DE mode - it then finds each line
// from HSYNC plus a fixed back porch and ignores DE. If the panel shows its first line on
// every line because it never sees DE go low between lines, this fixes it. The C3h
// back porches are taken from the timing above (pulse + back porch).
constexpr bool LCD_HV_MODE = false;
// Bounce buffers: 0 = the RGB DMA reads the PSRAM frame buffer directly (the ESP32-P4's
// AXI DMA has the bandwidth). Non-zero = that many panel lines per bounce buffer in
// internal RAM, refilled by the CPU from an interrupt; if that interrupt is ever late
// the DMA falls a line behind and the whole picture stays shifted (wrapped) until a
// reset - the ESP32-P4 driver cannot resynchronise it. Keep 0 unless there is a reason.
constexpr uint16_t LCD_BOUNCE_LINES = 0;
// Two panel frame buffers: each new frame is drawn into the one not on screen and shown
// from the next vertical sync, so the panel never shows a half-updated frame (no
// tearing). Costs a second 750 KB buffer in PSRAM.
constexpr bool LCD_DOUBLE_BUFFER = true;
// Picture that has slipped (shifted and wrapped round, "lost vsync"): when PSRAM is too
// busy for the display DMA for a moment - e.g. during video - the DMA and the panel's
// scan fall out of step and stay that way. Since LCD_PCLK_HZ went down from 24 to 15 MHz
// (less PSRAM bandwidth for the display DMA) it no longer happens. If it comes back:
// ESP-IDF's own fix (esp_lcd_rgb_panel_restart(), CONFIG_LCD_RGB_RESTART_IN_VSYNC) is
// compiled in for the ESP32-S3 only - on the P4 it does nothing - so the firmware can
// restart the RGB controller and its DMA from the top of the frame itself
// (esp_lcd_panel_reset() + esp_lcd_panel_init(); the ST7701S's own set-up is not touched)
// every LCD_RESYNC_INTERVAL_MS, so a slip lasts at most that long; each restart may show
// as one torn frame. 0 = off.
constexpr uint32_t LCD_RESYNC_INTERVAL_MS = 0;
// Rotate/copy each frame to the panel with the ESP32-P4's pixel-processing accelerator
// (PPA) instead of the CPU. Falls back to the CPU by itself if the PPA is unavailable.
constexpr bool LCD_USE_PPA = true;
// Screen redraw interval (33 ms = ~30 frames/s). Data still arrives at its own rate
// (SAMPLE_INTERVAL_MS for the DME). DISPLAY_SMOOTHING_MS > 0 makes gauges and numbers
// glide towards each new reading with that time constant; 0 (now) = they jump straight to
// it, showing exactly the latest reading.
constexpr uint32_t DISPLAY_FRAME_INTERVAL_MS = 33;
constexpr uint32_t DISPLAY_SMOOTHING_MS = 0;

// Backlight: SY7201 LED boost driver (U5), EN/PWM pin on GPIO26, held low by R27 (100k)
// until the firmware drives it, so the backlight stays off through reset. Active-high; PWM duty
// scales the LED current, whose full-scale value is set by R4: 0.2 V / 10 ohm = 20 mA.
// The SY7201 datasheet recommends an EN/PWM frequency above 20 kHz, so 25 kHz gives some
// margin while staying out of the audible range.
constexpr int LCD_BACKLIGHT_PIN = 26;
constexpr uint32_t BACKLIGHT_PWM_FREQ_HZ = 25000;
constexpr uint8_t BACKLIGHT_PWM_RESOLUTION_BITS = 8;
constexpr uint8_t BACKLIGHT_MIN_PERCENT = 2;  // never fully black, even at min dim
// Backlight ceiling while the SD card is shared over USB (usb_drive.h). With the car off
// the computer or phone powers the whole board through the programming port, so keep the
// biggest load down.
constexpr uint8_t USB_DRIVE_BACKLIGHT_PERCENT = 5;
// Programming-port USB speed (usb_speed.h). true = 12 Mbit/s full speed instead of the
// core's 480 Mbit/s high speed: the serial console still works the same and is far less
// sensitive to the USB routing, but the USB drive is limited to about 1 MB/s.
constexpr bool USB_FORCE_FULL_SPEED = false;
// How long the port stays off the bus while switching to full speed, so the host sees
// the device leave and come back.
constexpr uint32_t USB_RECONNECT_GAP_MS = 200;
// Used until/unless the I-Bus dimmer reading is valid.
constexpr uint8_t BACKLIGHT_FALLBACK_PERCENT = BACKLIGHT_MIN_PERCENT;

// USB drive speed (usb_drive.cpp). The computer sends at most 4 KB per request, and a
// card is far faster at long sequential writes than at many 4 KB ones:
//  - Writes are collected in two PSRAM buffers of USB_DRIVE_WRITE_BUFFER_KB. A full
//    buffer (or a jump to a different place on the card) goes to the card as one
//    multi-block write from a background task, while USB fills the other buffer.
//  - Data still in a buffer is written after USB_DRIVE_WRITE_FLUSH_MS without new writes,
//    before any read, on eject, and before the card goes back to the dashboard (including
//    when the cable is pulled - the data is still in RAM then). Losing power mid-copy can
//    lose up to that much of the copy, as with any USB stick.
//  - Sequential reads are read ahead USB_DRIVE_READ_AHEAD_KB at a time into two PSRAM
//    buffers: while USB sends one to the computer, a background task reads the next
//    block of the card into the other.
//  - A buffer is also written once it reaches a USB_DRIVE_WRITE_ALIGN_KB boundary on the
//    card, so long copies go to the card in whole, aligned blocks - SD cards erase and
//    program in "allocation units" of typically 4 MB and are fastest written that way.
//  - USB_DRIVE_SIDE_WRITES: the computer slips small writes elsewhere (file system
//    updates) into a long copy. Instead of cutting the buffer short at each one, up to
//    USB_DRIVE_SIDE_WRITE_MAX_KB in a row is written to the card on its own while the
//    buffer keeps filling. Never done for sectors still waiting in a buffer; a longer run
//    elsewhere is a new stream and starts a buffer of its own.
//  - USB_DRIVE_PRE_ERASE: before each multi-block write the card is told how many blocks
//    are coming (SD ACMD23, "set write block erase count"), so it can prepare them;
//    cards that don't use the hint just ignore it.
// USB_DRIVE_STATS shows the effect of each of these.
// Measured on a 32 GB card at 40 MHz (Dec 2026): the card writes at ~6.3 MB/s however it
// is fed - 1 MB or aligned 4 MB writes, with or without the pre-erase hint. Side writes
// made it slower (the USB task waits for the card during each one, so the host pauses
// and the card runs out of data), so they and the hint are off.
constexpr uint32_t USB_DRIVE_WRITE_BUFFER_KB = 1024;
constexpr uint32_t USB_DRIVE_WRITE_ALIGN_KB = 1024;  // 0 = no alignment; at most the buffer size
constexpr bool USB_DRIVE_SIDE_WRITES = false;
constexpr uint32_t USB_DRIVE_SIDE_WRITE_MAX_KB = 64;
constexpr bool USB_DRIVE_PRE_ERASE = false;
constexpr uint32_t USB_DRIVE_WRITE_FLUSH_MS = 100;
constexpr uint32_t USB_DRIVE_READ_AHEAD_KB = 256;
// Throughput report on serial every USB_DRIVE_STATS_INTERVAL_MS while the drive is busy:
// MB/s each way, how fast and how busy the card is while writing, why buffers were
// written (full / jump to another place / idle / forced by a read or eject), how long
// USB had to wait for a free buffer, and how much of the write time is data actually on
// the SPI bus (the rest is the card's busy time and driver overhead).
constexpr bool USB_DRIVE_STATS = false;
constexpr uint32_t USB_DRIVE_STATS_INTERVAL_MS = 5000;

// Video page (video_player.h): 960x400 MJPEG .avi files from the SD card's /videos folder,
// decoded by the P4's hardware JPEG decoder. Plays only while the car is stopped: vehicle
// speed from the DME (K-Line) or the instrument cluster (I-Bus) must be below
// VIDEO_STOPPED_BELOW_KMH. With neither bus reporting a speed (car off, bench) playback
// is allowed if VIDEO_ALLOW_WITHOUT_SPEED - set it false to require a confirmed stop
// (`make build VIDEO_ALLOW_WITHOUT_SPEED=0`, which passes -DEAM_VIDEO_ALLOW_WITHOUT_SPEED=0).
#ifndef EAM_VIDEO_ALLOW_WITHOUT_SPEED
#define EAM_VIDEO_ALLOW_WITHOUT_SPEED 1
#endif
static_assert(EAM_VIDEO_ALLOW_WITHOUT_SPEED == 0 || EAM_VIDEO_ALLOW_WITHOUT_SPEED == 1,
              "EAM_VIDEO_ALLOW_WITHOUT_SPEED must be 0 or 1");
constexpr float VIDEO_STOPPED_BELOW_KMH = 2.0f;
constexpr bool VIDEO_ALLOW_WITHOUT_SPEED = EAM_VIDEO_ALLOW_WITHOUT_SPEED != 0;
constexpr int VIDEO_FRAME_BUFFERS = 3;        // decoded frames buffered ahead (768 KB each, PSRAM)
constexpr size_t VIDEO_MAX_FRAME_KB = 512;    // largest compressed frame; bigger ones are skipped
constexpr uint32_t VIDEO_NAME_SHOW_MS = 4000;  // file name overlay after a video starts/resumes
constexpr bool VIDEO_SHOW_PROGRESS = true;     // thin progress line along the bottom edge
constexpr bool VIDEO_SHOW_REMAINING = true;    // time left, bottom right (from the AVI header)
// A film narrower than 960x400 (e.g. 16:9, which make video pads to 711 px wide) has black
// bars at the sides. true: fill them by repeating each row's edge pixel outwards. The bar
// width is measured from the frames (black from the edge) and is the width measured most
// often since the file was opened, so an odd frame can't move it; only bars of at least
// VIDEO_FILL_MIN_BAR_PX on both sides are filled. The edge pixel is taken
// VIDEO_FILL_INSET_PX inside the picture, past the soft JPEG edge.
constexpr bool VIDEO_FILL_SIDE_BARS = false;
constexpr uint16_t VIDEO_FILL_MIN_BAR_PX = 8;
constexpr uint16_t VIDEO_FILL_INSET_PX = 3;
// Byte order of the decoder's RGB565 output. If video colours come out wrong (blue faces,
// orange sky) while the gauges look right, flip this.
constexpr bool VIDEO_RGB_ORDER_BGR = true;

// H.264 TEST: the VIDEO page also plays raw H.264 streams (.h264 / .264, Annex B):
// Constrained Baseline profile, no sound, 960x400 - or smaller, scaled up by the PPA:
// 768x320 (x1.25), 480x200 (x2), 384x160 (x2.5). `make video IN=movie.mp4 H264=1
// [SIZE=768x320]` writes them.
// They are decoded in software by Espressif's tinyh264 (third_party/tinyh264) on the video
// task's core 0 - the P4's H.264 hardware is an encoder only - and converted to RGB565 by
// the PPA (below). To see how well the P4 copes: the stats line (VIDEO_H264_STATS_LOG) gives the
// time per frame of each step and the frame rate that leaves. No seeking: a resume
// point saved before power-off restarts the file (pausing on the page still resumes).
constexpr size_t VIDEO_H264_BUFFER_KB = 512;      // stream read-ahead (PSRAM) = largest frame
constexpr size_t VIDEO_H264_READ_KB = 128;        // most read from the card in one go
constexpr float VIDEO_H264_DEFAULT_FPS = 25.0f;   // when the stream doesn't give its rate
// true: the decoder runs a second task on core 1 for part of the work (deblocking) - faster,
// but it shares that core with loop() (display, buses, USB-C PD).
constexpr bool VIDEO_H264_DUAL_TASK = false;
constexpr uint32_t VIDEO_H264_DUAL_TASK_PRIORITY = 1;  // same as loop()
// true: H.264 stats every 5 s while a file plays, plus each file's stream details and the
// decoder set-up on the serial console. Off: only errors and "playing ..." lines.
constexpr bool VIDEO_H264_STATS_LOG = false;
// Each decoded picture is reshuffled into the P4's packed YUV420 and, when it is due, one
// PPA pass converts it to RGB565 and turns it onto the panel (without the PPA the CPU
// converts it).
//   - VIDEO_H264_PARALLEL_CONVERT: the reshuffle runs in its own task on core 1 while core 0
//     decodes the next picture; false = after each decode, on core 0.
//   - VIDEO_H264_SHUFFLE_DMA: the reshuffle writes into internal RAM and a DMA copies it
//     to PSRAM; false = the CPU writes PSRAM directly.
//   - VIDEO_H264_PPA_RGB_SWAP: flip if H.264 videos come out with red and blue swapped
//     (blue faces, orange sky) while MJPEG ones look right.
// scripts/tinyh264_iram.py also puts the decoder's busiest code in internal RAM.
constexpr bool VIDEO_H264_PARALLEL_CONVERT = true;
constexpr uint32_t VIDEO_H264_CONVERT_PRIORITY = 1;  // same as loop(), which shares core 1
constexpr bool VIDEO_H264_SHUFFLE_DMA = true;
constexpr bool VIDEO_H264_PPA_RGB_SWAP = false;

// Photos page (photo_slideshow.h): .jpg photos from the SD card's /photos folder, one every
// PHOTO_INTERVAL_MS, scaled to fit. The hardware decoder needs baseline JPEGs whose decoded
// size fits PHOTO_MAX_DECODE_MB (2 bytes per pixel: 6 MB is about 3 MP, e.g. 2048x1536);
// `make photos` converts anything bigger (phone photos), progressive JPEGs and PNGs.
// Uses the same stopped-car rule as the video page when PHOTOS_ONLY_WHEN_STOPPED.
constexpr uint32_t PHOTO_INTERVAL_MS = 8000;
constexpr size_t PHOTO_MAX_FILE_KB = 3072;   // largest photo file read
constexpr size_t PHOTO_MAX_DECODE_MB = 6;    // decoded-photo buffer (PSRAM)
constexpr bool PHOTOS_ONLY_WHEN_STOPPED = true;
// PHOTO_SCALE_WITH_PPA false: fit photos with a plain nearest-neighbour CPU scaler instead
// of the PPA. PHOTO_DEBUG_LOG prints each photo's size, sampling and scaler.
constexpr bool PHOTO_SCALE_WITH_PPA = true;
constexpr bool PHOTO_DEBUG_LOG = false;

// Both media pages read their folder and its subfolders (media_files.h), at most this many
// folders deep and this many files in all, so a huge card doesn't take long to list.
constexpr uint8_t MEDIA_MAX_DEPTH = 4;
constexpr size_t MEDIA_MAX_FILES = 2000;
// Read buffer for photo files. The file layer's default is 4 KB, which splits a file into
// many separate card reads, each with its own command and wait for the card; 64 KB makes
// it a few. Taken from the heap (PSRAM) while a file is open. (Video files are read
// through FatFs directly - whole sectors go straight into the frame buffer.)
constexpr size_t MEDIA_FILE_BUFFER_KB = 64;

// How long to hold the startup splash screen.
constexpr uint32_t SPLASH_DURATION_MS = 1000;

// Display bring-up aid: at power-on, show solid white, red, green, blue and black, then
// eight vertical and eight horizontal colour bars, each for DISPLAY_TEST_STEP_MS, before
// the splash screen. The serial log names each step. Set false once the panel is right.
constexpr bool DISPLAY_TEST_PATTERN = false;
constexpr uint32_t DISPLAY_TEST_STEP_MS = 3000;
// TEST: after the display starts (and after the test pattern, if on), fill the screen
// with 100% green (RGB565 0x07E0) and stay there forever - the rest of the firmware does
// not run. All six green data lines G0..G5 (GPIO7,6,5,4,44,43 -> FPC1 pins 22..27) then
// sit high during every visible pixel, red and blue stay low, so the lines can be
// measured with a meter (expect roughly 2.5-3 V average on each green line). USB upload
// still works in this mode.
constexpr bool DISPLAY_SOLID_GREEN_HOLD = false;

// ---------------------------------------------------------------------------
// K-Line (DS2) to the MSS54HP DME, via U2 (E-L9637D013TR). Module pins 46/47 (V2.5; it
// was on GPIO39/40 before).
// ---------------------------------------------------------------------------
constexpr int KLINE_UART_NUM = 1;
#define KLINE_TX_PIN (BOARD_LEGACY ? 40 : 27)
#define KLINE_RX_PIN (BOARD_LEGACY ? 39 : 28)
constexpr uint32_t KLINE_BAUD = 9600;
constexpr uint32_t KLINE_SERIAL_CONFIG = SERIAL_8E1;
// How long a DS2 request waits for each part of the DME's reply. A reply - even the 98-byte
// RAM read, about 110 ms on the wire - starts well within this; mss54_logger.py's 2 s
// made every poll with the ignition off hold loop() for up to 10 s.
constexpr uint32_t DS2_RESPONSE_TIMEOUT_MS = 500;
// The same for a KWP2000 reply (the DSC MK60): INPA's DSC_MK60.prg allows 1 s.
constexpr uint32_t KWP_RESPONSE_TIMEOUT_MS = 1000;
// While the DME doesn't answer (ignition off, K-Line not connected), it's asked again only
// this often instead of every sample.
constexpr uint32_t DS2_RETRY_WHEN_SILENT_MS = 3000;
// The DME needs a pause after its reply before the next request: sent straight after,
// requests now and then went unanswered. Measured from the end of the last reply.
constexpr uint32_t DS2_REQUEST_GAP_MS = 20;
// The quiet line before a request to any other unit on the K-Line (the phone's fault
// memory requests). INPA's description files ask for at least 25 ms for the DSC MK60 and
// the SMG (and 100 ms for the DME, which takes requests sooner).
constexpr uint32_t DIAG_REQUEST_GAP_MS = 50;
// A sample can fail now and then (no answer to one request). The DME only counts as gone
// (DME red, retried every DS2_RETRY_WHEN_SILENT_MS) after this many failed samples in a
// row; until then the next sample is tried straight away and the last readings stay.
constexpr uint8_t DS2_FAILS_BEFORE_SILENT = 3;
// K-Line timing summary in the log every this many ms while the DME answers (0 = off):
// samples per second, sample time (average / longest) and the time each DS2 request
// takes, e.g.
//   DS2 timing (10 s): 3.1 samples/s, sample avg 318 ms max 402 ms (wait between 0 ms) |
//   03: 9x avg 96 ms | 23: 9x avg 88 ms | RAM: 9x avg 131 ms
constexpr uint32_t DS2_TIMING_LOG_MS = 0;
constexpr uint8_t DME_ADDRESS = 0x12;
constexpr uint8_t DME_STATUS_OK = 0xA0;
// Diagnosis from the phone (diag_kline.h): fault memory is only cleared below this engine
// speed (i.e. with the engine stopped), and every request is logged when DIAG_KLINE_LOG.
constexpr float DIAG_CLEAR_MAX_RPM = 100.0f;
// The units reached over the K-Line (diag_kline.h); every other address goes over the
// I-Bus. The DME is DME_ADDRESS. The cluster is the gateway between OBD pin 8 and the
// K-Bus: it answers diagnosis on its own line (cluster pin 25, where the K-Line is
// connected now), not from the K-Bus.
constexpr uint8_t DIAG_GEARBOX_ADDRESS = 0x32;  // SMG / EGS
constexpr uint8_t DIAG_CLUSTER_ADDRESS = 0x80;
constexpr bool DIAG_KLINE_LOG = false;

// ---------------------------------------------------------------------------
// Vehicle I-Bus tap (dimmer sync + free IKE telemetry), via U3 (E-L9637D013TR). Module
// pins 56/57.
// GPIO37/38 are also the ESP32-P4's default UART0 TX/RX, and the ROM/bootloader prints
// its boot log on GPIO37 for a moment after every reset. GPIO37 is wired to the
// transceiver's RX output through R28 (1k), so nothing is sent onto the car's bus, and R28
// limits the current if I-Bus traffic pulls that output low during the log. The TX
// pin (GPIO38) is an input during boot and the transceiver's TX pull-up keeps the bus
// released until this firmware attaches UART2.
// ---------------------------------------------------------------------------
constexpr int IBUS_UART_NUM = 2;
constexpr int IBUS_TX_PIN = 38;
constexpr int IBUS_RX_PIN = 37;
constexpr uint32_t IBUS_BAUD = 9600;
constexpr uint32_t IBUS_SERIAL_CONFIG = SERIAL_8E1;

constexpr uint8_t IBUS_DEV_DIAG = 0x3F;  // address we transmit as (generic diagnostic tool)
constexpr uint8_t IBUS_DEV_LCM = 0xD0;   // Light Control Module
constexpr uint8_t IBUS_DEV_IKE = 0x80;   // Instrument Cluster Electronics
constexpr uint8_t IBUS_DEV_GLO = 0xBF;   // global broadcast address
constexpr uint8_t IBUS_DEV_GT = 0x3B;    // navigation computer (GT): clock settings are sent as from it

constexpr uint32_t IBUS_QUERY_INTERVAL_MS = 2000;
// Log every I-Bus reading (cluster speed/RPM, temperatures, time, date; the dimmer level
// when it changes). Off: only problems are logged (e.g. a clock text not understood).
constexpr bool IBUS_DATA_LOG_ENABLED = false;
// Battery voltage: the light module (LCM) measures it, and reports it in its reply to a
// diagnostic status request (0x0B from 0x3F): DATA[10] x LCM_BATTERY_VOLTS_PER_STEP +
// LCM_BATTERY_OFFSET_V. Slope fitted to a meter at the battery (0xAC = 12.35 V, 0xB0 =
// 12.67 V, ~0xBB = 13.31 V); offset set so it reads what the cluster shows in its test
// function 9.0 (0xC3 = 13.9 V there, 0.11 V above the meter fit). The cluster doesn't
// answer a diagnostic request on this bus, so its own reading can't be used. Asked for
// every IBUS_BATTERY_QUERY_MS while the car is
// awake; shown next to the clock, in red below/above the limits. (The DME has it too,
// block 03 byte 19 x 0.1 V, but reads ~0.15 V low: measured at its own supply.)
constexpr uint32_t IBUS_BATTERY_QUERY_MS = 5000;
constexpr uint8_t LCM_BATTERY_DATA_INDEX = 10;
constexpr float LCM_BATTERY_VOLTS_PER_STEP = 0.0606f;
constexpr float LCM_BATTERY_OFFSET_V = 2.08f;
constexpr uint32_t BATTERY_STALE_AFTER_MS = 15000;
constexpr float BATTERY_LOW_V = 11.8f;
constexpr float BATTERY_HIGH_V = 15.0f;
constexpr uint32_t IBUS_STALE_AFTER_MS = 6000;
// The cluster's temperature broadcast (ambient and coolant, 0x19) only comes about every
// 10-12 s (speed/RPM every ~2 s), so it gets a longer timeout before showing "--".
constexpr uint32_t IBUS_TEMP_STALE_AFTER_MS = 60000;
// The board only sends on the I-Bus (dimmer and clock requests) within this long of the
// last valid frame from the car. With the car asleep it never transmits, so it can't wake
// the cluster, radio and other modules (any traffic on the bus wakes them).
constexpr uint32_t IBUS_AWAKE_WINDOW_MS = 10000;
constexpr uint32_t IBUS_MIN_IDLE_MS = 6;
constexpr uint32_t IBUS_SEND_GAP_MS = 100;
// Diagnosis from the phone over the I/K-Bus (diag_kline.h): how long a body control unit
// may take to answer, and how many times the request is sent before giving up.
constexpr uint32_t IBUS_DIAG_TIMEOUT_MS = 400;
constexpr uint8_t IBUS_DIAG_TRIES = 2;  // minimum time between two of our own requests

// Dashboard clock (car_clock.*). The firmware asks the cluster for the time every
// IBUS_CLOCK_SYNC_INTERVAL_MS until it has seen the minute change (that fixes the
// seconds to within that interval), then every IBUS_CLOCK_QUERY_INTERVAL_MS. The date is
// re-read every IBUS_DATE_QUERY_INTERVAL_MS. Unanswered requests are repeated every
// IBUS_CLOCK_RETRY_INTERVAL_MS.
constexpr uint32_t IBUS_CLOCK_SYNC_INTERVAL_MS = 2000;
constexpr uint32_t IBUS_CLOCK_QUERY_INTERVAL_MS = 30000;
constexpr uint32_t IBUS_DATE_QUERY_INTERVAL_MS = 600000;
constexpr uint32_t IBUS_CLOCK_RETRY_INTERVAL_MS = 5000;
// The phone's clock (E46 Nav app, Bluetooth CLOCK) sets the board's clock, and the
// cluster's when its minute differs from the phone's by more than one: as the navigation
// computer sets it (IBusClient::setClusterClock()), sent at the start of a minute. If the
// cluster still differs afterwards, it is tried again only this much later. A cluster that
// never reports a date is set CLOCK_NO_DATE_AFTER_MS after the car is first heard.
constexpr bool CLOCK_FROM_PHONE = true;
constexpr uint32_t CLOCK_CLUSTER_RETRY_MS = 300000;
constexpr uint32_t CLOCK_NO_DATE_AFTER_MS = 30000;

// Raw LCM dimmer byte -> backlight percent mapping. Not yet calibrated against a real
// car - watch the serial log line "I-Bus dimmer raw=..." and adjust.
constexpr uint8_t IBUS_DIMMER_RAW_MIN = 0x01;  // darkest thumbwheel position on the car
constexpr uint8_t IBUS_DIMMER_RAW_MAX = 0xFF;
constexpr bool IBUS_DIMMER_INVERT = false;

// ---------------------------------------------------------------------------
// CAN bus 1: PT-CAN tap (engine torque), via U8 (TCAN1044AVDDFRQ1), TWAI controller 0.
// STB is pulled high (standby) by R17; firmware drives it low. Listen-only, always.
// ---------------------------------------------------------------------------
constexpr uint8_t CAN_CONTROLLER_ID = 0;
constexpr int CAN_TX_PIN = 32;
constexpr int CAN_RX_PIN = 33;
constexpr int CAN_STB_PIN = 34;
constexpr uint32_t CAN_BITRATE = 500000;

// Engine torque: DME1 (0x316) byte 1, the DME's torque after interventions as a percentage
// of its reference torque, 0.390625 % per step (seen on the car: 0x36 = 21 % at idle,
// 0 with the engine off). It is the DME's calculated (indicated) torque, so it includes
// the engine's own friction: expect ~60-80 Nm at idle.
// CAN_TORQUE_REF_NM is the 100 % point. Not confirmed: set to the S54's rated 365 Nm;
// if the full-throttle peak reads off from the engine's rated torque, scale this.
// CAN_TORQUE_ID 0x000 switches the torque page off.
constexpr uint32_t CAN_TORQUE_ID = 0x316;
constexpr uint8_t CAN_TORQUE_BYTE_OFFSET = 1;
constexpr bool CAN_TORQUE_IS_16BIT = false;
constexpr float CAN_TORQUE_REF_NM = 365.0f;
constexpr float CAN_TORQUE_SCALE = 0.390625f / 100.0f * CAN_TORQUE_REF_NM;  // raw * scale + offset = Nm
constexpr float CAN_TORQUE_OFFSET = 0.0f;

constexpr uint32_t CAN_STALE_AFTER_MS = 2000;
// DME1 (0x316): engine speed, bytes 2-3 low byte first / 6.4 (confirmed on the car). Every
// 10-20 ms, so it goes stale quickly; the RPM gauge then falls back to the DME's K-Line
// value, then the cluster's I-Bus broadcast.
constexpr uint32_t CAN_DME1_ID = 0x316;
// DME2 (0x329): coolant (byte 1 * 0.75 - 48) and accelerator pedal (byte 5, 0..254).
// DME4 (0x545): oil temperature (byte 4 - 48). Confirmed on the car; stale after
// CAN_STALE_AFTER_MS.
constexpr uint32_t CAN_DME2_ID = 0x329;
constexpr uint32_t CAN_DME4_ID = 0x545;
constexpr uint32_t CAN_RPM_STALE_AFTER_MS = 500;
// Logs every distinct arbitration ID/payload seen on either CAN bus (throttled per ID).
constexpr bool CAN_SNIFF_LOG_ENABLED = false;  // true: log every CAN ID seen (finding new messages)

// ---------------------------------------------------------------------------
// CAN bus 2: wideband O2 (14point7 Spartan 3), via U4 (TCAN1044AVDDFRQ1), TWAI
// controller 1. STB is pulled high by R1; firmware drives it low.
//
// WIDEBAND_LISTEN_ONLY keeps the earlier firmware's read-only behaviour. On a CAN bus,
// every frame has to be acknowledged by at least one other node: if this board is the
// ONLY other node on the Spartan 3's bus, nothing acknowledges its frames while this is
// true, and the Spartan 3 will keep retransmitting them. Set it to false in that case so
// this controller acknowledges (it still never sends frames of its own).
// ---------------------------------------------------------------------------
constexpr uint8_t WIDEBAND_CONTROLLER_ID = 1;
constexpr int WIDEBAND_TX_PIN = 50;
constexpr int WIDEBAND_RX_PIN = 51;
constexpr int WIDEBAND_STB_PIN = 52;
constexpr bool WIDEBAND_LISTEN_ONLY = true;

// Spartan 3 factory-default CAN profile (SETCANFORMAT0) - see README "Wideband O2".
constexpr uint32_t WIDEBAND_BITRATE = 500000;
constexpr uint32_t WIDEBAND_LAMBDA_ID = 0x400;
constexpr uint8_t WIDEBAND_LAMBDA_BYTE_OFFSET = 0;  // big-endian uint16, lambda x1000
constexpr float WIDEBAND_LAMBDA_SCALE = 0.001f;
constexpr float WIDEBAND_LAMBDA_OFFSET = 0.0f;
constexpr uint8_t WIDEBAND_TEMP_BYTE_OFFSET = 2;    // LSU temperature, raw * 10 = deg C
constexpr float WIDEBAND_TEMP_SCALE = 10.0f;
constexpr uint8_t WIDEBAND_STATUS_BYTE_OFFSET = 3;
constexpr uint8_t WIDEBAND_STATUS_VALID = 3;        // 3 = normal operation
constexpr uint32_t WIDEBAND_STALE_AFTER_MS = 2000;

// ---------------------------------------------------------------------------
// SD card (U15). Logging always starts OFF on every boot.
//
// V2.5: the card runs 4-bit on the ESP32-P4's SDMMC host, slot 0 (sd_card.*). Slot 0 has
// fixed pins and needs no pin settings: CLK GPIO43, CMD GPIO44, DAT0-DAT3 GPIO39-42
// (module pins 59-64). 10k pull-ups on CMD and DAT0-3 (R30-R34), card powered from
// 3V3_PERIPH. Slot 1 of the same controller is the ESP32-C6 link (Wi-Fi and Bluetooth,
// GPIO14-19); each side only starts and stops its own slot, so both work at once. Setting
// a slot up (at every mount attempt) must not overlap a transfer on the other one, so all
// SDMMC driver calls share one lock (src/sdmmc_lock.cpp).
//
// Card detect: on early V2.8 boards the socket's POL contact is on GPIO29 (10k pull-up R25, 100 nF C82),
// but the firmware doesn't use it - it proved unreliable. A card is found and lost only by
// talking to it (SdLogger's probe task, below). Touch-pad boards (BOARD_TOUCH_PAD) reuse
// GPIO29 for the FUSB302B interrupt instead.
// ---------------------------------------------------------------------------
// Card in / out, without the detect switch: a background task (SdLogger::probeLoop())
// every SD_PROBE_INTERVAL_MS tries to mount a card when none is mounted, and reads sector
// 0 of a mounted one - two failed reads in a row = taken out (logging stops, unmounted).
// Not while the card is shared over USB.
constexpr uint32_t SD_PROBE_INTERVAL_MS = 8000;
// V2.2-V2.4 boards (BOARD_LEGACY): the card in SPI mode on these pins (sd_card.cpp).
constexpr int SD_SPI_SCK_PIN = 27;
constexpr int SD_SPI_MOSI_PIN = 28;  // card CMD
constexpr int SD_SPI_MISO_PIN = 30;  // card DAT0
constexpr int SD_SPI_CS_PIN = 24;    // card DAT3 (a USB-Serial-JTAG pad: released first)
// Fastest SPI-mode clock. Above 20 MHz ESP-IDF's SPI-mode driver switches the card to
// high-speed mode, which failed with these boards' cards (the V2.4 firmware's notes), so
// the 40 MHz step of the speed ladder is skipped in SPI mode.
constexpr uint32_t SD_SPI_MAX_KHZ = 20000;
// With no card mounted, switching to the VIDEO or PHOTOS page, starting SD logging or a
// computer connecting over USB also tries straight away (SdLogger::tryMount()) rather
// than waiting for the probe - at most this often, as each try blocks for a moment.
constexpr uint32_t SD_TRY_MOUNT_INTERVAL_MS = 3000;
// Bus clock, kHz. The card is tried at SD_BUS_KHZ first (40 MHz: SD "high speed", about
// 20 MB/s on 4 lines; the card is switched to high-speed mode for it), then SD_BUS_MID_KHZ
// (20 MHz default speed), then SD_BUS_SLOW_KHZ. At each speed it must mount AND pass a
// read test (sectors spread over the card, each read twice; every transfer is CRC-checked
// by the host), otherwise the next slower speed is used. Errors later on (e.g. during a
// USB copy) also step it down. The speed in use is printed at mount ("SD: card present,
// ... 4-bit SDMMC at 40.0 MHz").
constexpr uint32_t SD_BUS_KHZ = 40000;
constexpr uint32_t SD_BUS_MID_KHZ = 20000;
constexpr uint32_t SD_BUS_SLOW_KHZ = 10000;
constexpr uint16_t SD_SPEED_TEST_SECTORS = 64;  // sectors read (twice each) per speed test
// true: the SDMMC driver's own error messages (e.g. CRC or timeout errors on a transfer)
// and other ESP-IDF / core errors go to the USB serial console. They normally go to UART0, which is not connected.
constexpr bool SD_DEBUG_LOG = false;
constexpr uint16_t SD_MAX_LOG_FILES = 9999;  // log_0001.csv .. log_9999.csv

// Breathing "logging" indicator (see pages.cpp's drawSdIndicator()), redrawn every frame.
constexpr uint32_t SD_BREATHE_PERIOD_MS = 1600;
constexpr float SD_BREATHE_MIN_BRIGHTNESS = 0.25f;

// ---------------------------------------------------------------------------
// Wi-Fi log download (wifi_portal.*). Long-press the button to open the settings overlay
// and select "Wi-Fi" there to turn the dashboard's own Wi-Fi
// network on or off; join it from a phone or laptop and
// open http://192.168.4.1 to download or delete log files. The password is a random
// 8-digit hex number made once and kept in flash ("New Wi-Fi password" in the settings
// overlay makes another). While Wi-Fi is on, the status row
// shows "WIFI E46DASH PW 3F9A07C2" until a device joins; then the password is replaced
// by the web page's address and "WIFI E46DASH 192.168.4.1" turns green.
// Wi-Fi goes through the module's ESP32-C6 (ESP-Hosted over SDIO). Its antenna output is
// module pin 2 by default: move the module's 0R link to the IPEX position and fit an
// IPEX 2.4 GHz antenna, otherwise the range is a few centimetres.
// ---------------------------------------------------------------------------
constexpr bool WIFI_PORTAL_ENABLED = true;  // false: the 5 s press does nothing
constexpr bool WIFI_START_ON_BOOT = false;  // Wi-Fi is off at power-on; true brings it up
constexpr const char *WIFI_AP_SSID = "E46DASH";
constexpr uint8_t WIFI_AP_CHANNEL = 6;
constexpr uint8_t WIFI_AP_MAX_CLIENTS = 2;
// P4 <-> C6 SDIO link, inside the module (not on its pads). Same as Espressif's
// reference design and the Arduino core's defaults; listed here so they are in one place.
constexpr int WIFI_C6_SDIO_CLK = 18;
constexpr int WIFI_C6_SDIO_CMD = 19;
constexpr int WIFI_C6_SDIO_D0 = 14;
constexpr int WIFI_C6_SDIO_D1 = 15;
constexpr int WIFI_C6_SDIO_D2 = 16;
constexpr int WIFI_C6_SDIO_D3 = 17;
constexpr int WIFI_C6_RESET = 54;
// Wi-Fi start-up diagnostics. true: when Wi-Fi is switched on, the Arduino core's and
// ESP-Hosted's own error messages (SDIO card init, C6 reset, transport errors) are copied
// to the USB serial console, along with the SDIO pins in use, how long the attempt took
// and, once the C6 answers, the ESP-Hosted version this firmware expects. Without it they
// go to UART0 (GPIO37/38), which is not connected. The libraries are built with errors
// only; for the core's info/warning lines too (e.g. the C6 firmware version check), add
// -DCORE_DEBUG_LEVEL=3 to build_flags in platformio.ini.
constexpr bool WIFI_DEBUG_LOG = false;

// ---------------------------------------------------------------------------
// Navigation page (nav_ble.*, docs/nav_ble_protocol.md): the phone app
// eam-app sends Google Maps' next turn over Bluetooth LE. Bluetooth goes
// through the ESP32-C6 like Wi-Fi (same ESP-Hosted firmware, make c6-flash), and both
// can be on at once.
// ---------------------------------------------------------------------------
constexpr bool NAV_BLE_ENABLED = true;               // false: no Bluetooth, NAV page idle
constexpr const char *NAV_BLE_NAME = "E46 Ashtray";  // the name the phone sees
// Switch to the NAV page when the phone says navigation has started (not while the
// settings overlay is open); it goes back to the previous page when navigation ends, or
// NAV_STALE_MS after the phone stops sending. A short press there goes back to that page
// too; while navigating, the button reaches NAV again after TORQUE.
constexpr bool NAV_SHOW_PAGE_ON_START = true;
// No update from the phone for this long while navigating: the page greys out the
// instruction (the app re-sends at least every 20 s).
constexpr uint32_t NAV_STALE_MS = 60000;
// Each manoeuvre and arrow received, to the USB serial console.
constexpr bool NAV_BLE_LOG = false;
// The route bar, whenever it changes: what the phone sent ("Nav route: ...") and how the
// NAV page laid it out ("Nav bar: ...", parts in pixels and the tracker).
constexpr bool NAV_ROUTE_LOG = true;
// Pairing (docs/nav_ble_protocol.md): only a paired phone can send directions. "Pair
// phone" in the settings overlay on the NAV page lets a new phone pair for this long; the
// dashboard shows the passkey to type in on the phone. Up to 3 phones stay paired (in the
// internal flash) until "Forget phones".
constexpr uint32_t NAV_PAIRING_WINDOW_MS = 120000;
// A connection that isn't from a paired phone (and no pairing going on) is dropped after
// this long, so a stranger's device can't keep the dashboard busy.
constexpr uint32_t NAV_UNPAIRED_DROP_MS = 60000;

// ---------------------------------------------------------------------------
// Touch pad (BOARD_TOUCH_PAD boards). The ESP32-P4's capacitive touch channels are fixed
// to GPIO2..GPIO15, and on early V2.8 boards every one of them is taken (display, FUSB302B INT on
// GPIO9, C6 link). The touch-pad board moves the FUSB302B INT to GPIO29 (the unused SD
// card-detect pin; R25, C82 and the socket's detect contact go - the firmware's internal
// pull-up holds INT), moves the display's VSYNC from GPIO2 to GPIO9 (one pulse per frame,
// and the RGB panel takes any GPIO), and puts the touch electrode on GPIO2 (module pin
// 5): a pad on the PCB, joined by a touch spring to copper tape inside the face plate's
// thin spot.
// The touch pad does the same jobs as the buttons (short/long press, hold-to-fill).
// ---------------------------------------------------------------------------
#define TOUCH_PAD_PIN (BOARD_TOUCH_PAD ? 2 : -1)
// A touch is a reading this many percent above the untouched level (a finger adds
// capacitance, which slows the charge cycles the ESP32-P4 counts, so the reading rises);
// it ends below half of that. The untouched level follows slow drift (temperature) while
// not touched, and follows a falling reading quickly - so a finger already on the spot at
// power-up only costs one touch. The plastic in front of the electrode keeps the change
// small - tune with the log below.
constexpr float TOUCH_THRESHOLD_PERCENT = 2.0f;
// A touch held longer than this is taken as something stuck on the spot (water, an
// object): the reading becomes the new untouched level and the pad works again.
constexpr uint32_t TOUCH_STUCK_MS = 60000;
// Untouched level: follows the reading with this time constant while not touched.
constexpr uint32_t TOUCH_BASELINE_TAU_MS = 4000;
// true: prints the touch reading, untouched level and change (%) every 200 ms to the USB
// serial console, to pick TOUCH_THRESHOLD_PERCENT (touch the spot, note the change, set
// the threshold to about half of it).
constexpr bool TOUCH_DEBUG_LOG = false;

// ---------------------------------------------------------------------------
// Buttons: BTN (GPIO36, 10k pull-up R29) and BOOT (GPIO35, 10k pull-up R24), both to GND,
// plus the internal pull-ups. Once the firmware is running both work the same way: a
// short press cycles pages, a long press (0.8-5 s, on release) opens the settings overlay
// (see below). RESET is separate and not read by the firmware.
// GPIO35 and GPIO36 are boot straps, sampled only at reset: holding BOOT while the board
// resets or powers up starts the ROM download mode instead of the firmware (black screen
// until the next reset). Set BOOT_BUTTON_PIN to -1 to ignore the BOOT button.
// ---------------------------------------------------------------------------
constexpr int BUTTON_PIN = 36;
constexpr int BOOT_BUTTON_PIN = 35;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 40;
constexpr uint32_t BUTTON_LONG_PRESS_MS = 800;
// Outside the overlay, a hold this long opens it while still held (like a long press).
constexpr uint32_t BUTTON_VERY_LONG_PRESS_MS = 5000;

// Settings overlay (main.cpp, drawn by pages.cpp's drawSettingsOverlay()). Opened by a
// long press on any page; while it is open the buttons drive it instead:
//   short press = highlight the next option (shown as an outline); holding the button
//   fills the outline from left to right and the option runs as soon as it is full
//   (BUTTON_LONG_PRESS_MS), without waiting for the release.
// Options: "Next video" / "Next photo" (VIDEO and PHOTOS pages only; skips and closes),
// "Overlays" (VIDEO and PHOTOS pages only; on-picture info on/off, see below),
// "SD logging" (start/stop CSV logging; "NO CARD" without a card), "Wi-Fi" (on/off),
// "Retro look" (pixel font + amber on/off, remembered in flash - RETRO_LOOK_DEFAULT) and
// "Exit". The first option is highlighted when it opens; after switching an option the highlight
// stays where it is (the new state shows on the right). It closes by itself after
// SETTINGS_TIMEOUT_MS without a press. A video or photo slideshow keeps playing under it
// (drawn on their frames); automatic page cycling waits while it is open.
constexpr uint32_t SETTINGS_TIMEOUT_MS = 20000;

// --- Firmware health (app_health.h) ---------------------------------------------------
// A new firmware is confirmed after running normally this long; a crash or restart before
// then goes back to the previous version.
constexpr uint32_t APP_CONFIRM_AFTER_MS = 30000;
// The serial log warns when free internal RAM drops below this (logInternalRam()).
constexpr size_t INTERNAL_RAM_WARN_BYTES = 48 * 1024;
// "Retro look" option: ON = the original look - the built-in pixel font and BMW amber as
// the main colour. OFF = smooth, anti-aliased text in the same character cells
// (src/smooth_font.h, made by tools/make_smooth_font.py; sizes 2, 3, 4, 6 and 9 - other
// sizes stay pixelated) and the modern cool white (COLOR_MODERN_MAIN / _DIM in ui.h).
// Status colours (green/red bus indicators, warning lights, graph series) stay as they
// are. The choice is saved in the internal flash (NVS, namespace "e46dash"); this is the
// setting before it has ever been changed.
constexpr bool RETRO_LOOK_DEFAULT = false;
// Retro look backlight bleed: the dashboard pages' background is a faint amber instead of
// black, like the backlight showing through the "black" of an E46 cluster or OBC display.
// Its strength, as a percentage of the amber (COLOR_CLASSIC_MAIN), follows the backlight
// between these two values: RETRO_BLEED_DIM_PERCENT at BACKLIGHT_MIN_PERCENT (night),
// RETRO_BLEED_BRIGHT_PERCENT at 100 %, so the glow fades with the dash lights as on the real
// thing (the backlight dims it further on top). 0 for both = black. Keep it well below
// COLOR_CLASSIC_DIM (about 27 %) so unlit segments still read as unlit. Photos and videos
// are not tinted.
constexpr uint8_t RETRO_BLEED_DIM_PERCENT = 5;
constexpr uint8_t RETRO_BLEED_BRIGHT_PERCENT = 20;
// "Overlays" option (VIDEO and PHOTOS pages only): ON = the file name, time left, progress
// line (and on PHOTOS the logging dot) on the picture; OFF = the picture alone (logging
// carries on, just without the dot). Saved in flash like the above; this is the setting before it has ever
// been changed.
constexpr bool MEDIA_OVERLAYS_DEFAULT = true;

// ---------------------------------------------------------------------------
// USB-C Power Delivery source port (U20).
//   U18 TPS55289: 12V FUSED -> VBUS (0.8-22V), I2C. MODE pin is pulled high (R7), which
//       selects I2C address 0x74. Output current is sensed across U9 (10 mOhm). EN/UVLO
//       comes from the R5/R6 divider on the 12 V rail, so the converter is powered as
//       soon as the car is, but its output stays off until the firmware sets OE.
//       EXTVCC is grounded, so the converter's VCC is supplied from the 5 V rail rather
//       than its internal regulator.
//   U6  FUSB302BMPX: PD PHY on CC1/CC2, I2C address 0x22, INT_N on GPIO9 (GPIO29 on
//       touch-pad boards, see BOARD_TOUCH_PAD).
// Both sit on one I2C bus (SDA=GPIO31, SCL=GPIO30, 4.7k pull-ups R11/R12). The
// TPS55289's FB/INT fault output is not connected to the MCU; its fault flags are polled
// over I2C instead.
// ---------------------------------------------------------------------------
constexpr int PD_I2C_SDA_PIN = 31;
#define PD_I2C_SCL_PIN (BOARD_LEGACY ? 41 : 30)
constexpr uint32_t PD_I2C_HZ = 100000;  // the PD traffic needs far less than 400 kHz; slower is more robust
// FUSB302B INT_N, active-low (open drain): GPIO9 on early V2.8 boards, GPIO29 on touch-pad boards
// (no pull-up on the board there; pd_source.cpp enables the internal one)
#define PD_FUSB_INT_PIN (BOARD_LEGACY ? 42 : BOARD_TOUCH_PAD ? 29 : 9)
constexpr uint8_t PD_FUSB302_I2C_ADDR = 0x22;
constexpr uint8_t PD_TPS55289_I2C_ADDR = 0x74;

// What the port offers. Fixed supplies only, at up to PD_MAX_CURRENT_MA (capped by
// PD_MAX_POWER_MW below) - 3 A needs no e-marked cable. Boosting 12 V to 20 V/3 A draws roughly 5.5 A from the car, more when
// the battery sags; trim this list if the 12 V feed or its fuse cannot carry that.
constexpr uint16_t PD_SOURCE_VOLTAGES_MV[] = {5000, 9000, 12000, 15000, 20000};
constexpr uint8_t PD_SOURCE_PDO_COUNT = sizeof(PD_SOURCE_VOLTAGES_MV) / sizeof(PD_SOURCE_VOLTAGES_MV[0]);
constexpr uint16_t PD_MAX_CURRENT_MA = 3000;
// Power cap for every profile, to keep the TPS55289 cool (it reached ~115 C at 20 V / 3 A
// from a 12 V supply on the bench, and one U18 failed after ~10 minutes at ~48 W inside
// the closed enclosure). Each profile offers the lower of PD_MAX_CURRENT_MA and
// PD_MAX_POWER_MW / its voltage: with 40 W and 3 A that is 3 A up to 12 V, 2.66 A at
// 15 V and 2 A at 20 V. The thermal limit (PD_THERMAL_*, below) lowers this budget
// while U18 is hot.
constexpr uint32_t PD_MAX_POWER_MW = 40000;
// Over-power cut-out: if the measured output power (converter set-point x measured
// current) stays above the power budget in force (PD_MAX_POWER_MW, or less while the
// thermal limit is active) + PD_OVER_POWER_MARGIN_PCT for PD_OVER_POWER_TRIP_MS, the
// output is switched off and stays off until the device is unplugged (the USB-C page
// shows it in red). After the budget is lowered the device gets PD_OVER_POWER_GRACE_MS to
// renegotiate before it is held to the new figure. Needs PD_CURRENT_SENSE_ENABLED.
constexpr uint8_t PD_OVER_POWER_MARGIN_PCT = 10;
constexpr uint32_t PD_OVER_POWER_TRIP_MS = 500;
constexpr uint32_t PD_OVER_POWER_GRACE_MS = 3000;
constexpr uint32_t PD_OVER_POWER_LIMIT_MW = PD_MAX_POWER_MW * (100u + PD_OVER_POWER_MARGIN_PCT) / 100u;
// Current offered at `millivolts` within a power budget (PDOs count in 10 mA).
constexpr uint16_t pdOfferMa(uint16_t millivolts, uint32_t budgetMw) {
  uint32_t byPower = budgetMw * 1000u / millivolts;  // mA
  byPower -= byPower % 10;
  return static_cast<uint16_t>(byPower < PD_MAX_CURRENT_MA ? byPower : PD_MAX_CURRENT_MA);
}
constexpr uint16_t pdProfileMaxMa(uint16_t millivolts) { return pdOfferMa(millivolts, PD_MAX_POWER_MW); }
// TPS55289 output current limit (hardware, 50 mA steps): PD_CURRENT_LIMIT_HEADROOM_PCT
// above what the active profile offers, never above PD_CURRENT_LIMIT_MAX_MA. The device
// is still told only the profile's current; the headroom is for its short peaks. With
// 10% a laptop booting on an empty battery kept hitting the limit (average ~1-2 A, peaks
// over 3 A): VBUS sagged, its charger backed off and retried every 1-2 s.
constexpr uint8_t PD_CURRENT_LIMIT_HEADROOM_PCT = 30;
constexpr uint16_t PD_CURRENT_LIMIT_MAX_MA = 3500;
constexpr uint16_t pdLimitMa(uint16_t millivolts, uint32_t budgetMw) {
  uint32_t limit = pdOfferMa(millivolts, budgetMw) * (100u + PD_CURRENT_LIMIT_HEADROOM_PCT) / 100u;
  return static_cast<uint16_t>(limit < PD_CURRENT_LIMIT_MAX_MA ? limit : PD_CURRENT_LIMIT_MAX_MA);
}
constexpr uint16_t pdCurrentLimitMa(uint16_t millivolts) { return pdLimitMa(millivolts, PD_MAX_POWER_MW); }
constexpr uint16_t PD_CURRENT_LIMIT_MA = pdCurrentLimitMa(5000);  // 5 V start-up
constexpr uint8_t PD_SENSE_RESISTOR_MOHM = 10;  // U9

// Thermal limit. A TMP1075 temperature sensor (address PD_TEMP_SENSOR_ADDR) sits on
// the PD I2C bus on the top side, over U18's thermal vias; it reads the board there, a
// little below U18's own temperature. Read every PD_TEMP_READ_MS and smoothed. Without
// the sensor (boards up to V2.8) the port simply runs at PD_MAX_POWER_MW.
//   - Each step lowers the power budget once the temperature reaches its aboveC; a step
//     is left again only PD_THERMAL_HYSTERESIS_C below that and after
//     PD_THERMAL_MIN_STEP_MS at the current level (each change interrupts charging for a
//     moment while the device renegotiates).
//   - A PD device is sent new Source_Capabilities with the lower budget and must request
//     again within it; a plain USB-C device gets a lower Type-C current advertisement
//     (3 A from 15 W, 1.5 A from 7.5 W, default USB power below).
//   - At PD_THERMAL_OFF_C the output switches off ("OVER TEMP"); the port starts again
//     once the temperature is back below PD_THERMAL_RESUME_C.
//   - A sensor that was found but stops answering limits the port to
//     PD_THERMAL_SENSOR_LOST_MW until it answers again.
constexpr uint8_t PD_TEMP_SENSOR_ADDR = 0x48;  // TMP1075, A0-A2 to GND
constexpr uint32_t PD_TEMP_READ_MS = 1000;
struct PdThermalStep {
  float aboveC;
  uint32_t budgetMw;
};
constexpr PdThermalStep PD_THERMAL_STEPS[] = {{80.0f, 30000}, {88.0f, 18000}, {95.0f, 10000}};
constexpr uint8_t PD_THERMAL_STEP_COUNT = sizeof(PD_THERMAL_STEPS) / sizeof(PD_THERMAL_STEPS[0]);
constexpr float PD_THERMAL_OFF_C = 100.0f;
constexpr float PD_THERMAL_RESUME_C = 80.0f;
constexpr float PD_THERMAL_HYSTERESIS_C = 5.0f;
constexpr uint32_t PD_THERMAL_MIN_STEP_MS = 20000;
constexpr uint32_t PD_THERMAL_SENSOR_LOST_MW = 18000;

// Output current measurement: the TPS55289's CDC pin puts out 20 x the voltage across
// the sense resistor (0.2 V per amp with 10 mOhm). It reaches GPIO49 (ADC2 channel 0)
// through an RC filter placed at the module (R14 1k in series, C13 100 nF to GND). Check the reading with nothing plugged in and put any offset in
// PD_CDC_OFFSET_MV; set PD_CURRENT_SENSE_ENABLED false to show "--" instead of a number.
constexpr bool PD_CURRENT_SENSE_ENABLED = true;
constexpr int PD_CDC_ADC_PIN = 49;
constexpr float PD_CDC_GAIN = 20.0f;
constexpr int16_t PD_CDC_OFFSET_MV = 0;

// ---------------------------------------------------------------------------
// Polling / refresh cadence - mirrors mss54_logger.py's defaults.
// ---------------------------------------------------------------------------
// The next DME sample starts this long after the last one started, or straight after it
// if it took longer: one sample (2-4 DS2 requests at 9600 baud) takes roughly 200-400 ms,
// so the K-Line runs flat out. (Was 700 ms, mss54_logger.py's default.)
constexpr uint32_t SAMPLE_INTERVAL_MS = 250;
// With no K-Line samples arriving (DME silent, DME link off), graphs and the SD log row
// still update this often.
constexpr uint32_t SAMPLE_IDLE_INTERVAL_MS = 700;
// Block 0x13 (vehicle speed, lambda integrators: the slowest request, a 94-byte reply) is
// read every this many samples on the DRIVELINE/VIDEO/PHOTOS pages (always when logging).
constexpr uint8_t DS2_BLOCK13_EVERY = 3;
// Pages that show no DME readings (TORQUE, USB-C, NAV; VIDEO/PHOTOS only need the speed)
// ask the DME only this often, instead of flat out.
constexpr uint32_t DS2_SLOW_PAGE_INTERVAL_MS = 2000;
constexpr uint8_t KNOCK_ADAPT_EVERY = 25;  // block 0x16 (slow, changes slowly): every ~6-10 s

// Pages, in button order: 0 engine, 1 driveline, 2 torque/power, 4 USB-C power, 5 video,
// 6 photos. 3 navigation is in the button order only while the phone navigates: it
// comes up by itself when navigation starts (or a phone pairs) and goes back to the page
// before it when that ends; it is never saved as the page to resume on. The page in flash is stored by these numbers; if you
// reorder them, bump PAGE_LAYOUT and map the old numbers in main.cpp's pageFromLayout().
constexpr uint8_t PAGE_COUNT = 7;
enum Page : uint8_t {
  PAGE_ENGINE = 0,
  PAGE_DRIVELINE = 1,
  PAGE_TORQUE = 2,
  PAGE_NAV = 3,     // turn-by-turn from the phone over Bluetooth LE (nav_ble.h)
  PAGE_USB_C = 4,
  PAGE_VIDEO = 5,   // video playback from the SD card (video_player.h)
  PAGE_PHOTOS = 6,  // photo slideshow from the SD card (photo_slideshow.h)
};
// Numbering of the pages above. 1: NAV last (up to this change); 2: NAV after TORQUE.
constexpr uint8_t PAGE_LAYOUT = 2;
// The page shown after power-on (the button and PAGE_AUTO_CYCLE move on from there).
constexpr Page DEFAULT_PAGE = PAGE_USB_C;
static_assert(DEFAULT_PAGE < PAGE_COUNT, "DEFAULT_PAGE must be one of the pages");
static_assert(DEFAULT_PAGE != PAGE_NAV, "the NAV page only comes up while navigating");
// Remember the page across power-off: the page shown is saved in the internal flash
// (NVS) once it has been on screen for PAGE_SAVE_DELAY_MS (clicking through the pages
// writes once), and at power-on the dashboard starts on that page instead of
// DEFAULT_PAGE. NVS spreads writes over its whole partition: even 100 page changes a day
// would take centuries to wear the flash.
constexpr bool PAGE_REMEMBER = true;
constexpr uint32_t PAGE_SAVE_DELAY_MS = 5000;
// The media pages remember more, on the SD card (it is about the card's files): the video playing and how far into it ("<file>.video" and
// "<seconds>.time", saved every VIDEO_RESUME_SAVE_MS while playing and when it pauses) and
// the photo shown ("<file>.photo"). Playback and the slideshow continue from there after
// power-off, and after the card comes back from a computer. See card_markers.h.
constexpr bool MEDIA_RESUME_ON_SD = true;
constexpr uint32_t VIDEO_RESUME_SAVE_MS = 10000;
// Every 5 s while a video plays: frames decoded / shown / skipped / dropped, card read
// speed, decode time, how far playback is behind its clock, and how often the main loop
// asks for a frame. For finding why playback stalls.
constexpr bool VIDEO_DEBUG_LOG = false;
// RPM gauge (page 0): the E46 M3 cluster's 0-9000 rpm scale, red from the S54's 8000 rpm
// redline.
constexpr float RPM_GAUGE_MAX = 9000.0f;
constexpr float RPM_REDLINE = 8000.0f;
// The M54 (MS43 DME): red from 6500 rpm, its limiter; no oil-temperature warm-up segments
// (the M54's cluster has no variable redline either).
constexpr float RPM_REDLINE_MS43 = 6500.0f;
// Warm-up lights, as on the E46 M3 tachometer: a ring of LED segments, RPM_LED_SEGMENT
// wide, from RPM_LED_START to the end of the scale, just outside the RPM gauge. The
// segments from RPM_REDLINE up are always red. Below that, the segments from the current
// oil-temperature limit up to RPM_REDLINE are lit amber; as the oil warms the limit rises
// and the amber segments go out one by one from the bottom. As on the real cluster the
// last amber segment (just below the red) never goes out. Segments below the limit are
// drawn dark (unlit).
// The limit is RPM_REDLINE_COLD at or below REDLINE_OIL_COLD_C, rising one segment at a
// time to RPM_LIMIT_WARM at REDLINE_OIL_WARM_C - with the values below, 4500 -> 7500 in
// six 500 rpm steps, about one per 12 C. The cluster works this out itself from the oil
// temperature (no bus carries it), so the firmware does the same from the DME's oil
// temperature. While the DME is not connected the oil temperature is unknown and all
// amber segments stay lit. false = no amber segments (red from RPM_REDLINE only).
constexpr bool RPM_REDLINE_FOLLOWS_OIL_TEMP = true;
constexpr float RPM_REDLINE_COLD = 4500.0f;
constexpr float RPM_LIMIT_WARM = 7500.0f;  // fully warm: one amber segment left, 7500-8000
constexpr float REDLINE_OIL_COLD_C = 20.0f;
constexpr float REDLINE_OIL_WARM_C = 90.0f;
constexpr float RPM_LED_START = 4000.0f;
constexpr float RPM_LED_SEGMENT = 500.0f;
// Demo / simulator mode: true = every page shows simulated readings (a repeating
// 40 s drive: idle, full-throttle pulls through four gears, cruise, coast; engine
// warming up; a phone charging on a 9 V USB-C PD contract) as if the DME, I-Bus,
// PT-CAN, wideband and USB-C port were all connected. The buses are not polled for
// display and "DEMO" is shown in red at the bottom right. The real USB-C port still runs
// normally from its own hardware. See demo_data.h.
constexpr bool DEMO_MODE = false;
// Automatic page cycling, for when the page button is not fitted or not wired: true =
// move to the next page every PAGE_AUTO_CYCLE_INTERVAL_MS. A button press still works
// and restarts the interval.
constexpr bool PAGE_AUTO_CYCLE = false;
constexpr uint32_t PAGE_AUTO_CYCLE_INTERVAL_MS = 60000;
