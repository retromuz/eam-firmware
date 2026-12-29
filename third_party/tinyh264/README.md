# tinyh264 (prebuilt H.264 software decoder)

The VIDEO page's H.264 test (`src/video_player.cpp`, `.h264` files) decodes with Espressif's
tinyh264, a software H.264 decoder derived from the Android/h264bsd decoder. The ESP32-P4 has
a hardware H.264 *encoder* only, so playback runs on the CPU.

Taken unchanged from [esp-h264-component](https://github.com/espressif/esp-h264-component)
v1.5.1 (commit 573ab96, `esp_h264/sw/libs/`), Apache License 2.0 (`LICENSE`):

| Folder             | Library for                          | PlatformIO build       |
|--------------------|--------------------------------------|------------------------|
| `esp32p4_less_v3/` | ESP32-P4 before v3.0 (`xesppie`)     | `e46-ashtray-p4`       |
| `esp32p4/`         | ESP32-P4 v3.x (`xesploop`, `xespv`)  | `e46-ashtray-p4-r3`    |
| `include/`         | `h264bsd_decoder.h`, `basetype.h`    | both                   |

`platformio.ini` links the right one per build. Firmware built for the other chip revision
does not start at all (see `platformio.ini`), so the two can't be mixed up at run time.

The firmware calls the decoder directly (`h264bsdAlloc` / `h264bsdDecode`), not through the
component's `esp_h264_dec_*` wrapper, which needs ESP-IDF's component build. What the
component build adds is done here by other means:
- **IRAM placement** (`ESP_H264_DECODER_IRAM`, the component's `linker.lf`):
  `scripts/tinyh264_iram.py` copies the library into the build folder with the busiest
  objects' code renamed to `.iram1.*` and their tables to `.dram1.*` (about 27 KB and 6 KB),
  so they run from internal RAM rather than from flash through the cache. Its
  `IRAM_OBJECTS` list says which; empty = the library as it is.
- **Dual-task decoding** (`ESP_H264_DUAL_TASK`): `VIDEO_H264_DUAL_TASK` in
  `src/board_config.h` sets the same option in `h264bsd_cfg_t`.

To update: copy the same three folders from a newer esp-h264-component release.
