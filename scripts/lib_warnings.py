# PlatformIO post-build script: quiets compiler warnings in third-party libraries that
# this firmware can't fix at the source (they live in .pio/libdeps and are re-downloaded).
#
# GFX Library for Arduino compiles every display driver it has, including its MIPI-DSI
# panel driver (Arduino_ESP32DSIPanel.cpp), which this board doesn't use - the ST7701S is
# driven over the parallel RGB bus by src/display_panel.cpp. That file initialises
# ESP-IDF structs with values of a different type (uint32_t -> float, int16_t ->
# uint32_t), which GCC reports as -Wnarrowing. The flag below applies to that library
# only; the firmware's own sources keep every warning.
Import("env")  # noqa: F821 (provided by PlatformIO)

QUIET = {
    "GFX Library for Arduino": ["-Wno-narrowing"],
}

for builder in env.GetLibBuilders():  # noqa: F821
    flags = QUIET.get(builder.name)
    if flags:
        builder.env.Append(CCFLAGS=flags)
