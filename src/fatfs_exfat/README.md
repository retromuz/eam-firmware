# FatFs with exFAT

ESP-IDF's `fatfs` component (FatFs R0.15 plus Espressif's diskio and VFS layers), copied
unchanged from ESP-IDF 5.5 (`components/fatfs`, sources only). The Arduino core links a
prebuilt `libfatfs.a` compiled with exFAT off; these files are compiled into the firmware
instead, so their definitions are used and the prebuilt archive's are never pulled in.

exFAT itself is switched on by `scripts/exfat.py` (run before every build from
`platformio.ini`), which sets `FF_FS_EXFAT` to 1 in the Arduino package's `ffconf.h`. That
header is shared by these files, the SD library and the firmware, so they all agree on the
size of FatFs's structures. The headers are the package's own (identical to ESP-IDF 5.5's).

To update: copy the same ten `.c` files from the ESP-IDF version the Arduino core is built
on (see `versions.txt` in framework-arduinoespressif32-libs).

Licences: FatFs is ChaN's BSD-style licence (see `FATFS_LICENSE_README.txt`); the ESP-IDF
files are Apache-2.0 (see the SPDX header in each file).
