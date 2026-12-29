# PlatformIO pre-build script: exFAT support for the SD card.
#
# The Arduino core links a prebuilt FatFs library (libfatfs.a) with exFAT off, and
# FF_FS_EXFAT is not a Kconfig option. The firmware compiles its own copy of ESP-IDF's
# FatFs sources instead (src/fatfs_exfat/), and this script sets FF_FS_EXFAT to 1 in the
# Arduino package's ffconf.h - the one header those sources, the SD library and the rest
# of the firmware all include, so they agree on the size of FatFs's structures.
# The edit is to the installed package and is redone after every package update.
import re
from pathlib import Path

Import("env")  # noqa: F821 (provided by PlatformIO)

platform = env.PioPlatform()  # noqa: F821
board = env.BoardConfig()  # noqa: F821
variant = board.get("build.chip_variant", "") or board.get("build.mcu", "")

DEFINE = re.compile(r"^(#define\s+FF_FS_EXFAT\s+)0\b", re.M)

libs_dir = platform.get_package_dir("framework-arduinoespressif32-libs")
header = Path(libs_dir or "", variant, "include", "fatfs", "src", "ffconf.h")

# src/fatfs_exfat/ is a copy of one ESP-IDF version's FatFs; the core's headers must be
# the same FatFs revision, or the build fails deep inside ff.c / vfs_fat.c.
REVISION = re.compile(r"FF_DEFINED\s*!?=?\s*(\d+)")
try:
    ours = REVISION.search((Path(env.subst("$PROJECT_DIR")) / "src" / "fatfs_exfat" / "ff.c")  # noqa: F821
                           .read_text(errors="replace")).group(1)
    core_text = (header.parent / "ff.h").read_text(errors="replace")
    theirs = re.search(r"#define\s+FF_DEFINED\s+(\d+)", core_text).group(1)
except (OSError, AttributeError):
    ours = theirs = None
if ours and theirs and ours != theirs:
    print("\nexFAT: ERROR - the installed Arduino core's FatFs (revision %s) is not the one in "
          "src/fatfs_exfat/ (revision %s).\nThe platform in platformio.ini is pinned to the "
          "tested release; if this computer has a different one installed, run:\n"
          "    pio pkg uninstall -g -p espressif32 && rm -rf .pio && pio run\n" % (theirs, ours))
    env.Exit(1)  # noqa: F821
try:
    text = header.read_text()
except OSError:
    print("exFAT: WARNING - %s not found, exFAT stays off" % header)
else:
    new, count = DEFINE.subn(lambda m: m.group(1) + "1", text)
    if count:
        header.write_text(new)
        print("exFAT: FF_FS_EXFAT = 1 in %s" % header)
