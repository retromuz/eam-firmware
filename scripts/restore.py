#!/usr/bin/env python3
"""Puts CNEST's firmware back on a board over USB-C (`make restore FILE=...`).

Usage: restore.py FILE.eamfw ESPTOOL [PORT] [ENV]

For a board running a custom build (or one that no longer starts): takes a release file
from cnest.io/firmware, checks CNEST's signature on it (keys/firmware-signing-public.pem)
and the image's hash, and writes the image for this board's chip revision into the first
app slot (app0, 0x10000 in default_16MB.csv) with otadata blanked, so the board starts
from it. Nothing else is touched: the bootloader, the partition table and the saved
settings (display, pairing) stay as they are.

Download mode: if the firmware on the board is running, it is asked to restart into it
(1200 baud, as for `make upload`). If not, hold the BOOT button on the board while
powering it on (plugging in the USB cable), then run this.
"""
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import detect_env as D  # noqa: E402
import make_release as R  # noqa: E402

APP0 = 0x10000      # app0 in default_16MB.csv (platformio.ini: board_build.partitions)
OTADATA = 0xE000    # otadata, 0x2000 bytes: blank = start from app0
OTADATA_SIZE = 0x2000
PUBKEY = HERE.parent / "keys" / "firmware-signing-public.pem"


def find_rom(esptool, port):
    """(revision, port) of the chip in download mode, restarting the firmware into it if
    needed; None if nothing answers."""
    ports = [port] if port else D.usb_ports()
    for p in ports:
        rev = D.probe(esptool, p)
        if rev:
            return rev, p
    for p in ports:
        if not D.touch_1200(p):
            continue
        D.log(f"Asked the firmware on {p} to restart into download mode...")
        before = set(D.usb_ports())
        deadline = time.time() + 12
        time.sleep(1.0)
        while time.time() < deadline:
            now = D.usb_ports()
            for q in [q for q in now if q not in before] + [q for q in now if q in before]:
                rev = D.probe(esptool, q)
                if rev:
                    return rev, q
            time.sleep(0.5)
    return None


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    file, esptool = sys.argv[1], sys.argv[2]
    port = sys.argv[3] if len(sys.argv) > 3 and sys.argv[3] else None
    env = sys.argv[4] if len(sys.argv) > 4 and sys.argv[4] else None
    if not Path(file).is_file():
        sys.exit(f"No file {file} - download the latest from https://cnest.io/firmware/")
    found = find_rom(esptool, port)
    if not found:
        D.log("No board answered in download mode. Unplug the USB cable, hold the BOOT button")
        D.log("on the board while plugging it back in, let go, and run make restore again.")
        sys.exit(1)
    (major, minor), port = found
    env = env or (D.ENV_V3 if major >= 3 else D.ENV_PRE_V3)
    D.log(f"ESP32-P4 revision v{major}.{minor} on {port} -> {env}")
    with tempfile.TemporaryDirectory() as tmp:
        image = Path(tmp) / "app.bin"
        blank = Path(tmp) / "otadata.bin"

        class A:  # make_release.extract's arguments
            pass
        a = A()
        a.pubkey, a.file, a.env, a.out = str(PUBKEY), file, env, str(image)
        R.extract(a)  # exits if the signature or a hash is bad
        blank.write_bytes(b"\xff" * OTADATA_SIZE)
        # One esptool session: the ROM restarts the chip when its port is closed.
        cmd = [esptool, "--chip", "esp32p4", "--port", port, "--before", "no-reset",
               "--after", "hard-reset", "write-flash", hex(OTADATA), str(blank),
               hex(APP0), str(image)]
        D.log(" ".join(cmd))
        if subprocess.run(cmd).returncode:
            D.log("Writing failed. Put the board in download mode by hand (hold BOOT while")
            D.log("plugging in the USB cable) and run make restore again.")
            sys.exit(1)
    D.log("Done: the board restarts into CNEST's firmware. If it doesn't start, unplug and")
    D.log("replug the USB cable (or switch the ignition off and on).")


if __name__ == "__main__":
    main()
