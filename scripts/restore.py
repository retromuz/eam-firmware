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
powering it on (plugging in the USB cable) and keep holding it until writing starts, then
run this.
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


def wait_new_port(gone, timeout=12.0):
    """After a restart: waits for `gone` to disappear (up to 3 s), then for a port to show,
    and returns it (None if none comes). The ROM and the firmware use different port names."""
    deadline = time.time() + 3
    while time.time() < deadline and gone in D.usb_ports():
        time.sleep(0.1)
    deadline = time.time() + timeout
    while time.time() < deadline:
        ports = D.usb_ports()
        if ports:
            time.sleep(0.5)  # let it settle before esptool opens it
            return ports[0]
        time.sleep(0.1)
    return None


def enter_rom(port):
    """Asks the running firmware on `port` to restart into download mode; the ROM's port, or
    None."""
    if not D.touch_1200(port):
        return None
    D.log(f"Asked the firmware on {port} to restart into download mode...")
    return wait_new_port(port)


def find_rom(esptool, port, env):
    """(env, ROM port) ready for writing, or None.

    The ROM restarts the chip whenever its port is closed, so reading the chip revision
    (a separate esptool run) takes the board out of download mode again. So: the build is
    taken from the running firmware's USB name when it gives one (2.0.21 and later), with
    no revision check; otherwise the revision is read and the board is put back into
    download mode before writing."""
    ports = [port] if port else D.usb_ports()
    # 1. Running firmware that names its build: one restart into download mode, then write.
    for p in ports:
        named = env or D.running_env(p)
        if named:
            rom = enter_rom(p)
            if rom:
                return named, rom
    # 2. Read the revision: from a board already in download mode, or after asking it.
    found = None
    for p in ports:
        rev = D.probe(esptool, p)
        if rev:
            found = (rev, p)
            break
    if not found:
        for p in ports:
            rom = enter_rom(p)
            rev = D.probe(esptool, rom) if rom else None
            if rev:
                found = (rev, rom)
                break
    if not found:
        return None
    (major, minor), probed = found
    named = env or (D.ENV_V3 if major >= 3 else D.ENV_PRE_V3)
    D.log(f"ESP32-P4 revision v{major}.{minor} on {probed} -> {named}")
    # Closing the probe's port restarted the chip. BOOT still held: it comes back in
    # download mode on the same port. Otherwise the firmware starts and is asked again.
    back = wait_new_port(probed, timeout=15)
    if back is None:
        D.log("The board did not come back on USB after the revision check.")
        return None
    if back == probed:
        return named, back
    rom = enter_rom(back)
    return (named, rom) if rom else None


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    file, esptool = sys.argv[1], sys.argv[2]
    port = sys.argv[3] if len(sys.argv) > 3 and sys.argv[3] else None
    env = sys.argv[4] if len(sys.argv) > 4 and sys.argv[4] else None
    if not Path(file).is_file():
        sys.exit(f"No file {file} - download the latest from https://cnest.io/firmware/")
    # Checked before the board is touched: a bad file stops here.
    class C:  # make_release.verify's arguments
        pass
    c = C()
    c.pubkey, c.file = str(PUBKEY), file
    R.verify(c)  # exits if the signature or a hash is bad
    found = find_rom(esptool, port, env)
    if not found:
        D.log("No board answered in download mode. Unplug the USB cable, hold the BOOT button")
        D.log("on the board while plugging it back in, keep holding it until writing starts,")
        D.log("and run make restore again.")
        sys.exit(1)
    env, port = found
    D.log(f"Writing the {env} image on {port}")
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
