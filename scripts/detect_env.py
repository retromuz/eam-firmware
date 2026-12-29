"""Picks the PlatformIO environment for the connected board from its ESP32-P4 revision.

Usage: python detect_env.py <port> <esptool>
Prints "<environment> <port>" on stdout (the port the board is on afterwards - port names
change between the firmware and the ROM); messages go to stderr. Exit status 1 if no
board could be identified.

The revision is read by esptool from the chip's ROM, so the board has to be in download
mode. If it is not, the running firmware is asked to restart into it the same way
PlatformIO does before an upload (open the port at 1200 baud, see src/upload_reset.cpp).
Closing the ROM's port afterwards restarts the chip (the ROM treats the port's control
lines as a reset), so the board can't be kept in download mode for the upload: this waits
for the board's port to come back, and PlatformIO's upload then puts it into download
mode again its usual way.

  revision v3.x and later -> e46-ashtray-p4-r3
  earlier revisions       -> e46-ashtray-p4
(platformio.ini explains why the two need different builds.)

Firmware from 2.0.21 on names its build in the USB port's product string
("EAM_e46-ashtray-p4", USB_PRODUCT in git_version.py; no spaces, for the build flag): then that is used, and the
board isn't restarted for the check.
"""
import glob
import re
import subprocess
import sys
import time

ENV_PRE_V3 = "e46-ashtray-p4"
ENV_V3 = "e46-ashtray-p4-r3"
REVISION = re.compile(r"ESP32-P4.*?revision v(\d+)\.(\d+)")


def log(msg):
    print(msg, file=sys.stderr, flush=True)


def usb_ports():
    return sorted(set(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*")))


def probe(esptool, port):
    """Revision (major, minor) if the chip on `port` answers in download mode, else None."""
    cmd = [esptool, "--port", port, "--before", "no-reset", "--after", "no-reset",
           "--connect-attempts", "1", "chip-id"]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.TimeoutExpired):
        return None
    m = REVISION.search(r.stdout + r.stderr)
    return (int(m.group(1)), int(m.group(2))) if m else None


def running_env(port):
    """The build named in the running firmware's USB product string, or None."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    for info in list_ports.comports():
        if info.device != port:
            continue
        m = re.search(r"EAM_(e46-ashtray-p4(?:-r3)?)\b", info.product or info.description or "")
        return m.group(1) if m else None
    return None


def touch_1200(port):
    try:
        import serial
        s = serial.Serial(port, 1200)
        s.close()
        return True
    except Exception as e:  # noqa: BLE001 - any failure just means no restart
        log(f"  could not open {port} at 1200 baud: {e}")
        return False


def main():
    port, esptool = (sys.argv[1] if len(sys.argv) > 1 else ""), sys.argv[2]
    env = running_env(port) if port else None
    if env in (ENV_PRE_V3, ENV_V3):
        log(f"The firmware on {port} is the {env} build - no chip check needed")
        print(env, port)
        return
    found = None
    if port:
        rev = probe(esptool, port)
        if rev:
            found = (rev, port)
        elif touch_1200(port):
            log(f"Asked the firmware on {port} to restart into download mode...")
            before = set(usb_ports())
            deadline = time.time() + 12
            time.sleep(1.0)
            while time.time() < deadline and not found:
                now = usb_ports()
                for p in [p for p in now if p not in before] + [p for p in now if p in before]:
                    rev = probe(esptool, p)
                    if rev:
                        found = (rev, p)
                        break
                else:
                    time.sleep(0.5)
    if not found:
        log("Could not read the ESP32-P4's revision. If the firmware on the board is not")
        log("running (no USB port, or it restarts in a loop), hold BOOT while plugging in")
        log("the USB cable and try again - or pass ENV=e46-ashtray-p4 / ENV=e46-ashtray-p4-r3.")
        sys.exit(1)
    (major, minor), p = found
    env = ENV_V3 if major >= 3 else ENV_PRE_V3
    log(f"ESP32-P4 revision v{major}.{minor} on {p} -> {env}")
    print(env, wait_for_board(p))


def wait_for_board(probed):
    """The port the board is on once it has restarted after the probe."""
    deadline = time.time() + 3
    while time.time() < deadline and probed in usb_ports():
        time.sleep(0.2)
    if probed in usb_ports():
        return probed  # it did not restart: still in download mode on the same port
    deadline = time.time() + 15
    while time.time() < deadline:
        ports = usb_ports()
        if ports:
            time.sleep(0.5)  # let it settle before PlatformIO opens it
            return ports[0]
        time.sleep(0.2)
    log("The board did not come back on USB after the revision check.")
    sys.exit(1)


if __name__ == "__main__":
    main()
