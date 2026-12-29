# E46 Ashtray Monitor firmware

Firmware for the [E46 Ashtray Monitor](https://cnest.io) (EAM) by CNEST: a live-data
display that fits the ashtray slot of a BMW E46 M3. It drives one wide display (3.4"
412x960 or 3.99" 400x960), reads the car over four independent data sources
(K-Line/DS2 to the S54's MSS54HP DME, I-Bus, PT-CAN and a 14point7 Spartan 3 wideband O2
controller), logs to an SD card, and runs a USB-C Power Delivery charging port.
DS2 protocol and signal layout are ported from `mss54-logger/mss54_logger.py`.

It builds with PlatformIO for the ESP32-P4. The board's design files are not part of
this repository; the pin map below is everything the firmware needs to know about it.
The phone app, E46 Nav, is in [eam-app](https://github.com/retromuz/eam-app).

Release builds are signed. Your own builds flash over USB-C as usual (`make upload`),
but the unit's SD-card and phone updates only accept files signed with CNEST's key
(see "Firmware updates from the SD card").

## Pin map

All pins are defined in [`src/board_config.h`](src/board_config.h), read from the V2.5
schematic. V2.5 moved the SD card to SDMMC slot 0 (GPIO39-44) and K-Line, PD SCL / INT
and display G4/G5 to the card's old pins; V2.4 and earlier boards need the firmware from
before that change.

| Function | GPIO |
|---|---|
| LCD reset / SPI SDA / SPI SCK / SPI CS | 23 / 21 / 20 / 22 |
| LCD PCLK / DE / VSYNC / HSYNC | 0 / 3 / 2 / 1 |
| LCD data DB1-DB5 (blue), FPC1 pins 17-21 | 48, 47, 46, 45, 8 |
| LCD data DB6-DB11 (green), FPC1 pins 22-27 | 7, 6, 5, 4, 24, 25 |
| LCD data DB13-DB17 (red), FPC1 pins 29-33 | 13, 12, 11, 10, 53 |
| LCD backlight PWM (SY7201 EN/PWM) | 26 |
| K-Line TX / RX | 27 / 28 |
| I-Bus TX / RX | 38 / 37 |
| CAN bus 1 (PT-CAN) TXD / RXD / STB | 32 / 33 / 34 |
| CAN bus 2 (wideband) TXD / RXD / STB | 50 / 51 / 52 |
| SD CLK / CMD / DAT0-DAT3 (4-bit SDMMC, slot 0, fixed pins) | 43 / 44 / 39-42 |
| SD card detect switch (not used - unreliable) | 29 |
| ESP32-C6 SDIO CLK / CMD / D0-D3 / reset (inside the module) | 18 / 19 / 14-17 / 54 |
| Buttons (to GND): BTN / BOOT | 36 / 35 |
| PD I2C SDA / SCL (FUSB302B 0x22, TPS55289 0x74) | 31 / 30 |
| FUSB302B INT_N | 9 |
| TPS55289 CDC (output current, analog, ADC2 channel 0) | 49 |

The firmware draws in RGB565, so 16 of the panel's 18 data lines are driven; DB0 and
DB12 (FPC1 pins 16 and 28, the blue and red least significant bits) are tied to GND on
the board. The TPS55289's FB/INT fault output is not connected to the MCU; faults are polled
over I2C. GPIO35 is the ESP32-P4 boot strap (pulled up by R24, pulled low by the BOOT
button); it is only sampled at reset, so once the firmware runs the BOOT button works as a
second page button (`BOOT_BUTTON_PIN`). Holding BOOT through a reset or power-up enters
download mode instead.

**GPIO39-48 supply.** On this module those pins are powered from the ESP32-P4's internal
LDO output 4 (`ESP_LDO_VO4`), which is 1.8 V at power-on. The SD card (39-44) and four
display data lines (45-48) are on them and need 3.3 V, so `setIoSupplyVoltage()` in [`src/io_power.cpp`](src/io_power.cpp) raises the LDO
to 3.3 V as the first step of `setup()`.

## What it does

- Polls the DME over DS2 (9600 8E1) in its own task, reading only the blocks the current
  page needs, as fast as the K-Line allows (`SAMPLE_INTERVAL_MS` 250 ms; a sample takes
  roughly 250-450 ms, most of it the DME's ~70-100 ms reaction time per request). The slow
  block 0x13 (vehicle speed, lambda) is read every `DS2_BLOCK13_EVERY` (3) samples, the knock
  block every `KNOCK_ADAPT_EVERY`. Only ENGINE and DRIVELINE poll flat out; VIDEO/PHOTOS read
  block 0x13 (speed) and TORQUE/USB-C/NAV block 0x03 (DME status) every 2 s
  (`DS2_SLOW_PAGE_INTERVAL_MS`). SD logging reads every block every sample. Set `DS2_TIMING_LOG_MS` (e.g. 10000) for a `DS2 timing`
  line with the rate every 10 s; it is off (0) by default. The screen, buttons and other buses never wait for the DME.
- Passively listens to the I-Bus, PT-CAN and the wideband CAN bus.
- Runs the USB-C PD port in its own task (see below).
- Renders four dashboard pages, a navigation page, a video page and a photo slideshow on the 960x400 screen, cycled with a short button press. Every page
  has a status row on top (page name, the car's clock, `DME` `CAN` `IBUS` `O2` in green/red, `REC` while
  logging, `USB DRIVE` / `WIFI` while the card is shared or someone is on the Wi-Fi), gauges on the left half, a scrolling graph on the right half and a USB-C
  strip along the bottom showing the charging port's **voltage, current and power**:
  - **ENGINE** - RPM (falls back to the I-Bus broadcast, shown as `RPM*`, if the K-Line
    is down) and MAP gauges; coolant, oil, intake-air and ambient temperatures; knock
    retard per cylinder and average knock adaptation.
  - **DRIVELINE** - speed, throttle actual/target, pedal and lambda-integrator bars, an
    I-Bus speed/RPM cross-check; VANOS actual-vs-target graph.
  - **TORQUE** - engine torque (Nm, PT-CAN) and derived power (PS). Shows "NO SIGNAL"
    until `CAN_TORQUE_ID` is set and the bus is live.
  - **NAV** - Google Maps' next turn from the phone over Bluetooth LE (see "Navigation
    page" below).
  - **USB-C POWER** - the charging port in large type: volts, amps, watts, negotiation
    state, what the port offers and any converter fault.
  - **VIDEO** - plays videos from the SD card full-screen, only while the car is stopped
    (see "Video page" below).
  - **PHOTOS** - a slideshow of photos from the SD card (see "Photos page" below).
- The button (BTN or BOOT - both do the same): short press = next page; press for 0.8-5 s
  and release = settings overlay.
- Settings overlay: short press = highlight the next option (an outline); hold the button
  and the outline fills from left to right - the option runs as soon as it is full
  (0.8 s), no need to let go. Options: **Next video** / **Next photo** (VIDEO and PHOTOS pages
  only; skips and closes), **Overlays** (VIDEO and PHOTOS pages only: the file name, time
  left and progress line, and on the PHOTOS page the logging dot, on/off; remembered in flash),
  **SD logging** (on/off, state shown on the right; the highlight stays on the option),
  **DME link (K-Line)** (OFF = the board stops polling the DME and leaves the K-Line idle,
  so a diagnostic tester on the OBD port can talk to the DME; the status row shows
  DME OFF; remembered in flash until switched back ON), **Phone >** and **Wi-Fi >** (sub-menus, below), **Retro look** (ON = the original pixel
  font in BMW amber, OFF = smooth anti-aliased text in the same places and a modern cool
  white; remembered in the internal flash across power-offs; OFF until first changed), **Units >**, **About >** and **Exit**.
  - **Phone >** (the row shows CONNECTED, PAIRING or how many phones are paired): **Pair
    phone** (opens pairing for 2 minutes and shows the NAV page with the passkey; see
    "Navigation page"), **Forget phones**, **< Back**.
  - **Wi-Fi >**: **Wi-Fi** on/off, **New Wi-Fi password** (see "Downloading logs over
    Wi-Fi"), **< Back**.
  - **Units >** (the row shows the units in use, e.g. C, KM/H): **Temperature** C or F,
    **Speed** KM/H or MPH, each switched with a long press and kept in flash (C and KM/H
    until first changed), **< Back**. Only what the pages show changes (`src/units.h`):
    the SD card log and the phone link stay in deg C and km/h, and the NAV page's distances
    come from the phone in its own units.
  - **About >**: **Product** (E46 Ashtray Monitor), **Firmware** (version and the git
    commit's short hash, with `-dirty` if the firmware's files had uncommitted changes when
    it was built; see "Firmware updates from the SD card"), **Display** (the panel set
    in flash), **Board** (the revision set in display setup, e.g. V2.3), **Website** (cnest.io), **Check SD card for update**, **< Back**. The boot log's first line
    shows the same version.

  The first option is highlighted when it
  opens. It closes by itself after
  20 s without a press (`SETTINGS_TIMEOUT_MS`); a video or slideshow keeps playing
  underneath.
- Remembers the page it was on across power-off, in the internal flash: saved once a page
  has been on screen for 5 s (`PAGE_SAVE_DELAY_MS`), so clicking through the pages writes
  once. No page saved yet: `DEFAULT_PAGE`. Off with `PAGE_REMEMBER`. (Earlier firmware
  kept it on the SD card as `.4.page`; that file is read once at the first boot and can
  then be deleted.)
- Remembers where the media pages were, as empty hidden files (leading dot; Cmd-Shift-.
  shows them in Finder) in the SD card's root with the setting in the name
  ([`src/card_markers.h`](src/card_markers.h)):

  | File | Meaning |
  |---|---|
  | `.Trip%2Fclip.avi.video` | video playing, path below `/videos` (`/` written as `%2F`) |
  | `.754.time` | seconds into that video (saved every 10 s while playing, and on pause) |
  | `.IMG_0012.jpg.photo` | photo shown, path below `/photos` |

  At power-on, after a card is inserted, and when the card comes back from a computer
  (USB drive), it continues the video from that time (using the file's AVI index) or the
  slideshow from that photo. Rename or delete the files on a computer to change where it
  starts. No card, or no files: the first video / photo. Off with `MEDIA_RESUME_ON_SD`.
- Runs its own Wi-Fi network (off by default) with a page for downloading and deleting
  log files.
- Sets its own clock from the car's dashboard clock over the I-Bus, for the status row,
  log file names, a `time` column in the logs and the files' dates.

The look is unchanged: amber on black in the style of period BMW tuner clusters, accent
blue for derived values. Colours are defined in [`src/ui.h`](src/ui.h).

### Sample screens

These are drawn by the firmware's own page code ([`src/pages.cpp`](src/pages.cpp),
[`src/ui.cpp`](src/ui.cpp)) and the real Arduino_GFX library, run on a computer with
made-up values instead of the car, so the layout, fonts and colours match the
960x400 screen pixel for pixel.

**ENGINE**, logging to the SD card (`REC` in the status row, filled amber dot in the
corner). The car's clock is next to the page name:

![ENGINE page](docs/images/screens/01-engine.png)

**DRIVELINE**, Wi-Fi just switched on: the status row shows the network name and this
power-on's password until a phone or laptop joins:

![DRIVELINE page, Wi-Fi waiting for a device](docs/images/screens/02-driveline-wifi-waiting.png)

**TORQUE**, a phone has joined: the password is replaced by the web page's address and
the Wi-Fi segment turns green:

![TORQUE page, a device joined the Wi-Fi](docs/images/screens/03-torque-wifi-joined.png)

**USB-C POWER**, 20 V PD contract, the SD card shared with a computer over USB
(`USB DRIVE`; the dot is an outline because logging is paused):

![USB-C POWER page, card shared over USB](docs/images/screens/04-usbc-power-usb-drive.png)

**TORQUE** with PT-CAN not connected (`CAN` red):

![TORQUE page, no CAN signal](docs/images/screens/05-torque-no-signal.png)

To redraw them after changing the pages, run `make screens` (needs g++, Python 3 with
Pillow, and one firmware build so the GFX library is downloaded). The scenes and their
values are in [`tools/screens/render.cpp`](tools/screens/render.cpp). The older mock-ups
directly in `docs/images/` show the previous dual-display layout.

## USB-C Power Delivery port

[`src/pd_source.cpp`](src/pd_source.cpp) is a USB PD source (revision 2.0 messaging,
fixed supplies only) built on two small drivers, [`fusb302.cpp`](src/fusb302.cpp) and
[`tps55289.cpp`](src/tps55289.cpp).

- **Nothing plugged in:** VBUS is off and discharged. The FUSB302B hunts for a sink with
  a pull-up that advertises 3 A.
- **Device attached:** VBUS comes up at 5 V, then the port advertises
  `PD_SOURCE_VOLTAGES_MV` (default 5, 9, 12, 15, 20 V) at `PD_MAX_CURRENT_MA` (3 A - no
  e-marked cable needed). When the device requests one, the firmware accepts, moves the
  TPS55289 to that voltage and sends PS_RDY.
- **Device without PD:** it just gets 5 V.
- **Unplug, Hard Reset or converter fault (short circuit / over-voltage):** VBUS goes
  back to 0 V. After a fault the port retries about every 2 s.
- The TPS55289's own current limit is set to `PD_CURRENT_LIMIT_MA` (3.3 A).

PD needs replies within tens of milliseconds, so this runs in a FreeRTOS task above the
Arduino loop; the rest of the firmware only reads a snapshot (`PdSource::status()`).

**What the screen shows.** *Voltage* is the level the converter has been set to, not a
measurement - the board has no VBUS ADC. *Current* is measured: the TPS55289's CDC pin
outputs 20x the voltage across the 10 mOhm sense resistor (0.2 V per amp), read on
GPIO49. *Power* is their product.

**12 V budget.** The port is capped at 40 W (`PD_MAX_POWER_MW`): 3 A up to 12 V, 2.66 A
at 15 V, 2 A at 20 V. From a 12 V rail that is roughly 3.7 A in, more when the battery
sags. (It was 50 W; a TPS55289 failed after about 10 minutes near 48 W inside the closed
enclosure.) Remove entries from `PD_SOURCE_VOLTAGES_MV` if the feed or its
fuse cannot carry that.

Not implemented: PPS/adjustable supplies, more than 3 A, VCONN, role swaps, PD 3.x
extended messages.

## I-Bus: dimmer sync, cluster telemetry and clock

Handled by [`src/ibus_client.cpp`](src/ibus_client.cpp).

- **Backlight dimming:** the Light Control Module (`0xD0`) reports the instrument
  backlight level (terminal 58G) in its `0x5C` message, `D0 05 BF 5C <level> 00 <cs>`,
  `0xFF` = full brightness, lower = dimmer. The client asks for it every ~2 s with `0x5D`
  and also takes the LCM's own broadcasts; `updateBacklightFromDimmer()` in `main.cpp`
  maps it to a backlight percentage, and keeps the last level while the I-Bus is alive.
  Calibrated on the car: 0x01 at the darkest thumbwheel position, 0xFF with the lights
  off. If another car differs, watch the serial log for
  `I-Bus dimmer raw=0x..` (logged when it changes, with `IBUS_DATA_LOG_ENABLED = true`) and adjust
  `IBUS_DIMMER_RAW_MIN`/`MAX`/`INVERT`. Until a reading arrives the backlight sits at
  `BACKLIGHT_FALLBACK_PERCENT` (5 %).
- **Battery voltage:** every 5 s (`IBUS_BATTERY_QUERY_MS`) the client asks the light module
  for its diagnostic status (`0x0B`); `DATA[10]` of its reply x 0.0606 V + 2.08 V is the
  battery voltage as the cluster shows it in its test function 9.0 (slope fitted to a meter
  at 12.35, 12.67 and 13.31 V; the cluster reads 0.11 V above it). Shown next to the clock
  on the status row, e.g. `12.7V`, in red below 11.8 V or above 15.0 V
  (`BATTERY_LOW_V`/`HIGH_V`); hidden when no reply for 15 s.
- **Cluster broadcasts (IKE, `0x80`):** `0x18` speed/RPM (`DATA[1]*2` km/h, `DATA[2]*100`
  RPM) and `0x19` temperatures (`DATA[1]` ambient, `DATA[2]` coolant, deg C). Layouts
  cross-checked against [BlueBus](https://github.com/tedsalmon/BlueBus),
  [xbusx](https://github.com/emdzej/xbusx) and [OpenBM](https://github.com/cgart/OpenBM).
- **Clock:** the board has no clock of its own that runs while the car is off, so it asks
  the cluster for the dashboard clock. The request is an on-board computer data request
  to the IKE, `41 01 01` for the time and `41 02 01` for the date. The IKE answers (and
  also sends on its own when the value changes) with a display text update to `0xE7`:
  `80 0C E7 24 01 00 "17:49  "` and `80 0F E7 24 02 00 "21.11.2026"`. The text follows
  the cluster's settings, so 12-hour times (`" 5:49PM"`) and month-first dates
  (`"11/21/2026"`) are read too. [`src/car_clock.cpp`](src/car_clock.cpp) then sets the
  board's clock (`settimeofday()`), which gives:
  - the time and date next to the page name on the status row, in the cluster's formats
    (`17:49 25.12.2026`, or `5:49PM 12/25/2026` for a US-style cluster);
  - log names with the date and time, e.g. `log_0007_2026-11-21_1749.csv`;
  - a `time` column in the CSV log;
  - the right modified date on log files on the card, for a Mac, phone or the Wi-Fi page.

  The board only sends requests while the car is already talking on the I-Bus (a valid
  frame in the last 10 s, `IBUS_AWAKE_WINDOW_MS`): any frame on the bus wakes the
  cluster, radio and other modules, so with the car asleep the board stays silent.

  The cluster only gives hours and minutes. The board asks for the time every 2 s until
  it sees the minute change, which lines its seconds up to within 2 s, then every 30 s;
  the date is re-read every 10 minutes. If the dashboard clock is set to a different
  time, the board follows within 30 s. It is only as accurate as the dashboard clock.
  Until the first answer the clock is not shown, log names have no date and the `time`
  column is blank. The serial log shows each reading, e.g.
  `I-Bus IKE time "17:49  " = 17:49`, and `Clock: set from the car to ...`. Intervals are
  the `IBUS_CLOCK_*` settings in [`src/board_config.h`](src/board_config.h).
- **Clock from the phone** (`CLOCK_FROM_PHONE`): with E46 Nav connected, the phone sends
  its local date and time when the link comes up and every 5 minutes (Bluetooth CLOCK,
  [`docs/nav_ble_protocol.md`](docs/nav_ble_protocol.md)). The board's clock follows the
  phone from then on, and when the cluster's minute is more than one off the phone's - or
  the cluster never reports a date - the board sets the cluster as the navigation computer
  would: OBC input `3B 07 80 40 02 <day> <month> <year>` then `3B 06 80 40 01 <hour>
  <minute>` ([wilhelm-docs](https://github.com/piersholt/wilhelm-docs) `gt/40.md`; 12-hour
  clusters get the hour as 1-12 with `0x80` for PM), at the start of a minute, and reads
  it back. If it is still off, it tries again 5 minutes later (`CLOCK_CLUSTER_RETRY_MS`).
  The log shows `Clock: set from the phone to ...` and `Clock: cluster showed ... - setting
  it to ... from the phone.`

## PT-CAN: engine speed, temperatures, pedal and torque

[`src/can_client.cpp`](src/can_client.cpp) listens on CAN bus 1 in **listen-only** mode -
it never transmits or acknowledges on the car's powertrain bus. The E46 does not bring
PT-CAN to the OBD-II port; tap CANH/CANL in the harness (behind the cluster works).

The DME broadcasts these every 10-20 ms; all are confirmed on the car against the
cluster's I-Bus figures:

| Message | Bytes | Value | Used for |
|---|---|---|---|
| DME1 `0x316` | 2-3, low byte first, / 6.4 | engine speed, rpm | the RPM gauge and shift lights (first choice: then the DME over the K-Line, then the cluster's I-Bus) |
| DME2 `0x329` | 1, x 0.75 - 48 | coolant, deg C | ENGINE page when the K-Line has no DME |
| DME2 `0x329` | 5, 0-254 | accelerator pedal, % | DRIVELINE page's pedal bar (first choice) |
| DME4 `0x545` | 4, - 48 | oil temperature, deg C | ENGINE page and the warm-up shift light limit when the K-Line has no DME |

### Finding the torque message

The TORQUE page reads DME1 `0x316` byte 1: the DME's torque as a percentage of its
reference torque, 0.390625 % per step (0x36 = 21 % at idle on the car, 0 with the engine
off). It is calculated (indicated) torque, so idle shows ~60-80 Nm of friction torque.
The 100 % point, `CAN_TORQUE_REF_NM`, is set to the S54's rated 365 Nm and is not yet
confirmed: check the peak at full throttle and scale it if needed. The steps below are how
the message was found, for another car or DME.

1. Flash with `CAN_SNIFF_LOG_ENABLED = true` (off by default). Each distinct ID is logged when
   first seen and then at most once a second: `CAN id=0x316 len=8 data=..`.
2. Community reverse-engineering of the E46 bus is a good starting point: the DME
   broadcasts on `0x316`, `0x329` and `0x545`; `0x316` carries RPM in bytes 2-3 (low byte
   first, divide by 6.4) and torque figures as **percentages** in bytes 1, 4, 5 and 7.
   See the [Bimmerforums E46 CAN bus project](https://www.bimmerforums.com/forum/showthread.php?p=25012791)
   and [this RomRaider thread](https://mailserver.romraider.com/forum/viewtopic.php?p=117679).
   Not verified on this car.
3. The decoder in `CanClient::handleMessage()` currently expects one byte or a big-endian
   16-bit value scaled straight to Nm (`raw * CAN_TORQUE_SCALE + CAN_TORQUE_OFFSET`). A
   percentage needs a reference torque, so either fold that into `CAN_TORQUE_SCALE` or
   extend the decoder.

## Wideband O2 (14point7 Spartan 3)

[`src/wideband_client.cpp`](src/wideband_client.cpp) decodes the Spartan 3's
factory-default CAN profile (`SETCANFORMAT0`) on CAN bus 2:

| | |
|---|---|
| Arbitration ID | `0x400`, standard 11-bit |
| Bitrate | 500 kbit/s |
| `Data[0..1]` | Lambda x1000, big-endian |
| `Data[2]` | LSU temperature, `raw * 10` deg C |
| `Data[3]` | Status; `3` = normal operation |

Lambda is only treated as valid while Status is 3. If your unit was reconfigured, check
it with `GETCANFORMAT`/`GETCANID`/`GETCANBAUD` and update the `WIDEBAND_*` constants.

`WIDEBAND_LISTEN_ONLY` (default `true`) keeps the previous firmware's behaviour. If this
board is the only other node on the Spartan's bus, set it to `false` so the frames get
acknowledged; the firmware still never sends frames of its own.

Lambda is logged to CSV but not yet shown on a page. "O2" appears on the status row only
once a frame has come on this bus since power-on, then shows green or red as the others do.

## SD card data logging (CSV)

The card can be **FAT32 or exFAT** (cards over 32 GB come formatted exFAT); exFAT needs the
FatFs copy described under [Building](#building). Videos on the VIDEO page can be any
size on exFAT (they are read through FatFs with 64-bit offsets); other files - photos,
logs - should stay under 2 GB, the limit of the Arduino file API.

- **Long-press the button** (0.8-5 s, acts on release) to open the settings overlay, then
  long-press again with "SD logging" highlighted to start a new file; the same again
  stops it. Short-press to "Exit" and long-press to close the overlay (or let it close by
  itself after 20 s).
- **Logging always starts OFF** at power-on; nothing is persisted.
- Files are numbered one above the highest number on the card. Once the car's clock is
  known the date and time are added: `log_0007_2026-11-21_1749.csv`; before that it is
  just `log_0007.csv`. Existing files are never overwritten.
- While logging, the status row shows `REC` and the circle in the bottom-right corner
  breathes; a steady outline means a card is present but idle, nothing means no card.
- While logging, every DS2 source is polled every sample regardless of page.
- Each row is flushed immediately.
- Cards can be swapped with the dashboard running. The socket's detect switch (GPIO29)
  is not used (it proved unreliable): a background task talks to the card every 8 s
  (`SD_PROBE_INTERVAL_MS`) - with no card mounted it tries to mount one, and a mounted
  card that fails two reads in a row counts as taken out. Pulling the card out stops
  logging and unmounts it; the file keeps everything up to the last row written before
  removal. Not checked while the card is shared over USB.
- With no card mounted, switching to the VIDEO or PHOTOS page, starting SD logging or
  plugging in a computer also tries straight away rather than waiting for the probe - at
  most every 3 s (`SD_TRY_MOUNT_INTERVAL_MS`).

| Column(s) | Meaning |
|---|---|
| `millis` | Milliseconds since boot |
| `time` | Car clock, `2026-11-21 17:49:05`; blank until the cluster has given the time |
| `page` | Page index on screen (0-3) |
| `dme_connected`, `ibus_connected`, `can_connected`, `wideband_connected` | 1/0 flags |
| *(28 DME channels)* | As `SIGNALS[]` in [`src/dme_signals.cpp`](src/dme_signals.cpp); blank when the DME is down |
| `resolved_rpm`, `rpm_source` | RPM driving the gauge and its source (`DME`, `IBUS`, `NONE`) |
| `ibus_ambient_c`, `ibus_coolant_c`, `ibus_speed_kmh`, `ibus_rpm` | I-Bus broadcasts; blank if stale |
| `can_torque_nm`, `can_power_ps` | PT-CAN torque and derived power; blank if unavailable |
| `wideband_lambda`, `wideband_temp_c`, `wideband_status` | Spartan 3; blank unless Status is 3 |
| `usb_voltage_v`, `usb_current_a`, `usb_power_w`, `usb_state` | USB-C port: set voltage, measured current, power, state |

### Copying logs off over USB (USB drive mode)

Plug a computer, or an Android phone or USB-C iPhone with a USB-C to USB-C cable, into the
**programming** USB-C port (U14). The SD card appears as a USB drive named "E46DASH Log
drive", next to the usual USB serial port, so firmware uploads work as before.
[`src/usb_drive.cpp`](src/usb_drive.cpp) implements it.

- The card is only shared while logging is off. If you plug in while logging, stop logging
  (settings overlay) and the drive appears.
- While shared, the status row shows `USB DRIVE`, logging cannot be started, and the
  backlight is capped at `USB_DRIVE_BACKLIGHT_PERCENT` (the computer or phone powers the
  whole board through this port when the car is off).
- The drive is read-write: you can copy and delete logs.
- **Eject the drive before unplugging.** After an eject the card returns to the dashboard
  and is remounted; it is shared again the next time a cable is connected. Unplugging
  without ejecting also returns the card, but anything the computer had not finished
  writing may be lost.
- Phones: FAT32 cards work everywhere; exFAT works on most recent
  phones. Some phones need an "OTG" setting switched on.

### Downloading logs over Wi-Fi

Wi-Fi is **off** at power-on. **Long-press the button** to open the settings
overlay, open **Wi-Fi >** (long-press it) and long-press **Wi-Fi** to turn it on (the same
again turns it off); the overlay shows ON/OFF. Starting takes a second or two while the ESP32-C6
comes up ("Starting Wi-Fi..."). Short-press to "< Back" and "Exit", long-press to close the overlay.

- Network **`E46DASH`**. The password is a random 8-digit hex number, made the first
  time and kept in the internal flash, so a phone or laptop that has joined once rejoins
  by itself. **New Wi-Fi password** in the settings overlay replaces it with a new one
  (Wi-Fi restarts with it if on; everything that had joined has to join again with the new
  password). The status row shows `WIFI E46DASH PW 3F9A07C2` until a phone or
  laptop joins; then the password is replaced by the web page's address and
  `WIFI E46DASH 192.168.4.1` turns green. If every device leaves, the password is
  shown again.
- Open **http://192.168.4.1** in any browser.
- [`src/wifi_portal.cpp`](src/wifi_portal.cpp) implements it. `WIFI_START_ON_BOOT` and
  `WIFI_PORTAL_ENABLED` in [`src/board_config.h`](src/board_config.h) change the defaults.

- The page lists the files on the card, newest first. Tap a name to download it; `.csv`
  logs have a Delete button.
- Logging can keep running while you download. The file being recorded is marked
  "recording" and can't be downloaded or deleted until logging is stopped (settings overlay).
- While the card is shared as a USB drive the page says so and doesn't touch the card;
  USB sharing in turn waits for a download in progress to finish.
- Phones may warn that the network has no internet; choose to stay connected.
- If the ESP32-C6 doesn't respond at boot (for example it lacks ESP-Hosted's firmware)
  the serial log says so and everything else runs without Wi-Fi.

Hardware needed: the C6's antenna output is module pin 2 by default, which this board
leaves unconnected. Move the module's 0 ohm link to its IPEX position and fit a 2.4 GHz
IPEX antenna. For loading ESP-Hosted's firmware onto a blank C6, bring out pads for
module pins 16 (C6_U0RXD), 17 (C6_U0TXD), 18 (C6_GPIO9, hold low at reset for download
mode), 74 (C6_CHIP_PU) and GND, and flash with any 3.3 V USB-serial adapter and
`esptool --chip esp32c6`.

How the SD card shares the SDMMC host with Wi-Fi: the P4's SDMMC controller has two
slots. ESP-Hosted talks to the C6 on slot 1 (GPIO14-19); the card is on slot 0, whose
pins are fixed (CLK 43, CMD 44, DAT0-DAT3 39-42), 4-bit at up to 40 MHz
([`src/sd_card.cpp`](src/sd_card.cpp)). Each side starts and stops only its own slot,
and all SDMMC driver calls share one lock ([`src/sdmmc_lock.cpp`](src/sdmmc_lock.cpp)): the
driver must not set one slot up (as each SD mount attempt does) while the other transfers,
or the C6 link breaks and the board restarts.
The Arduino core's SD_MMC library isn't used: on the generic `esp32-p4` board it also
switches GPIO45 (a display line here) as a card power pin and takes over LDO channel 4
(the GPIO39-48 supply).

## Video page

The VIDEO page plays videos from the SD card's `/videos` folder full-screen, using the
ESP32-P4's hardware JPEG decoder ([`src/video_player.h`](src/video_player.h)).

- **Format:** 960x400 MJPEG in an `.avi` file, no sound (the board has no audio output).
  Convert anything else on a computer with ffmpeg:

  ```
  make video IN=movie.mp4            # writes movie_960x400.avi; FPS=30 Q=6 by default
  make videos IN=~/Movies/trip       # every video in the folder, e.g. clip.mp4 -> clip_960x400.avi
  ```

  `make videos` writes each converted file next to its original (`OUT=folder` puts them
  elsewhere), takes the same options as `make video` (including `H264=1`, `SIZE=` and
  `CRF=` below), and skips files it has already converted, so an interrupted run carries
  on where it stopped. Converted files are never converted again.

  which runs `ffmpeg -i movie.mp4 -vf "scale=960:400:force_original_aspect_ratio=decrease,pad=960:400:(ow-iw)/2:(oh-ih)/2" -r 30 -c:v mjpeg -pix_fmt yuvj420p -q:v 6 -an movie_960x400.avi`.
  The picture is scaled to fit and letterboxed. `Q` trades quality for size (2 = best,
  ~10 = small): about 1-2 MB/s of video at 30 fps and Q=6. 30 fps matches the panel's
  30 Hz refresh (`LCD_PCLK_HZ`), so each frame is shown for exactly one refresh; a 24 fps
  film plays but judders slightly (frames alternate between one and two refreshes), so
  convert old ones again. The 4-bit card bus (V2.5) reads far faster than that; on V2.4
  and earlier (SPI mode, about 1.5 MB/s) use Q=8.
- **Playback:** files play in name order and loop through the folder. Subfolders are
  included (up to 4 deep, 2000 files): a folder's own files first, then each subfolder
  in name order, so `/videos/Trip/clip1.avi` plays after the files directly in `/videos`.
  The overlay shows the path below `/videos`. A short press
  leaves the page and pauses; coming back resumes where it stopped (until power-off).
  A long press opens the settings overlay with "Next video" highlighted; a second long
  press skips to the next video. The file name shows for a few seconds
  when a video starts, a thin line along the bottom shows progress, and the time left
  (`-4:05`) sits in the bottom-right corner (`VIDEO_SHOW_REMAINING`).
- **Only while stopped:** playback pauses ("PAUSED") as soon as the DME or the cluster
  reports a speed of 2 km/h or more, and resumes when the car stops. With neither bus
  reporting a speed (car off, bench) it plays; set `VIDEO_ALLOW_WITHOUT_SPEED` to false to
  require a confirmed stop. Video visible to the driver while moving is illegal in most
  places.
- While a video is open the card is not handed to a computer as a USB drive (leave the
  page first); SD logging can run alongside.
- Settings are in `board_config.h` (`VIDEO_*`). If the colours of a video look wrong
  while the gauges look right, flip `VIDEO_RGB_ORDER_BGR`.
- **H.264 test:** the page also plays raw H.264 streams (`.h264` / `.264`) to see how well
  the P4 copes with them. Its H.264 hardware only encodes, so these are decoded in software
  (Espressif's tinyh264, [`third_party/tinyh264`](third_party/tinyh264/README.md)) on
  core 0, with its busiest code in internal RAM (`scripts/tinyh264_iram.py`). Each picture
  is reshuffled into the P4's packed YUV420 by a task on core 1 while the next one decodes
  (through internal RAM and a DMA), and one PPA pass converts it to RGB565 and turns it
  onto the panel. H.264 files are several times smaller than MJPEG at similar quality,
  so the card has far less to read.

  ```
  make video IN=movie.mp4 H264=1              # movie_960x400.h264; CRF=26 FPS=30
  make video IN=movie.mp4 H264=1 FASTDEC=1    # no deblocking filter: faster to decode
  make video IN=movie.mp4 H264=1 SIZE=768x320 # smaller: the PPA scales it up x1.25
  ```

  Decoding time grows with the number of pixels, so `SIZE` trades sharpness for speed:
  960x400 (1:1), 768x320 (x1.25, 64 % of the pixels), 480x200 (x2) or 384x160 (x2.5).
  The PPA pass that converts and turns the picture scales it at the same time, so the
  scaling itself costs nothing. The files are Constrained Baseline, level 3.1, one
  reference frame - the decoder handles nothing else, and the page says so for other
  files (and for sizes that don't scale exactly to 960x400). While one plays,
  the serial console prints a stats line every 5 s (`VIDEO_H264_STATS_LOG`): decode,
  reshuffle and PPA time per frame, and the frame rate that leaves ("fps possible").
  Below the file's frame rate, playback runs slow rather than skipping frames. The steps
  can be switched off one by one in `board_config.h` (`VIDEO_H264_*`) to compare. No
  seeking yet: after a power-off the file starts again from the beginning; pausing on the
  page still resumes. The video page has no logging dot.

## Photos page

The PHOTOS page shows the `.jpg` photos in the SD card's `/photos` folder and its
subfolders as a slideshow, in name order (a folder's own photos first, then each
subfolder; up to 4 deep, 2000 photos), one every 8 s (`PHOTO_INTERVAL_MS`), scaled to fit and centred on black
([`src/photo_slideshow.h`](src/photo_slideshow.h)). A long press opens the settings overlay with
"Next photo" highlighted, and a second long press shows the next photo straight away; leaving the page pauses, and coming back carries on.

- **Format:** baseline JPEG up to about 3 megapixels (`PHOTO_MAX_DECODE_MB`, 6 MB of
  decoded pixels) - the P4's hardware decoder has no downscaling, so bigger photos can't
  be decoded in its memory. Phone photos, progressive JPEGs and PNGs need converting:

  ```
  make photos IN=~/Pictures/trip     # writes ~/Pictures/trip_960x400/*.jpg
  ```

  Photos are shrunk to fit 960x400 (never enlarged), which also makes them load
  quickest. Files that can't be shown are skipped and named in the serial log.
  The camera's rotation flag isn't applied on the board: if a portrait photo shows on
  its side, rotate it on the computer first.
- Like the video page it pauses while the car is moving (`PHOTOS_ONLY_WHEN_STOPPED`).
- The card is only held while a photo file is read, so USB drive mode and the Wi-Fi page
  keep working while the slideshow runs.

## Navigation page

The NAV page shows Google Maps' turn-by-turn directions from an Android phone: the
manoeuvre arrow, the distance to it in large type, the instruction ("Turn left onto Main
St"), the trip summary (time and distance left, arrival) and, with Android 16 or later on
the phone, Google Maps' route bar: the trip with its traffic colours (blue clear, yellow /
red slow), the part already driven in grey and a marker where the car is. The phone app is in the
sibling repository **eam-app**; it reads Google Maps' navigation
notification and writes it to the dashboard over Bluetooth LE. The protocol is
[`docs/nav_ble_protocol.md`](docs/nav_ble_protocol.md) (the same file is in the app's
repository).

- Bluetooth goes through the ESP32-C6, like Wi-Fi: its ESP-Hosted firmware (`make
  c6-flash`) carries the BLE controller, and the Arduino core's BLE library runs the
  NimBLE host on the P4 over the same SDIO link ([`src/nav_ble.cpp`](src/nav_ble.cpp)).
  Bluetooth is on from power-on, advertising as **`E46 Ashtray`**; Wi-Fi can be switched
  on alongside it. The same antenna note as Wi-Fi applies.
- The NAV page is one of the pages the button steps through only while the phone is
  navigating (after TORQUE). When the phone says a route has started, the dashboard
  switches to it (`NAV_SHOW_PAGE_ON_START`), and when the route ends it goes back to the
  page it was on. A short press on a NAV page that came up by itself goes back to that
  page early; the button brings NAV back while the route lasts. A phone that drops out mid-route keeps the page up for `NAV_STALE_MS`; if it comes
  back with the route still on, the page comes back too.
- The phone re-sends at least every 20 s while navigating. With nothing for 60 s
  (`NAV_STALE_MS`) the dashboard leaves the page (above).
- The text is ASCII (the fonts have nothing else): the app turns "Müller Straße" into
  "Muller Strasse".
- **Pairing:** only a paired phone can send directions. Long-press the button and choose **Phone > Pair phone**: for 2 minutes a new phone can pair. The phone shows
  Android's pairing dialog (or tap Pair in the app) and the dashboard shows a 6-digit
  passkey to type in; then "PAIRED". Up to 3 phones stay paired, in the internal flash,
  until **Forget phones** (same sub-menu). Outside the pairing window nothing new can pair,
  and a connection from a phone that isn't paired is dropped after 60 s.
  A phone that was paired here and has forgotten the pairing (unpaired in the app or in
  Android) gets the pairing window opened for it when it reconnects: the dashboard shows
  the passkey without going through the menu, and the old pairing is replaced.
- `NAV_BLE_ENABLED = false` in [`src/board_config.h`](src/board_config.h) leaves
  Bluetooth off. `NAV_BLE_LOG` copies each update to the serial console.

## Building

ESP32-P4 with the Arduino framework needs the community
[pioarduino](https://github.com/pioarduino/platform-espressif32) platform, which
`platformio.ini` pins to release 55.03.313 (Arduino core 3.3.13, ESP-IDF 5.5). Newer cores
(ESP-IDF 6) change APIs this firmware uses. A computer that built with pioarduino's
`stable` before has that release cached; if the build stops with an `exFAT: ERROR` about
the FatFs revision, run `pio pkg uninstall -g -p espressif32 && rm -rf .pio && pio run`.

```sh
pio run                 # build
pio run -t upload       # flash over the programming USB-C port
pio device monitor      # serial log
```

or `make build`, `make upload`, `make monitor` (see the `Makefile`).

**Display panel.** One firmware drives both panels; the one fitted is kept in the
internal flash and picked at start-up (`loadDisplayConfig()`, `src/display_config.*`):

| Panel | Value |
|---|---|
| 3.4" 412x960 Good Light GL34004C40 | `340` |
| 3.99" 400x960 BuyDisplay ER-TFT3.99-1 | `399` |

**Nothing is guessed.** Until the board revision, the panel and the rotation have all
been set explicitly in display setup on that board, the firmware keeps the backlight off,
never starts the display and starts nothing else: the two panels need different start-up
commands and timing (the wrong ones can leave a panel flickering), and the revision sets
the pins. A new board, and one updated from firmware before 2.0.26 (which saved a panel,
340, and a rotation by itself), asks the three questions on the serial console at every
start-up - repeated every 10 s, and again after the 2-minute timeout - and there Enter
alone isn't accepted. Once all three are answered it saves them and restarts.

To change them later: connect the programming USB-C port, open `make monitor`, **type
`setup` and Enter, or hold BOOT (or the touch pad, on boards with one) for 20 s** (the
screen shows DISPLAY SETUP) and answer the same three questions, each with Enter: the
board revision as printed on the board (e.g. `2.3`, `2.6` or `3.2`), the panel, `399` or
`340`, then the rotation, `0` or `180` (180 is the usual way up; the other one if the
picture is upside down). Here Enter alone keeps that setting as it is. The board saves what
changed and restarts; with nothing changed it goes back to the pages. Nothing typed within
2 minutes: setup ends and nothing changes. Outside setup, serial input other than `setup`
is ignored.

The revision sets the pin layout (`board_detect.h`): V2.2-V2.4 the pins from before V2.5
(SD card in SPI mode on GPIO27/28/30/24, K-Line TX/RX 40/39, PD SCL 41 / INT 42, display
G4/G5 44/43), V2.5-V2.7 the early layout (display VSYNC on GPIO2, PD interrupt on GPIO9),
V2.9 and V3.x the touch-pad layout; V2.8 came in both, so there the layout is detected from
GPIO29 at start-up. The boot log names all three
(`Display: 3.4" GL34004C40 (340), rotation 180, board V2.6`), and so does Settings > About.

There are two builds, by ESP32-P4 chip revision only: `e46-ashtray-p4` (before v3.00) and
`e46-ashtray-p4-r3` (v3.x); `make upload` picks the one for the connected chip. A board
running 2.0.21 or later names its build in its USB product string, so that is read
instead; older firmware gets the board restarted once to read the chip first.

On the 3.4" the firmware
sends Good Light's register table (`ST7701_INIT_GL34004C40` in `src/st7701_init.h`), uses
12/12 vertical porches at a 13.976 MHz pixel clock (30 Hz), and shows the same 960x400
picture as the 3.99", centred on the panel's 412 columns. The 6 spare lines above and
below take the colour of the picture's top and bottom lines on the pages (so the
background and bars run to the panel's edge in both looks), and stay black round videos.
The pages, videos and photos are unchanged. The boot log names the panel
("Display: panel ...").

**exFAT.** The Arduino core's prebuilt FatFs library has exFAT off, so the firmware
compiles its own copy of ESP-IDF's FatFs (`src/fatfs_exfat/`), and `scripts/exfat.py`
sets `FF_FS_EXFAT` to 1 in the installed package's `ffconf.h` before each build (the build
log shows `exFAT: FF_FS_EXFAT = 1 in ...` when it changes the file). Nothing else about the
build changes.

## Your own build on a unit

`make upload` installs your build over the programming USB-C port (DATA): with the
firmware running, it restarts the unit into download mode by itself. If the unit doesn't
start, hold the BOOT button on the board while powering it on, then run `make upload`
again.

Any build except `make release` is a **custom build**: Settings > About shows the version
with `custom`, and over Bluetooth it reports `fwup=0 build=custom` and refuses phone
updates, so the E46 Nav app shows "custom firmware" and doesn't replace it with CNEST's
release. (`scripts/git_version.py` sets `EAM_OFFICIAL_BUILD`; `make release` builds with
`EAM_OFFICIAL_BUILD=1`.) SD-card updates still install CNEST releases newer than the
running version.

To go back to CNEST's firmware, download the latest `.eamfw` from
[cnest.io/firmware](https://cnest.io/firmware/) and run

```sh
make restore FILE=~/Downloads/eam-firmware-X.Y.Z.eamfw
```

`scripts/restore.py` checks CNEST's signature (`keys/firmware-signing-public.pem`) and the
image hash, puts the unit in download mode, and writes the image for its chip revision to
app0 (0x10000) with otadata blanked, in one esptool session. The bootloader, partition
table and saved settings (NVS) are left alone. If the unit doesn't answer, use BOOT as
above.

## Firmware updates from the SD card

Buyers update the unit themselves: copy the update file into a `firmware` folder on the
microSD card, put the card in, switch the ignition on, and hold the button on
**Install** when the unit asks (Settings > **FIRMWARE UPDATE**). It takes about 30 s and
restarts into the new version. **Not now** skips it until the next power-on; Settings >
About > **Check SD card for update** asks again.

**The file.** One signed `eam-firmware-<version>.eamfw` holds an app image for every
build (`e46-ashtray-p4` and `e46-ashtray-p4-r3`, one per chip revision); the unit installs
the one it was built as (`EAM_PIOENV`). Format and tools: `scripts/make_release.py`; on the unit:
`src/firmware_update.*`.

**What the unit checks.** The ECDSA P-256 signature over the file's header (public key
in `src/fw_signing_key.h`), which lists every image's size and SHA-256; that there's an
image for this unit; and that its version number is higher than the running one's. It
then writes the image to the spare app slot (`app0`/`app1`, `default_16MB.csv`) while
hashing it, and boots it only if the hash and ESP-IDF's own image check pass. Until then
the running firmware is untouched, so losing power part-way leaves the old version and
the update can simply run again. The used file is renamed `*.installed`. The ESP32-C6's
radio firmware isn't part of this (`make c6-flash`).

**Versions.** `scripts/git_version.py` takes the version from the newest `vMAJOR.MINOR[.PATCH]`
tag: `2.1.0` on the tagged commit, `2.1.0-dev.N` N commits later (same number, so never
offered as an update), plus the commit's short hash. Settings > About shows both; the
boot log's first line too.

**Releasing.**
```
make keygen            # once: signing key in ~/.eam/ (back it up, never in git) and its
                       # public half in src/fw_signing_key.h + keys/ - commit those, rebuild
git tag v2.1.0         # on a clean, tested commit
make release           # builds all four variants -> build/release/eam-firmware-2.1.0.eamfw
                       # (+ .sha256, release.json), signed and checked
```
`make publish` then copies the file into the cnest site (`../cnest`, or `CNEST_DIR=...`)
and updates the download on cnest.io/firmware/; commit and push cnest to put it live.
`make release ALLOW_DEV=1` packs an untagged or uncommitted build for testing (`make
publish` refuses those). Units
flashed before `make keygen` have no key and refuse every update file, so flash the
first keyed build over USB. Keep the private key safe: without it no unit in the field
can be updated, and anyone who has it can make files the units accept.

### A broken update goes back by itself

After an update (from the card or the phone) the new firmware starts on trial (ESP-IDF app
rollback): it's confirmed only after running normally for `APP_CONFIRM_AFTER_MS` (30 s,
src/app_health.cpp). If it crashes or hangs before then, the bootloader starts the previous
firmware again and the boot log says so; the update then shows as available again. A
restart for any other reason in those 30 s (ignition off) also goes back. Firmware put on
with `make upload` isn't on trial.

## Firmware updates from the phone (E46 Nav)

A unit paired with the E46 Nav app can also be updated from the phone: the app shows the
unit's version (from INFO) next to the latest on cnest.io, and **Update dashboard**
downloads the release and sends the signed header plus this unit's image over Bluetooth
(FW_CTRL / FW_DATA in docs/nav_ble_protocol.md). `FirmwareStream` (firmware_update.h) does
the same checks as the SD card path - signature, newer version, this unit's image, SHA-256
- before it switches the boot slot; nav_ble.cpp handles the transfer; while it arrives the pages carry on, with a progress ring
around a down arrow in the middle of the status row (drawFirmwareRing() in pages.cpp, also
over videos and photos), and main.cpp restarts once it's in. Nothing is written to flash before the signature
checks out, and the running firmware stays untouched until the very end. Units on firmware
before this feature (2.0.5 and older) are updated from the card once first.

## Fault memory from the phone (E46 Nav)

E46 Nav's Fault memory screen reads and clears control units' fault memory over the
DME's K-Line, like INPA. The dashboard only carries the requests
([`src/diag_kline.h`](src/diag_kline.h)): the app writes one DS2 request to the Bluetooth
DIAG characteristic ([`docs/nav_ble_protocol.md`](docs/nav_ble_protocol.md)), the K-Line
task sends it between its own DME readings, and the raw reply goes back. The app knows the
control units, decodes the replies and has the fault names (from INPA's description files).

- Only identification, reading and clearing fault memory get through, so the phone can't
  code or program a control unit: DS2 `00`, `04 xx` (`04` alone for the rain sensor), `05` (`05 00 00` for the body module and soft top, `05 01`-`05 08` block by block for the light module); and KWP2000 for the DSC MK60
  (`0x29`, which doesn't speak DS2): `1A 80`, `18 02 FF FF`, `17 hi lo`, `14 FF FF`, over the
  K-Line (`Ds2Client::kwpRequest`). The DSC only clears inside a diagnostic session, so for
  `14 FF FF` the board first sends `10 87` itself, as INPA does; the phone can't send it.
- Clearing is refused while the engine runs (above `DIAG_CLEAR_MAX_RPM`).
- Every request is logged when `DIAG_KLINE_LOG` is on (`Diag: 12 read faults -> OK (49 bytes)`);
  clearing always is.
- Two routes, by address. The DME (`0x12`), SMG/EGS (`0x32`) and the cluster (`0x80`, the
  gateway, which answers on its own diagnosis line) go over the K-Line. Every other unit
  (EWS, airbag, body module, lights, climate, PDC, seats, navigation, radio, rain sensor)
  is on the I/K-Bus, so the request goes there directly, sent from the
  diagnosis address `0x3F` as the cluster passes on INPA's requests from OBD pin 8. That
  doesn't depend on the OBD flap, which joins pins 7 and 8 through a resistor when closed
  (`IBUS_DIAG_TIMEOUT_MS`, `IBUS_DIAG_TRIES`). The app's scan asks each known address and
  lists the ones that answer.

## Known issues carried over

These were found in a review of the previous firmware and deliberately left alone in
this port:

- A silent DME stalls the main loop for seconds per sample (each DS2 request waits 2 s
  and polling continues after the first failure). During that time the I-Bus and CAN
  clients are not serviced, so the I-Bus RPM fallback and the torque page can show stale
  or missing data. The USB-C port is unaffected (own task).
- The I-Bus client counts the echo of its own requests (dimmer level, clock) as bus
  activity, so `IBUS` can show green with no car connected.
- The ENGINE and DRIVELINE pages keep showing the last (or zero) DME values when the DME
  is down, rather than "NO SIGNAL".

Two things were fixed in passing because the code was being rewritten anyway: the CAN
sniff log no longer drops the 8th data byte, and the CAN receive queue is 64 frames
instead of 5.

## Extending

- Pages: add a `renderPageN()` in `pages.cpp`/`pages.h`, bump `PAGE_COUNT`, and add it to
  `renderCurrentPage()` in `main.cpp`.
- DME channels: add entries to `SIGNALS[]` in `dme_signals.cpp`.
- I-Bus telemetry: add a branch in `IBusClient::handleFrame()`.
- CAN signals: decode in `CanClient::handleMessage()`.
- PD profiles: edit `PD_SOURCE_VOLTAGES_MV` / `PD_MAX_CURRENT_MA` in `board_config.h`.

## Licence

MIT (see [LICENSE](LICENSE)), except `third_party/`, which keeps its own licence. The name CNEST and the E46 Ashtray Monitor hardware design are not covered.
