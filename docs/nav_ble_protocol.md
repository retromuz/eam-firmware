# EAM navigation over Bluetooth LE - protocol v2

The phone app (eam-app) reads Google Maps' turn-by-turn notification and
sends the next manoeuvre to the dashboard (eam-firmware), which shows it on the
NAV page. This file is the contract between the two; keep the copies in both repositories
identical.

## Roles

- Dashboard (ESP32-P4, BLE through the module's ESP32-C6): GATT **server / peripheral**.
  It advertises the service below with the name `E46 Ashtray`, takes one connection at a
  time and accepts directions only from a paired phone (see Pairing).
- Phone: GATT **client / central**. It scans for the service UUID, connects, asks for an
  MTU of 247 and writes.

## GATT

| What | UUID | Properties |
|---|---|---|
| Service | `e46a0001-5b1f-4c3a-9d7e-2f8b6c1a9e40` | |
| NAV_STATE | `e46a0002-5b1f-4c3a-9d7e-2f8b6c1a9e40` | write; encrypted + authenticated link |
| NAV_ICON | `e46a0003-5b1f-4c3a-9d7e-2f8b6c1a9e40` | write, write without response; encrypted + authenticated link |
| INFO | `e46a0004-5b1f-4c3a-9d7e-2f8b6c1a9e40` | read (no pairing needed) |
| FW_CTRL | `e46a0005-5b1f-4c3a-9d7e-2f8b6c1a9e40` | write, notify; encrypted + authenticated link |
| FW_DATA | `e46a0006-5b1f-4c3a-9d7e-2f8b6c1a9e40` | write, write without response; encrypted + authenticated link |
| CLOCK | `e46a0007-5b1f-4c3a-9d7e-2f8b6c1a9e40` | write; encrypted + authenticated link |
| DIAG | `e46a0008-5b1f-4c3a-9d7e-2f8b6c1a9e40` | write, notify; encrypted + authenticated link |

All integers are little-endian.

### INFO (read)

ASCII text, e.g.
`EAM-NAV 2 icon=96x96x4 bond fw=2.0.10 fwnum=2000010 var=e46-ashtray-p4-r3 fwup=2 panel=340 clock=1`.
The number after `EAM-NAV` is the protocol version; the app stops with a message if it is
not its own. Then space-separated fields; the app ignores ones it doesn't know:

- `fw` - the running firmware's version, `fwnum` its number (MAJOR*1000000 + MINOR*1000 +
  PATCH, as in cnest.io's latest.json), `var` the build environment (ESP32-P4 chip
  revision: `e46-ashtray-p4` or `e46-ashtray-p4-r3`), which picks the image out of a
  release.
- `fwup` - the dashboard takes firmware updates over FW_CTRL / FW_DATA (below), in this
  version of the transfer: `2` pieces end with a CRC-32 (2.0.10 on); `1` pieces without
  it (2.0.6 - 2.0.9, which could fail the final image check). Firmware older than 2.0.6
  has none of these fields: it is updated from the microSD card.
- `build` - `custom` on firmware that isn't one of CNEST's releases (built with `make
  upload` rather than `make release`). It reports `fwup=0` and refuses FW_CTRL begin
  ("custom firmware"), and the app doesn't offer it updates: someone running their own
  build goes back to CNEST's firmware with `make restore` or the microSD card. Releases
  leave the field out.
- `panel` - the display panel set in the dashboard's flash: `340` (3.4") or `399` (3.99").
- `clock` - the dashboard takes the phone's date and time over CLOCK (below), in this
  version (`1`). Firmware without it has no CLOCK characteristic.
- `diag` - the dashboard passes fault memory requests to the car over DIAG (below): `1`
  DS2 requests (version 1 writes); `2` also KWP2000 (version 2 writes, the DSC MK60).
  Firmware without it has no DIAG characteristic.

### CLOCK (write)

The phone's local date and time (its time zone and daylight saving applied), written when
the link is ready and then every 5 minutes. The dashboard sets its own clock from it, and
the car's instrument cluster when that is more than a minute off (over the I-Bus, as the
navigation computer sets it).

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | version = 1 (the dashboard ignores other versions) |
| 1 | 2 | year (u16), e.g. 2026 |
| 3 | 1 | month, 1-12 |
| 4 | 1 | day, 1-31 |
| 5 | 1 | hour, 0-23 |
| 6 | 1 | minute, 0-59 |
| 7 | 1 | second, 0-59 |

### DIAG (write, notify)

Fault memory of the car's control units, for the app's Fault memory screen. The
dashboard sends the DME's, SMG/EGS's and cluster's requests (`0x12`, `0x32`, `0x80`) over
its K-Line, and
every other unit's over the I/K-Bus, from the diagnosis address `0x3F`; the reply comes
back in the same DS2 form either way. The app writes one request and
waits for its reply before the next. The dashboard runs it between its own DME readings
and notifies the raw reply; the app knows the control units, how to read their replies
and the fault names.

Request (write), version 1 (DS2 only, `diag=1` and later):

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | version = 1 |
| 1 | 1 | sequence number, echoed in the reply |
| 2 | 1 | control unit address (DS2), e.g. `0x12` the DME |
| 3 | 1-2 | DS2 request: `00` identification, `04 xx` read fault memory (`04 01` all faults; `04` alone for the rain / light sensor), `05` clear fault memory (`05 01`-`05 08`: one block, the light module LSZ_2) |

Version 2 (`diag=2`):

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | version = 2 |
| 1 | 1 | sequence number, echoed in the reply |
| 2 | 1 | control unit address, e.g. `0x29` the DSC MK60 |
| 3 | 1 | protocol: `0` DS2 (requests as above), `1` BMW KWP2000 |
| 4 | 1-4 | DS2 request as above, or `05 00 00` (clear, as the body module ZKE5 and the soft top CVM_II take it; needs version 2, being 3 bytes). KWP2000 request: `1A 80` identification, `18 02 FF FF` list the faults, `17 hi lo` one fault's details, `14 FF FF` clear the faults (the board opens the diagnostic session `10 87` first) |

KWP2000 requests always go over the K-Line, framed `B8 <address> F1 <n> ... <xor>`; the
reply comes back whole (`B8 F1 <address> <n> ... <xor>`), a negative one (`7F`) as
result `5`.

Nothing else is sent: any other request is answered `0x11`. Clearing is refused (`0x12`)
while the engine is running.

Reply (notify), in one or more parts of at most 16 data bytes:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | sequence number of the request |
| 1 | 1 | result: `0` OK, `1` no answer at that address, `2` the request didn't echo (wiring), `3` bad reply length, `4` checksum error, `5` rejected by the control unit, `0x10` busy (a request is still running), `0x11` request not allowed, `0x12` engine running, `0x13` the K-Line is off (dashboard Settings) |
| 2 | 1 | part number, from 0 |
| 3 | 1 | parts in all |
| 4 | n | data: the whole reply (DS2: address, length, status, data, checksum; KWP2000: as above) for `0`, `4` and `5`; none otherwise |

The parts come in order; the reply is complete when part `parts - 1` has arrived.

### NAV_STATE (write)

One write carries the whole state. The app writes it whenever something changes, and at
least every 20 s while navigating as a keep-alive. The dashboard greys the page out if
nothing arrives for 60 s.

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | version = 2 (the dashboard ignores other versions) |
| 1 | 1 | flags: bit0 `ACTIVE` (navigating), bit1 `ICON` (icon id below is meaningful) |
| 2 | 2 | icon id (u16): which NAV_ICON image goes with this manoeuvre |
| 4 | 1+n | distance: u8 length + text, at most 24 bytes, e.g. `300 m`, `0.2 mi` |
| . | 1+n | instruction: u8 length + text, at most 120 bytes, e.g. `Turn left onto Main St` |
| . | 1+n | trip: u8 length + text, at most 60 bytes, e.g. `12 min - 5.1 km - ETA 14:32` |
| . | ... | optional **route block** (below); absent = no route bar |

Route block - Google Maps' route bar (Android 16+ notifications): the trip from start to
destination as coloured traffic segments, how far along it the car is, and points.
Positions are 0..1000 (start..destination); colours are 0xRRGGBB as sent by Maps.

| Size | Field |
|---|---|
| 1 | kind = 1 (other values: the dashboard ignores the block) |
| 2 | progress, u16 0..1000 |
| 1 | n = number of segments, at most 12 |
| n x 5 | each: end position u16 (ascending; the last is 1000), then r, g, b |
| 1 | m = number of points, at most 6 |
| m x 5 | each: position u16, then r, g, b |

The app joins neighbouring segments of one colour and folds extra ones into the last.
The dashboard draws the driven part grey, the rest in each segment's colour, a marker at
the progress and the points as dots. A NAV_STATE with the block can exceed one ATT packet;
the phone then uses a long (prepared) write, which the dashboard handles.

The text is printable ASCII (0x20-0x7E), because the display's fonts have nothing else. The
app turns accented letters into plain ones and drops what it can't map. With `ACTIVE`
clear, navigation has ended and the strings may be empty.

### NAV_ICON (write / write without response)

The manoeuvre arrow is a **96 x 96 alpha mask, 4 bits per pixel**: rows top to bottom, two
pixels per byte, the left pixel in the high nibble; 0 = transparent, 15 = solid. That is
4608 bytes. The dashboard draws it 2x (192 x 192) in the theme colour.

It goes in chunks, each one write:

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | icon id (u16) |
| 2 | 2 | byte offset of this chunk in the 4608-byte image |
| 4 | n | image bytes (n = MTU - 3 - 4 at most; 240 with an MTU of 247) |

Chunks are sent in order, starting at offset 0. The dashboard collects them and, once all
4608 bytes of one id have arrived in order, makes that the current icon. A chunk at offset
0 starts a new image; a chunk out of order throws away the partial one. The app sends a new
icon only when the image changes (a new id each time, wrapping at 65535). It sends the icon
**before** the NAV_STATE that refers to it, and again after every reconnect.

## Firmware update

The app downloads the latest release from cnest.io (`/firmware/latest.json`, then the
`.eamfw` file it names, checked against its SHA-256) and sends the dashboard a **stream**:
the release's signed header - the file's first bytes up to the end of the signature,
exactly as in the file - followed by the image for this dashboard's `var`. The dashboard
checks the signature and that the header names a newer version and an image of the
announced size for its `var` before anything is written to flash; it writes the image to
the spare app slot while hashing it, and switches to it only if the SHA-256 in the header
matches - the same checks as an update from the microSD card. It then restarts. If
anything fails, the firmware it runs is untouched.

### FW_CTRL (write)

| Bytes | Command |
|---|---|
| `01`, u16 header length, u32 image size | BEGIN: a stream of header length + image size bytes follows. Abandons any transfer in progress. |
| `02` | ABORT: abandon the transfer. |

### FW_DATA (write without response)

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | u32 byte offset of this piece in the stream |
| 4 | n | stream bytes (n = MTU - 3 - 8 at most; 236 with an MTU of 247) |
| 4+n | 4 | `fwup=2`: CRC-32 (IEEE, as zlib / java.util.zip.CRC32) of the offset and the bytes |

### FW_CTRL (notify) - status

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | phase: 0 idle, 1 receiving, 2 done (installed, restarting), 3 failed |
| 1 | 1 | flags: bit0 `RESEND` |
| 2 | 1 | percent of the stream received |
| 3 | 4 | u32 next offset the dashboard expects (it has everything before) |
| 7 | n | phase failed: the reason, ASCII, e.g. `Not newer than the running firmware` |

Flow: the app subscribes to FW_CTRL once paired, writes BEGIN and waits for "receiving,
next 0". It then sends pieces in order, keeping at most 12 KB beyond the last confirmed
offset; the dashboard confirms every 2 KB and when the stream is complete. A piece at an
offset beyond the expected one means pieces went missing, and one whose CRC-32 doesn't
match was damaged on the way: the dashboard drops it and notifies once with `RESEND` and
the expected offset, and the app goes back to it. Pieces
behind the expected offset are dropped silently. If nothing is confirmed for 4 s the app
also goes back to the last confirmed offset. The dashboard drops the link (ending the
transfer) if no piece arrives for 20 s, and abandons the transfer if the link drops.

While the stream arrives the dashboard carries on showing its pages, with a progress ring
(around a down arrow) in the middle of the status row. A transfer of one image (about 2 MB)
takes a few minutes.

## Behaviour

- On connect, the app sends the current icon (if any) and then NAV_STATE.
- When Google Maps ends navigation (its notification goes away), the app writes NAV_STATE
  with `ACTIVE` clear.
- The dashboard switches to the NAV page when navigation starts (`ACTIVE` goes from 0 to
  1), unless `NAV_SHOW_PAGE_ON_START` is false in board_config.h or the settings menu is
  open.

## Pairing (v2)

NAV_STATE and NAV_ICON writes need an encrypted, authenticated link, i.e. a phone bonded
with the dashboard by passkey entry; anything else is refused with "insufficient
authentication" (write without response: dropped).

- The dashboard is display-only (IO capability DisplayOnly), with LE Secure Connections,
  MITM protection and bonding; both sides distribute encryption and identity keys, so the
  phone is still recognised after its random address changes. Bonds are kept in the
  dashboard's flash (up to 3).
- New pairings are allowed only while the **pairing window** is open: settings overlay on
  **Phone > Pair phone** (any page; it shows the NAV page), for 2 minutes (`NAV_PAIRING_WINDOW_MS`). During it the
  dashboard asks a connected, unpaired phone to pair (security request), and shows the
  6-digit passkey on the NAV page for the phone's owner to type in. Outside the window the
  passkey is a random number that is never shown and bonding is off, so a pairing attempt
  fails and stores nothing.
- On connect the dashboard asks a phone it has a bond for to encrypt the link (no dialog
  on the phone).
- A connection that isn't authenticated is dropped after 60 s (`NAV_UNPAIRED_DROP_MS`)
  unless the pairing window is open, so a stranger can't hold the only connection.
- **Phone > Forget phones** deletes every bond. The phone then still thinks it
  is paired; the app's **Forget & find again** removes its side of the pairing too.
- The app writes nothing until Android reports the dashboard as bonded. Its **Pair**
  button starts pairing from the phone's side (Android's pairing dialog asks for the
  passkey).
