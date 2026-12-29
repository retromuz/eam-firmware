# Convenience wrapper around PlatformIO for day-to-day firmware work. Everything here
# is a thin shortcut around the equivalent bare `pio` commands documented in README.md's
# "Building" section - use those directly if you need options this doesn't expose.
#
# Usage:
#   make            # this list of targets (same as make help)
#   make build      # build only (both chip revisions' builds unless ENV=... is given).
#                   #   One firmware drives both display panels: the fitted one is kept in
#                   #   flash - hold BOOT 20 s, then type 399 or 340 in `make monitor`
#   make build VIDEO_ALLOW_WITHOUT_SPEED=0  # video/photos only with a confirmed stop (no
#                   #   speed from the DME or I-Bus = no playback); 1 (the default) allows
#                   #   playback when neither reports a speed (bench, buses not wired)
#   make upload     # build + flash over the programming USB-C port; picks the build for
#                   #   the board's ESP32-P4 revision (or pass ENV=...). Auto-detects; pass
#                   #   PORT=/dev/cu.usbmodemXXXX if more than one is connected, or if
#                   #   auto-detection picks the wrong one - see `make devices`)
#   make monitor    # open a serial monitor on the same port (ident string, DS2/CAN
#                   #   errors, sniff log - see README.md)
#   make clean      # remove build artifacts
#   make erase      # erase the board's flash entirely (factory-blank, not just this app)
#   make size       # show RAM/flash usage for the last build
#   make c6-monitor # open a serial monitor on the ESP32-C6's UART (module pins 16/17,
#                   #   via a 3.3 V USB-UART such as an FTDI TTL-232R-3V3; pass
#                   #   C6_PORT=/dev/cu.usbserial-XXXX if auto-detection picks the wrong one)
#   make c6-info    # ESP32-C6 in download mode: chip and flash size (see "C6 firmware" below)
#   make c6-backup  # ESP32-C6: save its whole flash to build/c6/c6_backup.bin
#   make c6-flash   # ESP32-C6: install the ESP-Hosted firmware the Arduino core expects
#   make video IN=movie.mp4 # convert a video for the VIDEO page (needs ffmpeg): writes
#                   #   movie_960x400.avi - copy it to the SD card's /videos folder
#   make video IN=movie.mp4 H264=1  # H.264 test file instead: movie_960x400.h264
#   make videos IN=folder [H264=1 ...] # every video in a folder, converted next to each one
#   make photos IN=<folder> # convert photos for the PHOTOS page (needs ffmpeg): writes
#                   #   960x400-fit baseline JPEGs to <folder>_960x400 - copy them to /photos
#   make devices    # list connected serial ports, to find PORT manually
#   make screens    # redraw the README's sample screens (docs/images/screens/) on this computer
#   make restore FILE=eam-firmware-X.Y.Z.eamfw  # put CNEST's firmware back over USB-C, e.g.
#                   #   after running your own build (download the file from
#                   #   cnest.io/firmware; its signature is checked first)
#   make help       # list these targets

# PlatformIO environments: e46-ashtray-p4 for ESP32-P4 chips before revision v3.00,
# e46-ashtray-p4-r3 for v3.x chips (see platformio.ini). With ENV unset:
#  - upload/flash/erase read the connected chip's revision (scripts/detect_env.py, which
#    puts the board in download mode for it) and pick the matching environment;
#  - build/clean/size do both environments.
# Pass ENV=... to use one environment without detection.
#
# Display panel: one firmware for both (the fitted one is kept in flash, see above; 340 is
# saved at first boot when none is stored).
ENVS := e46-ashtray-p4 e46-ashtray-p4-r3
# VIDEO_ALLOW_WITHOUT_SPEED=0|1 (build/upload/size): overrides the firmware's default (1) via
# PLATFORMIO_BUILD_FLAGS. Changing it recompiles; the value used is printed by `make build`.
VIDEO_ALLOW_WITHOUT_SPEED ?=
ifneq ($(VIDEO_ALLOW_WITHOUT_SPEED),)
ifeq ($(filter 0 1,$(VIDEO_ALLOW_WITHOUT_SPEED)),)
$(error VIDEO_ALLOW_WITHOUT_SPEED=$(VIDEO_ALLOW_WITHOUT_SPEED): use 0 or 1)
endif
export PLATFORMIO_BUILD_FLAGS := $(strip $(PLATFORMIO_BUILD_FLAGS) -DEAM_VIDEO_ALLOW_WITHOUT_SPEED=$(VIDEO_ALLOW_WITHOUT_SPEED))
endif
ENV ?=
BUILD_ENVS = $(if $(ENV),$(ENV),$(ENVS))
PIO := pio

# Auto-detect the board's serial port: native USB-CDC shows up as a "usbmodem" device on
# macOS, "ttyACM"/"ttyUSB" on Linux. Override with `make upload PORT=/dev/...` if more
# than one serial device is connected and the wrong one gets picked, or if detection
# finds nothing on your platform.
PORT ?= $(firstword $(wildcard /dev/cu.usbmodem* /dev/cu.usbserial* /dev/ttyACM* /dev/ttyUSB*))

# The ESP32-C6's own UART (Wi-Fi co-processor debugging), through an external 3.3 V
# USB-UART adapter: adapter RX -> module pin 17 (C6 TXD), adapter TX -> pin 16 (C6 RXD),
# GND -> GND. FTDI and similar adapters show up as "usbserial" on macOS, "ttyUSB" on Linux.
C6_PORT ?= $(firstword $(wildcard /dev/cu.usbserial* /dev/ttyUSB*))
C6_BAUD ?= 115200

# ---------------------------------------------------------------------------------------
# C6 firmware (Wi-Fi). The module's ESP32-C6 must run ESP-Hosted's SDIO firmware; some
# modules come with its flash blank (its console then repeats "invalid header:
# 0xffffffff"). The Arduino core ships the matching C6 app (hosted/esp32c6-v*.bin); these
# targets add a bootloader, a partition table (two OTA slots, so the core can update the
# C6 later) and flash it through the C6's UART pads with the adapter above.
#
# Put the C6 in download mode first: hold module pin 18 (C6 GPIO9) to GND, then reset
# the C6 (power-cycle the board, or tap the C6_CHIP_PU pad / module pin 74 to GND), then
# release GPIO9. The adapter's RTS/DTR are not wired, so esptool does not reset the chip:
# repeat this before each c6-* command, and power-cycle the board afterwards.
# ---------------------------------------------------------------------------------------
PIO_HOME ?= $(HOME)/.platformio
ESPTOOL ?= $(PIO_HOME)/penv/bin/esptool
PIO_PYTHON ?= $(PIO_HOME)/penv/bin/python
ARDUINO_FW := $(PIO_HOME)/packages/framework-arduinoespressif32
ARDUINO_LIBS := $(PIO_HOME)/packages/framework-arduinoespressif32-libs
C6_APP ?= $(lastword $(sort $(wildcard $(ARDUINO_LIBS)/hosted/esp32c6-v*.bin)))
C6_BOOTLOADER_ELF := $(ARDUINO_LIBS)/esp32c6/bin/bootloader_dio_40m.elf
C6_PARTITIONS_CSV := $(ARDUINO_FW)/tools/partitions/default.csv
C6_BOOT_APP0 := $(ARDUINO_FW)/tools/partitions/boot_app0.bin
C6_BUILD := build/c6
# --connect-attempts 0: keep trying until the C6 enters download mode, so a command can be
# started first and the GPIO9 + reset done while it waits.
C6_ESPTOOL = $(ESPTOOL) --chip esp32c6 --port $(C6_PORT) --baud 460800 --before no-reset \
	--after no-reset --connect-attempts 0

define C6_DOWNLOAD_HINT
	@echo ""
	@echo ">>> Put the ESP32-C6 in download mode now:"
	@echo "    1. Hold module pin 18 (C6 GPIO9) to GND."
	@echo "    2. Power-cycle the board (or tap the C6_CHIP_PU pad, module pin 74, to GND)."
	@echo "    3. Release pin 18. 'make c6-monitor' would now show 'waiting for download'."
	@echo "    Waiting for the C6 (Ctrl+C to give up)..."
	@echo ""
endef

.PHONY: all keygen release publish build upload flash monitor video videos photos c6-monitor c6-info c6-backup c6-flash c6-images clean erase size devices screens restore help

# Plain `make` lists the targets; `make build` (or `make all`) compiles.
.DEFAULT_GOAL := help

all: build

build:
	@echo "VIDEO_ALLOW_WITHOUT_SPEED=$(if $(VIDEO_ALLOW_WITHOUT_SPEED),$(VIDEO_ALLOW_WITHOUT_SPEED),1 (default))"
	$(PIO) run $(foreach e,$(BUILD_ENVS),-e $(e))

# `flash` is just a more commonly-used alias for `upload`.
flash: upload

upload:
ifeq ($(PORT),)
	$(error No serial port found/specified - connect the board or pass PORT=/dev/... (see `make devices`))
endif
	@set -e; env="$(ENV)"; port="$(PORT)"; \
	if [ -z "$$env" ]; then \
		out=$$($(PIO_PYTHON) scripts/detect_env.py "$$port" "$(ESPTOOL)"); \
		env=$${out%% *}; port=$${out#* }; \
	fi; \
	echo "Environment $$env (VIDEO_ALLOW_WITHOUT_SPEED=$(if $(VIDEO_ALLOW_WITHOUT_SPEED),$(VIDEO_ALLOW_WITHOUT_SPEED),1)), port $$port"; \
	$(PIO) run -e $$env -t upload --upload-port $$port

monitor:
ifeq ($(PORT),)
	$(error No serial port found/specified - connect the board or pass PORT=/dev/... (see `make devices`))
endif
	$(PIO) device monitor --port $(PORT)

# The C6's ROM boot messages and ESP-Hosted's banner/log at 115200 baud. RTS/DTR are held
# inactive so the adapter never toggles anything, and the P4 exception decoder from
# platformio.ini is replaced by a plain pass-through (addresses here are the C6's).
# Ctrl+C to quit.
c6-monitor:
ifeq ($(C6_PORT),)
	$(error No USB-UART adapter found - connect it or pass C6_PORT=/dev/... (see `make devices`))
endif
	$(PIO) device monitor --port $(C6_PORT) --baud $(C6_BAUD) --rts 0 --dtr 0 --filter direct

c6-check-port:
ifeq ($(C6_PORT),)
	$(error No USB-UART adapter found - connect it or pass C6_PORT=/dev/... (see `make devices`))
endif

c6-info: c6-check-port
	$(C6_DOWNLOAD_HINT)
	$(C6_ESPTOOL) flash-id

c6-backup: c6-check-port
	mkdir -p $(C6_BUILD)
	$(C6_DOWNLOAD_HINT)
	$(C6_ESPTOOL) read-flash 0 ALL $(C6_BUILD)/c6_backup.bin

# Bootloader (Arduino core's ESP-IDF 5.5 C6 bootloader, DIO 40 MHz - works with any flash
# chip), partition table (Arduino default: nvs, otadata, two 1.25 MB app slots - fits a
# 4 MB C6 flash), OTA selector reset to slot 0, and the ESP-Hosted app in slot 0.
c6-images:
ifeq ($(C6_APP),)
	$(error No ESP-Hosted C6 image found in $(ARDUINO_LIBS)/hosted - build the project once so PlatformIO installs the framework)
endif
	mkdir -p $(C6_BUILD)
	$(ESPTOOL) --chip esp32c6 elf2image --flash-mode dio --flash-freq 40m --flash-size 4MB \
		-o $(C6_BUILD)/bootloader.bin $(C6_BOOTLOADER_ELF)
	$(PIO_PYTHON) $(ARDUINO_FW)/tools/gen_esp32part.py $(C6_PARTITIONS_CSV) $(C6_BUILD)/partitions.bin
	@echo "C6 app: $(C6_APP)"

c6-flash: c6-check-port c6-images
	$(C6_DOWNLOAD_HINT)
	$(C6_ESPTOOL) write-flash -z --flash-mode dio --flash-freq 40m --flash-size 4MB \
		0x0 $(C6_BUILD)/bootloader.bin \
		0x8000 $(C6_BUILD)/partitions.bin \
		0xe000 $(C6_BOOT_APP0) \
		0x10000 $(C6_APP)
	@echo "Done. Release GPIO9 (pin 18) if still held, power-cycle the board, then 'make c6-monitor'."

# Video page (README.md "Video page"): 960x400 MJPEG AVI, no sound, letterboxed to fit.
# FPS and Q (ffmpeg -q:v, 2 = best ... ~10 = smallest) can be overridden.
# FPS matches the panel's 30 Hz refresh (LCD_PCLK_HZ), so every frame is shown equally long.
# H264=1: an H.264 test file instead (raw .h264 stream, Constrained Baseline, level 3.1, one
# reference frame - what the software decoder handles; src/board_config.h "H.264 TEST").
# CRF sets the quality (18 = best ... ~28 = smallest; 26 keeps detailed scenes quick to
# decode), FASTDEC=1 turns off x264's deblocking filter, which the decoder then skips
# (faster, slightly blockier). SIZE
# encodes smaller for the PPA to scale up on the display - fewer pixels to decode:
# 960x400 (1:1), 768x320 (x1.25), 480x200 (x2) or 384x160 (x2.5).
FPS ?= 30
Q ?= 6
CRF ?= 26
SIZE ?= 960x400
VIDEO_VF = scale=960:400:force_original_aspect_ratio=decrease,pad=960:400:(ow-iw)/2:(oh-ih)/2
SIZE_W = $(word 1,$(subst x, ,$(SIZE)))
SIZE_H = $(word 2,$(subst x, ,$(SIZE)))
H264_VF = scale=$(SIZE_W):$(SIZE_H):force_original_aspect_ratio=decrease,pad=$(SIZE_W):$(SIZE_H):(ow-iw)/2:(oh-ih)/2
video:
ifeq ($(IN),)
	$(error Pass the source video: make video IN=movie.mp4 [OUT=name.avi] [FPS=30] [Q=6] [H264=1 [CRF=26] [FASTDEC=1] [SIZE=768x320]])
endif
ifeq ($(H264),1)
	ffmpeg $(FFMPEG_FLAGS) -i "$(IN)" -vf "$(H264_VF),format=yuv420p" -r $(FPS) \
		-c:v libx264 -profile:v baseline -level 3.1 -refs 1 -preset slow -crf $(CRF) \
		-g $$(( $(FPS) * 2 )) -colorspace smpte170m -color_primaries smpte170m \
		-color_trc smpte170m -color_range tv \
		$(if $(filter 1,$(FASTDEC)),-x264-params no-deblock=1) -an -f h264 \
		"$(if $(OUT),$(OUT),$(basename $(IN))_$(SIZE).h264)"
else
	ffmpeg $(FFMPEG_FLAGS) -i "$(IN)" -vf "$(VIDEO_VF)" \
		-r $(FPS) -c:v mjpeg -pix_fmt yuvj420p -q:v $(Q) -an \
		"$(if $(OUT),$(OUT),$(basename $(IN))_960x400.avi)"
endif

# Every video in the folder IN (.mp4 .mov .mkv .m4v .avi .webm .wmv .mpg .ts, not its
# subfolders) through `make video` with the same options, each written next to its
# original under the name `make video` gives it: clip.mp4 -> clip_960x400.avi, or
# clip_768x320.h264 with H264=1 SIZE=768x320 (OUT=folder: there instead). Files already
# converted are skipped, so an interrupted run picks up where it stopped, and converted
# files (*_960x400.avi) are never taken as originals.
videos:
ifeq ($(IN),)
	$(error Pass the folder of videos: make videos IN=~/Movies/trip [OUT=folder] [H264=1 [SIZE=768x320] ...])
endif
	@out="$(if $(OUT),$(OUT),$(patsubst %/,%,$(IN)))"; \
	suffix="$(if $(filter 1,$(H264)),_$(SIZE).h264,_960x400.avi)"; mkdir -p "$$out"; \
	n=0; skipped=0; failed=0; \
	for f in "$(IN)"/*; do \
		[ -f "$$f" ] || continue; \
		lower=$$(echo "$$f" | tr 'A-Z' 'a-z'); \
		case "$$lower" in *_960x400.avi) continue ;; esac; \
		case "$$lower" in *.mp4|*.mov|*.mkv|*.m4v|*.avi|*.webm|*.wmv|*.mpg|*.mpeg|*.ts) ;; *) continue ;; esac; \
		name=$$(basename "$$f"); dest="$$out/$${name%.*}$$suffix"; \
		if [ -e "$$dest" ]; then skipped=$$((skipped + 1)); continue; fi; \
		echo "== $$name -> $$(basename "$$dest")"; \
		if $(MAKE) --no-print-directory -f "$(firstword $(MAKEFILE_LIST))" video IN="$$f" OUT="$$dest" H264="$(H264)" SIZE="$(SIZE)" \
				CRF="$(CRF)" FASTDEC="$(FASTDEC)" FPS="$(FPS)" Q="$(Q)" FFMPEG_FLAGS="-nostdin -loglevel error -stats"; \
		then n=$$((n + 1)); else failed=$$((failed + 1)); rm -f "$$dest"; fi; \
	done; \
	echo "Converted $$n, skipped $$skipped (already done), failed $$failed - in $$out. Copy the *$$suffix files to the SD card's /videos folder."

# Photos page (README.md "Photos page"): every .jpg/.jpeg/.png in IN, shrunk to fit
# 960x400 (never enlarged), as baseline JPEGs the hardware decoder reads.
photos:
ifeq ($(IN),)
	$(error Pass the folder of photos: make photos IN=~/Pictures/trip [OUT=folder])
endif
	@out="$(if $(OUT),$(OUT),$(patsubst %/,%,$(IN))_960x400)"; mkdir -p "$$out"; \
	for f in "$(IN)"/*; do \
		case "$$f" in *.jpg|*.JPG|*.jpeg|*.JPEG|*.png|*.PNG) ;; *) continue ;; esac; \
		name=$$(basename "$$f"); name="$${name%.*}.jpg"; \
		echo "$$name"; \
		ffmpeg -loglevel error -y -i "$$f" \
			-vf "scale='min(960,iw)':'min(400,ih)':force_original_aspect_ratio=decrease" \
			-pix_fmt yuvj420p -q:v 3 "$$out/$$name" || exit 1; \
	done; echo "Copy $$out/*.jpg to the SD card's /photos folder."

clean:
	$(PIO) run $(foreach e,$(BUILD_ENVS),-e $(e)) -t clean

erase:
ifeq ($(PORT),)
	$(error No serial port found/specified - connect the board or pass PORT=/dev/... (see `make devices`))
endif
	@set -e; env="$(ENV)"; port="$(PORT)"; \
	if [ -z "$$env" ]; then \
		out=$$($(PIO_PYTHON) scripts/detect_env.py "$$port" "$(ESPTOOL)"); \
		env=$${out%% *}; port=$${out#* }; \
	fi; \
	$(PIO) run -e $$env -t erase --upload-port $$port

size:
	$(PIO) run $(foreach e,$(BUILD_ENVS),-e $(e)) -t size

# Firmware releases for SD-card updates (src/firmware_update.h, scripts/make_release.py).
# EAM_SIGNING_KEY: the private key, kept on this computer only (never in git) - back it up.
EAM_SIGNING_KEY ?= $(HOME)/.eam/firmware-signing-key.pem
RELEASE_ENVS := $(ENVS)
RELEASE_DIR ?= build/release
ALLOW_DEV ?=

# Once: makes the signing key (if missing) and writes its public half into the firmware
# (src/fw_signing_key.h, keys/firmware-signing-public.pem) - commit those two, then build.
keygen:
	$(PIO_PYTHON) scripts/make_release.py keygen --key "$(EAM_SIGNING_KEY)" \
		--pubkey keys/firmware-signing-public.pem --header src/fw_signing_key.h

# Builds every environment and packs them into one signed update file in build/release/:
# eam-firmware-<version>.eamfw (+ .sha256, release.json). Needs a clean, tagged commit
# (git tag v2.1.0) unless ALLOW_DEV=1.
release:
	@test -f "$(EAM_SIGNING_KEY)" || { echo "No signing key at $(EAM_SIGNING_KEY) - run make keygen first" >&2; exit 1; }
	@grep -q "BEGIN PUBLIC KEY" src/fw_signing_key.h || { echo "src/fw_signing_key.h has no public key - run make keygen" >&2; exit 1; }
	EAM_OFFICIAL_BUILD=1 $(PIO) run $(foreach e,$(RELEASE_ENVS),-e $(e))
	$(PIO_PYTHON) scripts/make_release.py pack --key "$(EAM_SIGNING_KEY)" --out $(RELEASE_DIR) \
		--pubkey keys/firmware-signing-public.pem $(if $(ALLOW_DEV),--allow-dev) $(RELEASE_ENVS)

# Puts the release from build/release/ on the website: the file and the download block on
# cnest.io/firmware/ (the cnest repo's tools/publish_firmware.py). Commit and push cnest after.
CNEST_DIR ?= ../cnest
publish:
	python3 "$(CNEST_DIR)/tools/publish_firmware.py" $(RELEASE_DIR)

devices:
	$(PIO) device list

screens:
	tools/screens/render.sh

# Back to CNEST's firmware (scripts/restore.py): checks the release file's signature,
# then writes this board's image into app0 over USB-C. Keeps the saved settings.
FILE ?=
restore:
	@test -n "$(FILE)" || { echo "Pass FILE=eam-firmware-X.Y.Z.eamfw (from https://cnest.io/firmware/)" >&2; exit 1; }
	$(PIO_PYTHON) scripts/restore.py "$(FILE)" "$(ESPTOOL)" "$(PORT)" "$(ENV)"

help:
	@echo "Targets:"
	@echo "  build    - compile the firmware (plain make shows this list)"
	@echo "  upload   - build and flash over USB-C (alias: flash). One firmware for both"
	@echo "             displays: hold BOOT 20 s, then type 399 or 340 in 'make monitor'"
	@echo "             (saved in flash; until revision, panel and rotation are set, the display stays off and it asks over serial)"
	@echo "             VIDEO_ALLOW_WITHOUT_SPEED=0 plays video/photos only with a confirmed"
	@echo "             stop (default 1: also when no bus reports a speed)"
	@echo "  monitor  - open a serial monitor"
	@echo "  video    - convert a video for the VIDEO page: make video IN=movie.mp4"
	@echo "             (H264=1: H.264 test file, .h264 - software-decoded, see board_config.h)"
	@echo "  videos   - every video in a folder: make videos IN=folder [OUT=folder] [H264=1 ...]"
	@echo "  photos   - convert photos for the PHOTOS page: make photos IN=<folder>"
	@echo "  c6-monitor - open a serial monitor on the ESP32-C6's UART (USB-UART adapter)"
	@echo "  c6-info    - C6 in download mode: show chip and flash size"
	@echo "  c6-backup  - C6 in download mode: save its flash to build/c6/c6_backup.bin"
	@echo "  c6-flash   - C6 in download mode: install the ESP-Hosted Wi-Fi firmware"
	@echo "  clean    - remove build artifacts"
	@echo "  erase    - erase the board's flash entirely"
	@echo "  size     - show RAM/flash usage for the last build"
	@echo "  devices  - list connected serial ports"
	@echo "  screens  - redraw the README's sample screens"
	@echo "  keygen   - once: make the firmware signing key (~/.eam/) and build its public half in"
	@echo "  restore  - put CNEST's firmware back over USB-C: make restore FILE=eam-firmware-X.Y.Z.eamfw"
	@echo "  release  - build every variant into one signed SD-card update file (build/release/)"
	@echo "  publish  - put that release on cnest.io/firmware/ (../cnest, or CNEST_DIR=...)"
	@echo ""
	@echo "PORT is auto-detected; override with e.g. PORT=/dev/cu.usbmodem1101"
	@echo "C6_PORT is auto-detected; override with e.g. C6_PORT=/dev/cu.usbserial-FTG5I721"
