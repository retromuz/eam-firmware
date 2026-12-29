// Video playback on the VIDEO page: MJPEG videos in AVI files from the SD card's /videos
// folder and its subfolders (media_files.h), decoded by the ESP32-P4's hardware JPEG
// decoder and shown full-screen.
//
// H.264 test: raw .h264 / .264 streams (960x400, Constrained Baseline) also play, decoded
// in software (board_config.h "H.264 TEST", `make video IN=movie.mp4 H264=1`).
//
// Files must be 960x400 MJPEG AVI (no sound - the board has no audio output). Convert
// anything else on a computer with ffmpeg (`make video IN=movie.mp4`, see README.md):
//   ffmpeg -i movie.mp4 -vf "scale=960:400:force_original_aspect_ratio=decrease,
//          pad=960:400:(ow-iw)/2:(oh-ih)/2" -r 24 -c:v mjpeg -q:v 5 -an movie.avi
//
// How it runs:
//   - A background task (core 0) reads the next video frame from the file, decodes it
//     straight into one of VIDEO_FRAME_BUFFERS landscape RGB565 buffers in PSRAM and queues
//     it with the time it is due. Frames that are already late are skipped instead of
//     decoded, so a slow card or a busy moment drops frames rather than slowing the video.
//   - main.cpp calls showFrameIfDue() as often as it can while the VIDEO page is up; a due
//     frame gets a small overlay (file name for a few seconds, a thin progress line) and is
//     shown through the display's normal rotate-and-flip path, without copying.
//   - Leaving the page, or the car moving (setAllowed(false)), pauses: the file is closed
//     and its position kept, so coming back resumes where it stopped. The position is kept
//     until power-off. next() ("Next video" in the settings overlay) starts the next file.
//   - While a file is open a shared use of the card (SdLogger::lockCardShared()) is held,
//     so the card is not handed to a computer as a USB drive mid-playback. SD logging and
//     the Wi-Fi page can use the card alongside.
#pragma once

#include <Arduino.h>

class Arduino_GFX;
class PanelDisplay;
class SdLogger;

// Drawn on top of every frame shown while set (main.cpp's settings overlay).
using MediaOverlayFn = void (*)(Arduino_GFX *gfx);

class VideoPlayer {
 public:
  // Allocates the decoder and buffers and starts the background task. Returns false (and
  // logs why) if video is unavailable; the page then just shows the reason.
  bool begin(SdLogger &logger, PanelDisplay *display);

  // The VIDEO page was shown / left.
  void enter();
  void leave();

  // The card was inserted or came back from the USB host: drop the current position and
  // resume from the point the card remembers ("<file>.video" + "<seconds>.time").
  void cardChanged();

  // "Next video" in the settings overlay: next file in /videos, from its start.
  void next();

  // false while the car is moving (or whatever main.cpp decides): playback pauses and the
  // page says why; true again resumes.
  // why: the page's second line while paused (nullptr: the car is moving).
  void setAllowed(bool allowed, const char *why = nullptr);

  // false: no file name, time left or progress line on the frames (the settings
  // overlay's "Overlays" option).
  void setInfoShown(bool shown);

  // Something to draw over every frame (the settings overlay) - playback carries on
  // underneath. nullptr = nothing.
  void setOverlay(MediaOverlayFn overlay);

  // Shows a decoded frame if one is due. Returns true if it drew and flushed one.
  bool showFrameIfDue();

  // True while frames are being shown (the page then must not draw over them).
  bool playing() const;

  // What the page shows when nothing is playing: a headline and a detail line.
  void statusText(char *line1, size_t line1Size, char *line2, size_t line2Size) const;
};
