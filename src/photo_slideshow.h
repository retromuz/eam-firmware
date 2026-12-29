// Photo slideshow on the PHOTOS page: JPEG photos from the SD card's /photos folder and its
// subfolders (media_files.h), one every PHOTO_INTERVAL_MS, scaled to fit the 960x400
// screen (letterboxed on black).
//
// Photos are decoded by the ESP32-P4's hardware JPEG decoder and scaled by its PPA. That
// decoder takes baseline JPEGs up to PHOTO_MAX_DECODE_MB of decoded RGB565 (about 3 MP at
// the default 6 MB - e.g. 2048x1536). Phone photos (12 MP and up), progressive JPEGs,
// PNG and HEIC need converting first: `make photos IN=<folder>` (README.md) writes
// 960x400-fit baseline JPEGs. Files that can't be shown are skipped (and logged).
//
// How it runs:
//   - A background task (core 0) reads the next photo, decodes it and scales it into a
//     spare frame buffer, then waits; the card is only held while the file is read.
//   - main.cpp calls showIfDue() while the PHOTOS page is up; when the current photo has
//     been on for PHOTO_INTERVAL_MS (or after next()) the prepared one is shown and the
//     task starts on the one after.
//   - Leaving the page pauses; coming back shows the last photo again and carries on.
//   - Like the video page it can be limited to a stopped car (PHOTOS_ONLY_WHEN_STOPPED).
#pragma once

#include <Arduino.h>

#include "video_player.h"  // MediaOverlayFn

class PanelDisplay;
class SdLogger;

class PhotoSlideshow {
 public:
  // Allocates the decoder, scaler and buffers and starts the background task. Returns
  // false (and logs why) if photos are unavailable; the page then shows the reason.
  bool begin(SdLogger &logger, PanelDisplay *display);

  void enter();  // PHOTOS page shown
  void leave();  // PHOTOS page left
  void next();   // "Next photo" in the settings overlay: next photo now
  // The card was inserted or came back from the USB host: list the photos again and
  // continue from the one the card remembers ("<file>.photo").
  void cardChanged();
  // false: paused, the page says why (nullptr: the car is moving).
  void setAllowed(bool allowed, const char *why = nullptr);
  // true while SD logging runs: the photo carries the breathing logging dot bottom right
  // (drawMediaLoggingDot(), ui.h), redrawn every DISPLAY_FRAME_INTERVAL_MS; the pixels
  // under it are put back when logging stops.
  void setLogging(bool logging);

  // Something to draw over the photo (the settings overlay), redrawn every
  // DISPLAY_FRAME_INTERVAL_MS so it can animate; the slideshow carries on underneath. The
  // photo buffers are not drawn on: the photo is copied into the display's own back buffer
  // and the overlay drawn there. nullptr = nothing (the photo is shown again without it).
  void setOverlay(MediaOverlayFn overlay);

  // Shows the next photo (or re-shows the current one after enter()) when it is time.
  // Returns true if it flushed a photo to the screen.
  bool showIfDue();

  // True while a photo is on screen (the page must not draw over it).
  bool showing() const;

  // What the page shows when no photo is on screen: a headline and a detail line.
  void statusText(char *line1, size_t line1Size, char *line2, size_t line2Size) const;
};
