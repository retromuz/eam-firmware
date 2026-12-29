// E46 dashboard ("ashtray") monitor, carrier board V2.5 (ESP32-P4, one 960x400 display).
// Polls a BMW MSS54HP DME over DS2/K-Line, an I-Bus tap for cluster telemetry/backlight
// dimming, a PT-CAN tap for engine torque, and a 14point7 Spartan 3 wideband O2
// controller over its own CAN bus. All four are independent - any combination can be
// connected (see BusStatus in pages.h). It also runs the board's USB-C Power Delivery
// charging port (pd_source.*) and shows that port's voltage, current and power.
// DS2 protocol and signal layouts are ported from mss54-logger/mss54_logger.py - see
// ds2_kline.* and dme_signals.* for details.
#include <Arduino_GFX_Library.h>
#include <Preferences.h>
#include <math.h>

#include <vector>

#include "app_health.h"
#include "esp_heap_caps.h"
#include "esp_core_dump.h"
#include "esp_system.h"

#include "board_config.h"
#include "board_detect.h"
#include "units.h"
#include "button.h"
#include "can_client.h"
#include "demo_data.h"
#include "display_config.h"
#include "car_clock.h"
#include "card_markers.h"
#include "dme_signals.h"
#include "diag_kline.h"
#include "ds2_kline.h"
#include "ibus_client.h"
#include "io_power.h"
#include "nav_ble.h"
#include "pages.h"
#include "pd_source.h"
#include "photo_slideshow.h"
#include "sd_logger.h"
#include "ui.h"
#include "upload_reset.h"
#include "usb_drive.h"
#include "usb_speed.h"
#include "video_player.h"
#include "wideband_client.h"
#include "wifi_portal.h"
#include "firmware_update.h"
// Settings > About: the firmware version is the git commit (scripts/git_version.py writes
// git_version.h before each PlatformIO build).
#if __has_include("git_version.h")
#include "git_version.h"
#endif
#ifndef EAM_GIT_HASH
#define EAM_GIT_HASH "unknown"
#endif
#ifndef EAM_VERSION_STR
#define EAM_VERSION_STR "0.0.0-unknown"
#endif
constexpr const char *PRODUCT_NAME = "E46 Ashtray Monitor";

namespace {
Ds2Client dme(KLINE_UART_NUM);
// The DME's raw blocks. The K-Line task (klineTask()) reads into klineBlocks and, after
// each sample, copies them to `blocks` under blocksLock; loop() decodes `blocks`.
DmeBlocks blocks;
DmeBlocks klineBlocks;
SemaphoreHandle_t blocksLock = nullptr;
float signals[SIG_COUNT];
// Which DME answers (dme_signals.h): set from its identification by the K-Line task, back
// to Unknown when it goes silent (a bench swap from one DME to another is found again).
volatile DmeKind dmeKind = DmeKind::Unknown;
// loop() -> K-Line task: what to read. K-Line task -> loop(): a finished sample.
volatile uint8_t klinePage = 0;
volatile bool klineComprehensive = false;  // SD logging: read everything
volatile bool klineOff = false;            // Settings > DME link off
volatile bool klineOk = false;             // the last sample's result
volatile uint32_t klineSampleSeq = 0;      // bumped after every sample

IBusClient ibus(IBUS_UART_NUM);
CarClock carClock;   // board clock set from the cluster clock over the I-Bus (car_clock.h)
char clockText[12];  // status row clock, e.g. "17:49"; "" until the car has given the time
CanClient can;
WidebandClient wideband;
SdLogger sdLogger;
UsbDrive usbDrive;  // shares the SD card over the programming USB port (usb_drive.h)
WifiPortal wifiPortal;  // Wi-Fi network + log download page (wifi_portal.h)
VideoPlayer videoPlayer;  // VIDEO page: MJPEG videos from the SD card (video_player.h)
PhotoSlideshow photos;    // PHOTOS page: slideshow from the SD card (photo_slideshow.h)
NavBle navBle;            // NAV page: turn-by-turn from the phone over BLE (nav_ble.h)
uint8_t *navIcon = nullptr;  // NAV_ICON_BYTES: the NAV page's copy of the current arrow (PSRAM)
uint16_t navIconId = 0;
bool navIconValid = false;
uint32_t nextWifiStatusDue = 0;
constexpr uint32_t WIFI_STATUS_INTERVAL_MS = 1000;

uint32_t nextBacklightUpdateDue = 0;
constexpr uint32_t BACKLIGHT_UPDATE_INTERVAL_MS = 250;


PdSource pdSource;  // USB-C charging port; runs in its own task (see pd_source.h)

PanelDisplay *gfx = nullptr;  // the one 960x400 screen; drawn off-screen, shown by flush()

LineGraph knockGraph;        // page 0: knock retard cyl 1-6
LineGraph vanosGraph;        // page 1: VANOS actual/target intake+exhaust
LineGraph torquePowerGraph;  // page 2: engine torque (Nm) + power (PS) history

PageButton button;  // short: next page; long: SD logging (next video on the VIDEO page); 5 s: settings
PageButton bootButton;  // the BOOT button (BOOT_BUTTON_PIN), same jobs as `button`
PageButton touchPad;    // touch pad (TOUCH_PAD_PIN, touch-pad boards), same jobs as `button`
uint8_t currentPage = DEFAULT_PAGE;  // board_config.h
uint32_t nextPageFlipDue = 0;  // PAGE_AUTO_CYCLE only
// The NAV page is not in the button order: it comes up by itself while the phone is
// navigating (or a phone is pairing) and gives way to the page it replaced afterwards.
uint8_t pageBeforeNav = DEFAULT_PAGE;
bool navWasNavigating = false;  // last loop's "navigating", for the start edge
bool navNavigating = false;     // the phone is navigating now (loop()): NAV is in the order
bool navShownByItself = false;  // the NAV page on screen came up by itself, not by the button

// The page after `page` for the button and PAGE_AUTO_CYCLE: every page, NAV only while the
// phone is navigating. From a NAV page that came up by itself, back to the one it replaced.
uint8_t nextPage(uint8_t page) {
  if (page == PAGE_NAV && navShownByItself) return pageBeforeNav;
  do page = (page + 1) % PAGE_COUNT;
  while (page == PAGE_NAV && !navNavigating);
  return page;
}

// Settings overlay (see SETTINGS_TIMEOUT_MS in board_config.h). While it is open the
// buttons drive it instead of the pages.
enum SettingsOption : uint8_t {
  SETTINGS_NEXT_MEDIA,  // "Next video" / "Next photo" - VIDEO and PHOTOS pages only
  SETTINGS_MEDIA_OVERLAYS,  // file name / time left / progress / logging dot - media pages only
  SETTINGS_LOGGING,
  SETTINGS_DME_LINK,       // K-Line to the DME on/off (off: free for an OBD tester)
  SETTINGS_PHONE_MENU,     // opens the Phone (Bluetooth) sub-menu
  SETTINGS_WIFI_MENU,      // opens the Wi-Fi sub-menu
  SETTINGS_RETRO_LOOK,
  SETTINGS_UNITS_MENU,     // opens the Units sub-menu
  SETTINGS_ABOUT_MENU,     // opens the About sub-menu
  SETTINGS_EXIT,
  // About sub-menu (information only)
  SETTINGS_ABOUT_PRODUCT,
  SETTINGS_ABOUT_VERSION,
  SETTINGS_ABOUT_DISPLAY,
  SETTINGS_ABOUT_BOARD,  // board revision (display setup), or the layout detected
  SETTINGS_ABOUT_WEBSITE,
  SETTINGS_ABOUT_CHECK_UPDATE,  // look in the SD card's /firmware folder now
  // Firmware update prompt (firmware_update.h)
  SETTINGS_UPDATE_INSTALL,
  SETTINGS_UPDATE_LATER,
  // Wi-Fi sub-menu
  SETTINGS_WIFI,
  SETTINGS_WIFI_PASSWORD,  // make a new Wi-Fi password (it is kept in flash otherwise)
  // Phone sub-menu
  SETTINGS_PAIR_PHONE,     // let a new phone pair (nav_ble.h); shows the NAV page
  SETTINGS_FORGET_PHONES,  // delete every pairing
  // Units sub-menu (units.h)
  SETTINGS_UNITS_TEMP,     // deg C / deg F
  SETTINGS_UNITS_SPEED,    // km/h / mph
  SETTINGS_BACK,           // sub-menus: back to the main menu
  SETTINGS_MAX_OPTIONS
};
bool settingsOpen = false;
uint8_t settingsSelected = 0;  // index into settingsOptions()
// Which menu the overlay shows: the main one, or a sub-menu (Wi-Fi, Phone).
enum SettingsMenu : uint8_t { MENU_MAIN, MENU_WIFI, MENU_PHONE, MENU_UNITS, MENU_ABOUT, MENU_UPDATE };
// Set when a card is mounted (boot, inserted, back from the USB drive): loop() then looks
// for a firmware update on it.
bool updateCheckDue = false;
SettingsMenu settingsMenu = MENU_MAIN;
// VIDEO / PHOTOS pages: file name, time left, progress line (and on PHOTOS the logging
// dot) on the picture. Kept in flash (loadDisplaySettings()).
bool mediaOverlays = MEDIA_OVERLAYS_DEFAULT;
uint32_t settingsLastInputMs = 0;
const char *settingsBusyText = nullptr;  // shown while an option is being carried out
const char *settingsNoticeText = nullptr;  // why an option didn't work, for a few seconds
uint32_t settingsNoticeUntilMs = 0;

uint32_t nextSampleDue = 0;
uint32_t sampleCounter = 0;  // samples handled by loop() (graphs, SD rows)
float knockAdaptAvgDeg = 0.0f;

BusStatus bus;

// DEMO_MODE (board_config.h): simulated readings replace the live ones on screen.
DemoData demo;

const IkeTelemetry &ikeData() { return DEMO_MODE ? demo.ike : ibus.ike(); }
const CanTorque &torqueData() { return DEMO_MODE ? demo.torque : can.torque(); }
PdStatus pdData() { return DEMO_MODE ? demo.pd : pdSource.status(); }

// What the screen shows: the latest readings - eased towards at every frame so needles and
// numbers glide, if DISPLAY_SMOOTHING_MS > 0 (it is 0: they jump to each new reading).
float shownSignals[SIG_COUNT];
float shownRpm = 0.0f;
float shownTorqueNm = 0.0f;
bool shownValid = false;
uint32_t lastFrameMs = 0;
uint32_t nextFrameDue = 0;

// K-Line timing (DS2_TIMING_LOG_MS): per-request and per-sample durations, summed until
// the next summary line.
struct Ds2Timing {
  static constexpr uint8_t kSources = 5;  // 03, 13, 23, 16, RAM
  uint32_t count[kSources] = {};
  uint32_t totalMs[kSources] = {};
  uint32_t maxMs[kSources] = {};
  uint32_t samples = 0;
  uint32_t sampleTotalMs = 0;
  uint32_t sampleMaxMs = 0;
  uint32_t idleMs = 0;  // between the end of one sample and the start of the next
  uint32_t failed = 0;  // samples with a request that went unanswered
  uint32_t sinceMs = 0;
  uint32_t lastSampleEndMs = 0;
} ds2Timing;

uint8_t ds2TimingSlot(DmeSource source) {
  switch (source) {
    case DmeSource::Block03: return 0;
    case DmeSource::Block13: return 1;
    case DmeSource::Block23: return 2;
    case DmeSource::Block16: return 3;
    case DmeSource::RamIgn: return 4;
    case DmeSource::None: return 0;
  }
  return 0;
}

bool fetchSourceRaw(DmeSource source, Ds2Status &status);

// Fetches one DS2 source into its slot in `blocks`. Returns false (and sets status) on
// any transport error; the caller decides whether that's fatal for this sample.
const char *lastFailedSource = "";  // the request that failed last (for the error log)

bool fetchSource(DmeSource source, Ds2Status &status) {
  uint32_t start = millis();
  bool ok = fetchSourceRaw(source, status);
  if (!ok) {
    static const char *const kNames[] = {"block 03", "block 13", "block 23", "block 16",
                                         "ignition RAM"};
    lastFailedSource = kNames[ds2TimingSlot(source)];
  }
  if (ok) {
    uint32_t ms = millis() - start;
    uint8_t slot = ds2TimingSlot(source);
    ds2Timing.count[slot]++;
    ds2Timing.totalMs[slot] += ms;
    if (ms > ds2Timing.maxMs[slot]) ds2Timing.maxMs[slot] = ms;
  }
  return ok;
}

// Called after each sample (pollPage()): adds it to the timing and logs the summary every
// DS2_TIMING_LOG_MS. Only successful samples count; the summary restarts after a gap.
void noteDs2Sample(uint32_t startMs, bool ok) {
  if (DS2_TIMING_LOG_MS == 0) return;
  uint32_t now = millis();
  Ds2Timing &t = ds2Timing;
  if (!ok) {
    t.failed++;
    t.lastSampleEndMs = now;
    return;
  }
  if (t.sinceMs == 0) t.sinceMs = startMs;
  if (t.lastSampleEndMs != 0) t.idleMs += startMs - t.lastSampleEndMs;
  t.lastSampleEndMs = now;
  uint32_t ms = now - startMs;
  t.samples++;
  t.sampleTotalMs += ms;
  if (ms > t.sampleMaxMs) t.sampleMaxMs = ms;
  uint32_t span = now - t.sinceMs;
  if (span < DS2_TIMING_LOG_MS) return;

  static const char *const kNames[Ds2Timing::kSources] = {"03", "13", "23", "16", "RAM"};
  char line[256];
  int n = snprintf(line, sizeof(line),
                   "DS2 timing (%lu s): %.1f samples/s, %lu failed, sample avg %lu ms max %lu ms "
                   "(wait between avg %lu ms)",
                   static_cast<unsigned long>(span / 1000), t.samples * 1000.0 / span,
                   static_cast<unsigned long>(t.failed),
                   static_cast<unsigned long>(t.sampleTotalMs / t.samples),
                   static_cast<unsigned long>(t.sampleMaxMs),
                   static_cast<unsigned long>(t.samples > 1 ? t.idleMs / (t.samples - 1) : 0));
  for (uint8_t i = 0; i < Ds2Timing::kSources && n > 0 && n < static_cast<int>(sizeof(line)); i++) {
    if (t.count[i] == 0) continue;
    n += snprintf(line + n, sizeof(line) - n, " | %s: %lux avg %lu ms max %lu ms", kNames[i],
                  static_cast<unsigned long>(t.count[i]),
                  static_cast<unsigned long>(t.totalMs[i] / t.count[i]),
                  static_cast<unsigned long>(t.maxMs[i]));
  }
  Serial.println(line);
  t = Ds2Timing();
}

bool fetchSourceRaw(DmeSource source, Ds2Status &status) {
  uint8_t len = 0;
  switch (source) {
    case DmeSource::Block03:
      return dme.readBlock(0x03, klineBlocks.block03, sizeof(klineBlocks.block03), len, status);
    case DmeSource::Block13:
      return dme.readBlock(0x13, klineBlocks.block13, sizeof(klineBlocks.block13), len, status);
    case DmeSource::Block23:
      return dme.readBlock(0x23, klineBlocks.block23, sizeof(klineBlocks.block23), len, status);
    case DmeSource::Block16:
      return dme.readBlock(0x16, klineBlocks.block16, sizeof(klineBlocks.block16), len, status);
    case DmeSource::RamIgn:
      return dme.readIgnitionRam(klineBlocks.ramIgn, sizeof(klineBlocks.ramIgn), len, status);
    case DmeSource::None:
      return true;
  }
  return false;
}

// What each page reads from the DME (everything else on screen comes from PT-CAN or the
// I-Bus):
//   ENGINE     03 (coolant/oil/intake temps), 23 (MAP), ignition RAM (knock retard), and 16
//              (knock adaptation, slow) every KNOCK_ADAPT_EVERY samples
//   DRIVELINE  03 (throttle actual/target, pedal fallback), 23 (VANOS), 13 (speed, lambda;
//              94-byte reply) every DS2_BLOCK13_EVERY samples and on the first after a change
//   VIDEO, PHOTOS  13 only (speed, for the stopped-car rule)  } every DS2_SLOW_PAGE_
//   TORQUE, USB-C, NAV  03 only (keeps DME red/green honest)  } INTERVAL_MS, not flat out
// With SD logging on (`comprehensive`), every block is read every sample so the log has
// the full picture. The MS43 (SIGNALS_MS43) has everything it shows in block 03, so it
// only reads that, on every page. Runs in the K-Line task; `counter` counts its samples.
bool dmeFastPage(uint8_t page) { return page == PAGE_ENGINE || page == PAGE_DRIVELINE; }

bool pollPage(uint8_t page, bool comprehensive, uint32_t counter) {
  bool ok = true;
  Ds2Status status;
  uint32_t sampleStartMs = millis();

  // Not identified yet (just started answering, or never has): ask which DME it is first.
  if (dmeKind == DmeKind::Unknown) {
    char ident[32];
    if (!dme.readIdent(ident, sizeof(ident))) {
      lastFailedSource = "identification";
      noteDs2Sample(sampleStartMs, false);
      return false;
    }
    dmeKind = dmeKindFromIdent(ident);
    Serial.printf("DME ident: %s - %s\n", ident, dmeKindName(dmeKind));
  }
  bool ms43 = dmeKind == DmeKind::Ms43;

  bool media = page == PAGE_VIDEO || page == PAGE_PHOTOS;
  static uint8_t lastBlock13Page = 0xFF;
  bool need03 = comprehensive || dmeFastPage(page) || !media || ms43;
  bool need23 = !ms43 && (comprehensive || dmeFastPage(page));
  bool needRamIgn = !ms43 && (comprehensive || page == PAGE_ENGINE);
  bool need13 = !ms43 && (comprehensive || media ||
                          (page == PAGE_DRIVELINE &&
                           (page != lastBlock13Page || counter % DS2_BLOCK13_EVERY == 0)));
  bool need16 = !ms43 && (comprehensive || page == PAGE_ENGINE) && (counter % KNOCK_ADAPT_EVERY == 0);

  const DmeSource order[] = {DmeSource::Block03, DmeSource::Block23, DmeSource::RamIgn,
                             DmeSource::Block13, DmeSource::Block16};
  const bool needed[] = {need03, need23, needRamIgn, need13, need16};
  bool first = true;
  for (uint8_t i = 0; i < sizeof(order) / sizeof(order[0]); i++) {
    if (!needed[i]) continue;
    bool got = fetchSource(order[i], status);
    if (got && order[i] == DmeSource::Block13) lastBlock13Page = page;
    if (!got) {
      ok = false;
      // No answer at all to the first request (ignition off, K-Line not connected):
      // don't wait out every other request too.
      if (first && (status == Ds2Status::Timeout || status == Ds2Status::EchoMismatch)) break;
    }
    first = false;
  }

  // Logged when the DME stops answering (or the error changes) and when it comes back,
  // not on every sample while the ignition is off.
  static bool lastOk = true;
  static Ds2Status lastStatus = Ds2Status::Ok;
  if (!ok && (lastOk || status != lastStatus)) {
    Serial.printf("DS2 read error (%s): %s\n", lastFailedSource, ds2StatusName(status));
  } else if (ok && !lastOk) {
    Serial.println("DS2: DME answering again.");
  }
  lastOk = ok;
  if (!ok) lastStatus = status;
  noteDs2Sample(sampleStartMs, ok);
  return ok;
}

void decodeAllSignals() {
  if (blocksLock != nullptr) xSemaphoreTake(blocksLock, portMAX_DELAY);
  const SignalDef *table = signalTable(dmeKind);
  for (uint8_t i = 0; i < SIG_COUNT; i++) signals[i] = decodeSignal(table[i], blocks);
  if (blocksLock != nullptr) xSemaphoreGive(blocksLock);
}

// CLOCK_FROM_PHONE: the phone's time (Bluetooth) sets the board's clock, and the cluster's
// when the cluster's minute is more than one off it (or it never reports a date).
void syncClockFromPhone(uint32_t now) {
  if (!CLOCK_FROM_PHONE || !NAV_BLE_ENABLED) return;
  static uint32_t seenSeq = 0;
  static uint32_t lastClusterSetMs = 0;
  static uint32_t busSinceMs = 0;  // when the I-Bus was first heard
  NavPhoneClock pc = navBle.phoneClock();
  if (!pc.valid) return;
  int64_t phoneNow = CarClock::epochOf(pc.year, pc.month, pc.day, pc.hour, pc.minute, pc.second) +
                     static_cast<int64_t>((now - pc.receivedMs) / 1000);
  if (pc.seq != seenSeq) {
    seenSeq = pc.seq;
    carClock.setFromPhone(phoneNow);
  }

  // The cluster: only while the car is awake, and not again straight after a try.
  uint32_t lastFrame = ibus.lastFrameMs();
  if (lastFrame == 0 || now - lastFrame > IBUS_AWAKE_WINDOW_MS) {
    busSinceMs = 0;
    return;
  }
  if (busSinceMs == 0) busSinceMs = now;
  if (lastClusterSetMs != 0 && now - lastClusterSetMs < CLOCK_CLUSTER_RETRY_MS) return;
  const IkeClock &ike = ibus.clock();
  bool off;
  if (ike.timeValid && ike.dateValid) {
    // The minute the cluster showed when its time arrived, against the phone's then.
    int64_t clusterMinute =
        CarClock::epochOf(ike.year, ike.month, ike.day, ike.hour, ike.minute, 0) / 60;
    int64_t phoneMinute = (phoneNow - static_cast<int64_t>((now - ike.timeUpdateMs) / 1000)) / 60;
    off = clusterMinute < phoneMinute - 1 || clusterMinute > phoneMinute + 1;
  } else {
    off = now - busSinceMs >= CLOCK_NO_DATE_AFTER_MS;  // no date (or time) from it at all
  }
  if (!off) return;
  if (phoneNow % 60 > 3) return;  // wait for the start of a minute, so the cluster is right
  time_t t = static_cast<time_t>(phoneNow);
  struct tm tmv;
  gmtime_r(&t, &tmv);
  ibus.setClusterClock(static_cast<uint16_t>(tmv.tm_year + 1900), tmv.tm_mon + 1, tmv.tm_mday,
                       tmv.tm_hour, tmv.tm_min);
  lastClusterSetMs = now;
  if (ike.timeValid && ike.dateValid) {
    Serial.printf("Clock: cluster showed %04u-%02u-%02u %02u:%02u - setting it to %04d-%02d-%02d "
                  "%02d:%02d from the phone.\n", ike.year, ike.month, ike.day, ike.hour, ike.minute,
                  tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour, tmv.tm_min);
  } else {
    Serial.printf("Clock: cluster has no date - setting it to %04d-%02d-%02d %02d:%02d from the "
                  "phone.\n", tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour,
                  tmv.tm_min);
  }
}

// While a DS2 request waits for the DME, give the CPU to everything else (loop() runs on
// regardless: the screen, buttons and the other buses no longer wait for the K-Line).
void klineYield() { vTaskDelay(1); }
float resolveRpm(bool &fromIbus);

// The K-Line in its own task, so samples run back to back instead of waiting for screen
// redraws in loop() (that wait was ~86 ms per sample). Paces samples SAMPLE_INTERVAL_MS
// apart from start to start (back to back when slower), asks a silent DME only every
// DS2_RETRY_WHEN_SILENT_MS, and leaves the K-Line alone while the DME link is off.
void klineTask(void *) {
  uint32_t counter = 0;
  uint32_t lastStartMs = 0;
  uint32_t nextTryMs = 0;
  uint8_t failsInRow = 0;
  bool ok = klineOk;  // the DME counts as answering
  for (;;) {
    // The phone's diagnosis request first (diag_kline.h): one K-Line exchange, between samples.
    {
      bool fromIbus;
      diagKlineService(dme, navBle, klineOff, resolveRpm(fromIbus));
    }
    if (klineOff) {
      klineOk = ok = false;
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    uint32_t now = millis();
    if (!ok && static_cast<int32_t>(now - nextTryMs) < 0) {
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }
    // Flat out on the pages that show DME readings; a status check now and then on the rest.
    uint32_t interval = (klineComprehensive || dmeFastPage(klinePage)) ? SAMPLE_INTERVAL_MS
                                                                       : DS2_SLOW_PAGE_INTERVAL_MS;
    if (lastStartMs != 0 && now - lastStartMs < interval) {
      uint32_t wait = interval - (now - lastStartMs);
      vTaskDelay(pdMS_TO_TICKS(wait < 50 ? wait : 50));  // short steps: a page change counts
      continue;
    }
    lastStartMs = millis();
    bool sampleOk = pollPage(klinePage, klineComprehensive, counter++);
    if (sampleOk) {
      failsInRow = 0;
      ok = true;
      xSemaphoreTake(blocksLock, portMAX_DELAY);
      blocks = klineBlocks;  // only whole samples: a failed one may hold a partial reply
      xSemaphoreGive(blocksLock);
    } else if (failsInRow < 255) {
      failsInRow++;
    }
    // A stray miss: try again straight away and keep the last readings. Gone only after
    // DS2_FAILS_BEFORE_SILENT misses in a row (or at once when it wasn't answering).
    if (!sampleOk && (!ok || failsInRow >= DS2_FAILS_BEFORE_SILENT)) {
      ok = false;
      dmeKind = DmeKind::Unknown;  // identified again when it answers
      nextTryMs = millis() + DS2_RETRY_WHEN_SILENT_MS;
    }
    klineOk = ok;
    klineSampleSeq = klineSampleSeq + 1;
  }
}

// Engine speed from the fastest source that is live: PT-CAN DME1 (every 10-20 ms), then
// the DME over the K-Line (one reading per sample, ~1-2 a second), then the cluster's I-Bus
// broadcast (every ~2 s; shown in blue with a "*").
float resolveRpm(bool &fromIbus) {
  fromIbus = false;
  if (!DEMO_MODE) {
    const CanEngine &engine = can.engine();
    if (engine.rpmValid && millis() - engine.rpmUpdateMs < CAN_RPM_STALE_AFTER_MS) return engine.rpm;
  }
  if (bus.dme) return signals[SIG_ENGINE_SPEED];
  const IkeTelemetry &ike = ikeData();
  bool fresh = ike.speedRpmValid && (millis() - ike.speedRpmUpdateMs < IBUS_STALE_AFTER_MS);
  if (bus.ibus && fresh) {
    fromIbus = true;
    return static_cast<float>(ike.rpm);
  }
  return 0.0f;
}

// Power (PS, metric horsepower) derived from torque and RPM: Power[W] = Torque[Nm] *
// angular velocity[rad/s] = Torque * 2*pi*rpm/60; 1 PS = 735.49875 W. Computed from
// first principles (not a recalled magic constant) to avoid any transcription error.
float computePowerPs(float torqueNm, float rpm) {
  float powerW = torqueNm * rpm * (2.0f * PI / 60.0f);
  return powerW / 735.49875f;
}

// CSV schema lives here (not in sd_logger.*) because it's the one place that already
// knows about every signal source - see sd_logger.h for why that split was chosen.
// Columns: millis, time (car clock, blank until known), page, <bus flags>, all 28 DME signals (blank if DME down), resolved
// RPM + its source, I-Bus IKE telemetry (blank if stale/absent), CAN torque/power (blank
// if stale/absent), wideband O2, USB-C port voltage/current/power.
void writeSdHeader() {
  sdLogger.beginRow();
  sdLogger.field("millis");
  sdLogger.field("time");
  sdLogger.field("page");
  sdLogger.field("dme_connected");
  sdLogger.field("ibus_connected");
  sdLogger.field("can_connected");
  sdLogger.field("wideband_connected");
  for (uint8_t i = 0; i < SIG_COUNT; i++) sdLogger.field(SIGNALS[i].name);
  sdLogger.field("resolved_rpm");
  sdLogger.field("rpm_source");
  sdLogger.field("ibus_ambient_c");
  sdLogger.field("ibus_coolant_c");
  sdLogger.field("ibus_speed_kmh");
  sdLogger.field("ibus_rpm");
  sdLogger.field("can_torque_nm");
  sdLogger.field("can_power_ps");
  sdLogger.field("wideband_lambda");
  sdLogger.field("wideband_temp_c");
  sdLogger.field("wideband_status");
  sdLogger.field("usb_voltage_v");
  sdLogger.field("usb_current_a");
  sdLogger.field("usb_power_w");
  sdLogger.field("usb_state");
  sdLogger.endRow();
}

void writeSdRow() {
  bool rpmFromIbus;
  float rpm = resolveRpm(rpmFromIbus);

  sdLogger.beginRow();
  sdLogger.field(millis());
  char timestamp[24];
  carClock.formatTimestamp(timestamp, sizeof(timestamp));
  if (timestamp[0] != '\0') {
    sdLogger.field(timestamp);
  } else {
    sdLogger.emptyField();
  }
  sdLogger.field(static_cast<int32_t>(currentPage));
  sdLogger.field(bus.dme);
  sdLogger.field(bus.ibus);
  sdLogger.field(bus.canBus);
  sdLogger.field(bus.wideband);

  for (uint8_t i = 0; i < SIG_COUNT; i++) {
    if (bus.dme && isfinite(signals[i])) {  // NAN: not from this DME (the MS43)
      sdLogger.field(signals[i], 2);
    } else {
      sdLogger.emptyField();
    }
  }

  if (bus.dme) {
    sdLogger.field(rpm, 0);
    sdLogger.field("DME");
  } else if (rpmFromIbus) {
    sdLogger.field(rpm, 0);
    sdLogger.field("IBUS");
  } else {
    sdLogger.emptyField();
    sdLogger.field("NONE");
  }

  const IkeTelemetry &ike = ikeData();
  bool tempFresh = ike.tempValid && (millis() - ike.tempUpdateMs < IBUS_TEMP_STALE_AFTER_MS);
  if (tempFresh) {
    sdLogger.field(static_cast<int32_t>(ike.ambientTempC));
    sdLogger.field(static_cast<int32_t>(ike.coolantTempC));
  } else {
    sdLogger.emptyField();
    sdLogger.emptyField();
  }
  bool speedRpmFresh =
      ike.speedRpmValid && (millis() - ike.speedRpmUpdateMs < IBUS_STALE_AFTER_MS);
  if (speedRpmFresh) {
    sdLogger.field(static_cast<int32_t>(ike.speedKmh));
    sdLogger.field(static_cast<int32_t>(ike.rpm));
  } else {
    sdLogger.emptyField();
    sdLogger.emptyField();
  }

  const CanTorque &torque = torqueData();
  bool canFresh = torque.valid && (millis() - torque.updateMs < CAN_STALE_AFTER_MS);
  if (canFresh) {
    sdLogger.field(torque.torqueNm, 1);
    sdLogger.field(computePowerPs(torque.torqueNm, rpm), 1);
  } else {
    sdLogger.emptyField();
    sdLogger.emptyField();
  }

  // Wideband O2 (14point7 Spartan 3) - logged whenever the Spartan 3 itself reports a
  // valid (non-warm-up) reading, left blank otherwise, same "not available" convention
  // as every other unconfirmed/disconnected signal in this project.
  const WidebandLambda &wb = wideband.lambda();
  bool wbFresh = wb.valid && (millis() - wb.updateMs < WIDEBAND_STALE_AFTER_MS);
  if (wbFresh) {
    sdLogger.field(wb.lambda, 3);
    sdLogger.field(wb.sensorTempC, 0);
    sdLogger.field(static_cast<int32_t>(wb.status));
  } else {
    sdLogger.emptyField();
    sdLogger.emptyField();
    sdLogger.emptyField();
  }

  // USB-C charging port. Voltage is the converter's set-point (0 when the port is off);
  // current and power are blank when current sensing is disabled.
  PdStatus pd = pdData();
  sdLogger.field(pd.voltageMv / 1000.0f, 2);
  if (pd.currentValid) {
    sdLogger.field(pd.currentMa / 1000.0f, 2);
    sdLogger.field(pd.powerMw / 1000.0f, 2);
  } else {
    sdLogger.emptyField();
    sdLogger.emptyField();
  }
  sdLogger.field(pdStateName(pd.state));

  sdLogger.endRow();
}

void updateGraphs(uint8_t page) {
  if (page == PAGE_ENGINE) {
    float knock[6] = {signals[SIG_KNOCK_RETARD_1], signals[SIG_KNOCK_RETARD_2],
                       signals[SIG_KNOCK_RETARD_3], signals[SIG_KNOCK_RETARD_4],
                       signals[SIG_KNOCK_RETARD_5], signals[SIG_KNOCK_RETARD_6]};
    knockGraph.addSample(knock);
    knockAdaptAvgDeg = (signals[SIG_KNOCK_ADAPT_1] + signals[SIG_KNOCK_ADAPT_2] +
                        signals[SIG_KNOCK_ADAPT_3] + signals[SIG_KNOCK_ADAPT_4] +
                        signals[SIG_KNOCK_ADAPT_5] + signals[SIG_KNOCK_ADAPT_6]) /
                       6.0f;
  } else if (page == PAGE_DRIVELINE) {
    float vanos[4] = {signals[SIG_INTAKE_VANOS_ACTUAL_BANK_1],
                       signals[SIG_INTAKE_VANOS_TARGET_BANK_1],
                       signals[SIG_EXHAUST_VANOS_ACTUAL_BANK_1],
                       signals[SIG_EXHAUST_VANOS_TARGET_BANK_1]};
    // MS43: intake about +60..+155, exhaust about -12..-108 deg crank. The exhaust goes
    // on the graph without its sign so both fit one scale (vanosGraph, loop()).
    if (bus.dme && bus.dmeMs43) vanos[2] = -vanos[2];
    vanosGraph.addSample(vanos);
  } else if (page == PAGE_TORQUE && bus.canBus && torqueData().valid) {
    bool rpmFromIbus;
    float rpm = resolveRpm(rpmFromIbus);
    float tp[2] = {torqueData().torqueNm, computePowerPs(torqueData().torqueNm, rpm)};
    torquePowerGraph.addSample(tp);
  }
}

// Moves the shown values towards the latest readings by the time since the last frame.
void easeShownValues(uint32_t now) {
  bool rpmFromIbus;
  float rpm = resolveRpm(rpmFromIbus);
  float torque = torqueData().torqueNm;
  float dtMs = static_cast<float>(now - lastFrameMs);
  lastFrameMs = now;
  float k = 1.0f;
  if (shownValid && DISPLAY_SMOOTHING_MS > 0) {
    k = 1.0f - expf(-dtMs / static_cast<float>(DISPLAY_SMOOTHING_MS));
  }
  shownValid = true;
  auto ease = [k](float &shown, float target) {
    shown = (isfinite(shown) && isfinite(target)) ? shown + (target - shown) * k : target;
  };
  for (uint8_t i = 0; i < SIG_COUNT; i++) ease(shownSignals[i], signals[i]);
  ease(shownRpm, rpm);
  ease(shownTorqueNm, torque);
}

// ---------------------------------------------------------------------------
// Last page across power cycles (PAGE_REMEMBER): kept in the internal flash (NVS, key
// "page"), read at power-on and saved PAGE_SAVE_DELAY_MS after the page stops changing,
// so clicking through the pages writes once, not once per page. NVS spreads its writes
// over its whole partition, so this is a few bytes per change with no practical wear.
constexpr const char *PREFS_NAMESPACE = "e46dash";
constexpr const char *PREFS_PAGE = "page";
constexpr const char *PREFS_PAGE_LAYOUT = "pageLayout";   // PAGE_LAYOUT the page was saved in
int pageSaved = -1;           // the page in flash (-1: none / unknown)
uint32_t pageChangedMs = 0;   // when currentPage last changed

// A page number saved under an older PAGE_LAYOUT -> the same page now (-1: no such page).
// Layout 1 (also the SD card marker's): 0 engine, 1 driveline, 2 torque, 3 USB-C,
// 4 video, 5 photos, 6 nav.
int pageFromLayout(int page, uint8_t layout) {
  if (page < 0) return -1;
  if (layout == 1) {
    static const int8_t kFromLayout1[] = {PAGE_ENGINE, PAGE_DRIVELINE, PAGE_TORQUE, PAGE_USB_C,
                                          PAGE_VIDEO, PAGE_PHOTOS, PAGE_NAV};
    page = page < static_cast<int>(sizeof(kFromLayout1)) ? kFromLayout1[page] : -1;
  }
  return page >= 0 && page < PAGE_COUNT && page != PAGE_NAV ? page : -1;  // NAV: never resumed
}

// The page in flash, or -1 if none is saved (or it isn't one of the pages). Saved before
// PAGE_LAYOUT existed = layout 1.
int loadSavedPage() {
  Preferences prefs;
  int page = -1;
  uint8_t layout = 1;
  if (prefs.begin(PREFS_NAMESPACE, true)) {  // read-only; fails until something is saved
    page = prefs.getUChar(PREFS_PAGE, 0xFF);
    layout = prefs.getUChar(PREFS_PAGE_LAYOUT, 1);
    prefs.end();
  }
  return page == 0xFF ? -1 : pageFromLayout(page, layout);
}

void savePage(uint8_t page) {
  Preferences prefs;
  bool ok = prefs.begin(PREFS_NAMESPACE, false) && prefs.putUChar(PREFS_PAGE, page) == 1 &&
            prefs.putUChar(PREFS_PAGE_LAYOUT, PAGE_LAYOUT) == 1;
  prefs.end();
  if (ok) {
    pageSaved = page;
  } else {
    Serial.println("Page: could not save to flash (NVS)");
    pageSaved = page;  // don't retry every loop; the next page change tries again
  }
}

// Before this was kept in flash it was a marker file on the SD card (".4.page"): read it
// once, at the first boot without a page in flash, so the dashboard stays where it was.
int pageFromOldCardMarker() {
  if (!bus.sdCardPresent || !sdLogger.lockCard(1000)) return -1;
  String value = card_markers::get(sdLogger.cardFs(), card_markers::PAGE);
  sdLogger.unlockCard();
  char *end = nullptr;
  long page = strtol(value.c_str(), &end, 10);
  if (value.length() == 0 || *end != '\0') return -1;
  return pageFromLayout(static_cast<int>(page), 1);   // the marker predates the NAV page
}

// Called from loop(): saves the page once it has been on screen for PAGE_SAVE_DELAY_MS.
void pollPageMemory() {
  if (!PAGE_REMEMBER || pageSaved == currentPage || currentPage == PAGE_NAV) return;
  if (millis() - pageChangedMs < PAGE_SAVE_DELAY_MS) return;
  savePage(currentPage);
}

void setPage(uint8_t page);
void renderCurrentPage();

// The card is back (inserted, or returned from the USB host): reload what it remembers.
void cardReturned() {
  updateCheckDue = true;  // a firmware update on it? (loop())
  firmwareUpdate.clearSkip();  // card taken out and put back: offer it again
  card_markers::forget();
  videoPlayer.cardChanged();
  photos.cardChanged();
}

// No card mounted: try to mount one now (SdLogger::tryMount()). Returns true if a card is
// mounted afterwards; a newly found card is handled like one that was inserted.
bool tryCardNow(bool *attempted = nullptr) {
  if (attempted != nullptr) *attempted = true;
  if (sdLogger.cardPresent()) return true;
  if (!sdLogger.tryMount(attempted)) return false;
  bus.sdCardPresent = true;
  cardReturned();
  return true;
}

// Switches pages, pausing / resuming video playback as the VIDEO page is left / shown,
// and remembers the new page on the card.
void setPage(uint8_t page) {
  if (page == currentPage) return;
  if (page == PAGE_NAV) {
    pageBeforeNav = currentPage;  // where it goes back to (nextPage())
    navShownByItself = false;     // by the button, unless the caller says otherwise
  }
  if (currentPage == PAGE_VIDEO) videoPlayer.leave();
  if (currentPage == PAGE_PHOTOS) photos.leave();
  currentPage = page;
  pageChangedMs = millis();  // saved to flash once it stays (pollPageMemory())
  // The media pages read the card: if none is mounted, have a go now.
  if (currentPage == PAGE_VIDEO || currentPage == PAGE_PHOTOS) tryCardNow();
  if (currentPage == PAGE_VIDEO) videoPlayer.enter();
  if (currentPage == PAGE_PHOTOS) photos.enter();
}

// Video plays only while the car is stopped (VIDEO_STOPPED_BELOW_KMH): vehicle speed from
// the DME, or the cluster's broadcast on the I-Bus, whichever is live - the higher of the
// two if both. With no speed source at all (car off, bench) it follows
// VIDEO_ALLOW_WITHOUT_SPEED. DEMO_MODE's simulated speed is ignored.
bool videoAllowedBySpeed() {
  if (DEMO_MODE) return true;
  bool known = false;
  float kmh = 0.0f;
  if (bus.dme && isfinite(signals[SIG_VEHICLE_SPEED])) {
    known = true;
    kmh = signals[SIG_VEHICLE_SPEED];
  }
  const IkeTelemetry &ike = ibus.ike();
  bool ikeFresh = ike.speedRpmValid && (millis() - ike.speedRpmUpdateMs < IBUS_STALE_AFTER_MS);
  if (bus.ibus && ikeFresh) {
    known = true;
    if (ike.speedKmh > kmh) kmh = ike.speedKmh;
  }
  if (!known) return VIDEO_ALLOW_WITHOUT_SPEED;
  return kmh < VIDEO_STOPPED_BELOW_KMH;
}

// The options the settings overlay offers on the current page, in order. Returns the count.
uint8_t settingsOptions(SettingsOption out[SETTINGS_MAX_OPTIONS]) {
  uint8_t n = 0;
  switch (settingsMenu) {
    case MENU_WIFI:
      out[n++] = SETTINGS_WIFI;
      out[n++] = SETTINGS_WIFI_PASSWORD;
      out[n++] = SETTINGS_BACK;
      return n;
    case MENU_PHONE:
      out[n++] = SETTINGS_PAIR_PHONE;
      out[n++] = SETTINGS_FORGET_PHONES;
      out[n++] = SETTINGS_BACK;
      return n;
    case MENU_UNITS:
      out[n++] = SETTINGS_UNITS_TEMP;
      out[n++] = SETTINGS_UNITS_SPEED;
      out[n++] = SETTINGS_BACK;
      return n;
    case MENU_ABOUT:
      out[n++] = SETTINGS_ABOUT_PRODUCT;
      out[n++] = SETTINGS_ABOUT_VERSION;
      out[n++] = SETTINGS_ABOUT_DISPLAY;
      out[n++] = SETTINGS_ABOUT_BOARD;
      out[n++] = SETTINGS_ABOUT_WEBSITE;
      out[n++] = SETTINGS_ABOUT_CHECK_UPDATE;
      out[n++] = SETTINGS_BACK;
      return n;
    case MENU_UPDATE:
      out[n++] = SETTINGS_UPDATE_INSTALL;
      out[n++] = SETTINGS_UPDATE_LATER;
      return n;
    default:
      break;
  }
  if (currentPage == PAGE_VIDEO || currentPage == PAGE_PHOTOS) {
    out[n++] = SETTINGS_NEXT_MEDIA;
    out[n++] = SETTINGS_MEDIA_OVERLAYS;
  }
  out[n++] = SETTINGS_LOGGING;
  out[n++] = SETTINGS_DME_LINK;
  if (NAV_BLE_ENABLED) out[n++] = SETTINGS_PHONE_MENU;
  if (WIFI_PORTAL_ENABLED) out[n++] = SETTINGS_WIFI_MENU;
  out[n++] = SETTINGS_RETRO_LOOK;
  out[n++] = SETTINGS_UNITS_MENU;
  out[n++] = SETTINGS_ABOUT_MENU;
  out[n++] = SETTINGS_EXIT;
  return n;
}

// Opens a menu with `option` highlighted (the first one if it isn't there).
void showSettingsMenu(SettingsMenu menu, SettingsOption option) {
  settingsMenu = menu;
  settingsSelected = 0;
  SettingsOption options[SETTINGS_MAX_OPTIONS];
  uint8_t count = settingsOptions(options);
  for (uint8_t i = 0; i < count; i++) {
    if (options[i] == option) settingsSelected = i;
  }
  settingsNoticeText = nullptr;
  renderCurrentPage();
}

// Draws the settings overlay on `g`: over the page here, and over each video frame /
// photo (VideoPlayer / PhotoSlideshow::setOverlay()), so playback carries on underneath.
void drawSettingsOverlayOn(Arduino_GFX *g);

// What goes over each video frame / photo: the firmware ring (status row's place, on a
// small dark disc so it shows on any picture) and the settings overlay, when they're up.
void drawMediaOverlays(Arduino_GFX *g) {
  if (bus.fwUpdatePercent >= 0) {
    const int16_t cx = g->width() / 2;
    g->fillCircle(cx, STATUS_ROW_CENTER_Y, FIRMWARE_RING_R + 3, RGB565_BLACK);
    drawFirmwareRing(g, cx, STATUS_ROW_CENTER_Y, static_cast<uint8_t>(bus.fwUpdatePercent));
  }
  if (settingsOpen) drawSettingsOverlayOn(g);
}

// Hands the video player and slideshow drawMediaOverlays() while it has something to draw.
void refreshMediaOverlays() {
  MediaOverlayFn fn = settingsOpen || bus.fwUpdatePercent >= 0 ? drawMediaOverlays : nullptr;
  videoPlayer.setOverlay(fn);
  photos.setOverlay(fn);
}

void drawSettingsOverlayOn(Arduino_GFX *g) {
  SettingsOption options[SETTINGS_MAX_OPTIONS];
  uint8_t count = settingsOptions(options);
  if (settingsSelected >= count) settingsSelected = count - 1;  // page changed underneath
  SettingsRow rows[SETTINGS_MAX_OPTIONS];
  for (uint8_t i = 0; i < count; i++) {
    switch (options[i]) {
      case SETTINGS_NEXT_MEDIA:
        rows[i] = {currentPage == PAGE_VIDEO ? "Next video" : "Next photo", ""};
        break;
      case SETTINGS_MEDIA_OVERLAYS:
        rows[i] = {"Overlays", mediaOverlays ? "ON" : "OFF"};
        break;
      case SETTINGS_LOGGING:
        rows[i] = {"SD logging", sdLogger.isLogging()   ? "ON"
                                 : sdLogger.usbShared() ? "USB DRIVE"
                                 : sdLogger.cardPresent() ? "OFF"
                                                          : "NO CARD"};
        break;
      case SETTINGS_DME_LINK:
        rows[i] = {"DME link (K-Line)", bus.dmeOff ? "OFF" : "ON"};
        break;
      case SETTINGS_WIFI:
        rows[i] = {"Wi-Fi", wifiPortal.running() ? "ON" : "OFF"};
        break;
      case SETTINGS_WIFI_PASSWORD:
        rows[i] = {"New Wi-Fi password", ""};
        break;
      case SETTINGS_RETRO_LOOK:
        rows[i] = {"Retro look", gfx->smoothText() ? "OFF" : "ON"};
        break;
      case SETTINGS_UNITS_MENU: {
        static char units[20];
        snprintf(units, sizeof(units), "%s, %s >", g_unitsFahrenheit ? "F" : "C",
                 g_unitsMiles ? "MPH" : "KM/H");
        rows[i] = {"Units", units};
        break;
      }
      case SETTINGS_UNITS_TEMP:
        rows[i] = {"Temperature", g_unitsFahrenheit ? "F" : "C"};
        break;
      case SETTINGS_UNITS_SPEED:
        rows[i] = {"Speed", g_unitsMiles ? "MPH" : "KM/H"};
        break;
      case SETTINGS_WIFI_MENU:
        rows[i] = {"Wi-Fi", wifiPortal.running() ? "ON >" : "OFF >"};
        break;
      case SETTINGS_PHONE_MENU: {
        NavState nav = navBle.snapshot();
        static char phone[20];
        if (nav.pairing) {
          snprintf(phone, sizeof(phone), "PAIRING >");
        } else if (nav.authenticated) {
          snprintf(phone, sizeof(phone), "CONNECTED >");
        } else {
          snprintf(phone, sizeof(phone), "%u PAIRED >", nav.pairedPhones);
        }
        rows[i] = {"Phone", phone};
        break;
      }
      case SETTINGS_ABOUT_MENU:
        rows[i] = {"About", ">"};
        break;
      case SETTINGS_ABOUT_PRODUCT:
        rows[i] = {"Product", PRODUCT_NAME};
        break;
      case SETTINGS_ABOUT_VERSION:
        static char fw[48];
        // "custom" on a build of your own (not `make release`): the phone app leaves it alone.
        snprintf(fw, sizeof(fw), "%s%s (%s)", EAM_VERSION_STR,
                 FirmwareUpdate::officialBuild() ? "" : " custom", EAM_GIT_HASH);
        rows[i] = {"Firmware", fw};
        break;
      case SETTINGS_ABOUT_WEBSITE:
        rows[i] = {"Website", "cnest.io"};
        break;
      case SETTINGS_ABOUT_CHECK_UPDATE:
        rows[i] = {"Check SD card for update", ""};
        break;
      case SETTINGS_UPDATE_INSTALL: {
        static char install[40];
        snprintf(install, sizeof(install), "Install %s", firmwareUpdate.version());
        rows[i] = {install, ""};
        break;
      }
      case SETTINGS_UPDATE_LATER:
        rows[i] = {"Not now", ""};
        break;
      case SETTINGS_ABOUT_DISPLAY:
        rows[i] = {"Display", EAM_PANEL == 340 ? "3.4\" 412x960" : "3.99\" 400x960"};
        break;
      case SETTINGS_ABOUT_BOARD: {
        // The revision set in display setup; with none set, the layout detected at start-up.
        static char board[24];
        if (boardRevision() != 0) {
          snprintf(board, sizeof(board), "%s", boardRevisionName(boardRevision()));
        } else {
          snprintf(board, sizeof(board), "auto (%s)", BOARD_TOUCH_PAD ? "touch pad" : "early");
        }
        rows[i] = {"Board", board};
        break;
      }
      case SETTINGS_BACK:
        rows[i] = {"< Back", ""};
        break;
      case SETTINGS_PAIR_PHONE: {
        NavState nav = navBle.snapshot();
        static char paired[16];
        snprintf(paired, sizeof(paired), "%u PAIRED", nav.pairedPhones);
        rows[i] = {"Pair phone", nav.pairing ? "OPEN" : nav.pairedPhones > 0 ? paired : ""};
        break;
      }
      case SETTINGS_FORGET_PHONES:
        rows[i] = {"Forget phones", ""};
        break;
      default:
        rows[i] = {"Exit", ""};
        break;
    }
  }
  const char *hint = settingsBusyText;
  if (hint == nullptr && settingsNoticeText != nullptr &&
      static_cast<int32_t>(millis() - settingsNoticeUntilMs) < 0) {
    hint = settingsNoticeText;
  }
  // Fill the highlighted option as the button is held: full at BUTTON_LONG_PRESS_MS,
  // when letting go selects it.
  uint32_t held = button.heldMs();
  if (BOOT_BUTTON_PIN >= 0 && bootButton.heldMs() > held) held = bootButton.heldMs();
  if (TOUCH_PAD_PIN >= 0 && touchPad.heldMs() > held) held = touchPad.heldMs();
  float progress = static_cast<float>(held) / static_cast<float>(BUTTON_LONG_PRESS_MS);
  const char *title = settingsMenu == MENU_WIFI    ? "SETTINGS > WI-FI"
                      : settingsMenu == MENU_PHONE ? "SETTINGS > PHONE"
                      : settingsMenu == MENU_UNITS ? "SETTINGS > UNITS"
                      : settingsMenu == MENU_ABOUT ? "SETTINGS > ABOUT"
                      : settingsMenu == MENU_UPDATE ? "FIRMWARE UPDATE"
                                                   : "SETTINGS";
  uint32_t idle = millis() - settingsLastInputMs;
  float timeLeft = idle >= SETTINGS_TIMEOUT_MS
                       ? 0.0f
                       : 1.0f - static_cast<float>(idle) / static_cast<float>(SETTINGS_TIMEOUT_MS);
  drawSettingsOverlay(g, title, rows, count, settingsSelected, progress, hint, timeLeft);
}

void renderCurrentPage() {
  // While a video plays, its frames are the screen (VideoPlayer::showFrameIfDue()).
  if (currentPage == PAGE_VIDEO && videoPlayer.playing()) return;
  if (currentPage == PAGE_PHOTOS && photos.showing()) return;
  if (!shownValid) easeShownValues(millis());
  carClock.formatClock(clockText, sizeof(clockText));
  bus.clockText = clockText;
  static char dateText[12];
  carClock.formatDate(dateText, sizeof(dateText));
  bus.dateText = dateText;
  {
    static char batteryText[8];
    float v = ibus.batteryVolts();
    bool fresh = !DEMO_MODE && ibus.batteryValid() &&
                 millis() - ibus.batteryUpdateMs() < BATTERY_STALE_AFTER_MS;
    if (fresh) {
      snprintf(batteryText, sizeof(batteryText), "%.1fV", static_cast<double>(v));
      bus.batteryText = batteryText;
      bus.batteryAlarm = v < BATTERY_LOW_V || v > BATTERY_HIGH_V;
    } else {
      bus.batteryText = "";
      bus.batteryAlarm = false;
    }
  }
  // Fresh PT-CAN engine readings (pages fall back to these when the K-Line has none).
  {
    const CanEngine &e = can.engine();
    uint32_t t = millis();
    bool dme2 = !DEMO_MODE && e.dme2Valid && t - e.dme2UpdateMs < CAN_STALE_AFTER_MS;
    bool oil = !DEMO_MODE && e.oilValid && t - e.oilUpdateMs < CAN_STALE_AFTER_MS;
    bus.canCoolantC = dme2 ? e.coolantC : NAN;
    bus.canPedalPercent = dme2 ? e.pedalPercent : NAN;
    bus.canOilC = oil ? e.oilC : NAN;
  }
  PdStatus pd = pdData();
  bool rpmFromIbus;
  resolveRpm(rpmFromIbus);
  if (currentPage == PAGE_ENGINE) {
    renderPage0(gfx, shownSignals, bus, ikeData(), shownRpm, rpmFromIbus, knockGraph,
                knockAdaptAvgDeg, pd);
  } else if (currentPage == PAGE_DRIVELINE) {
    renderPage1(gfx, shownSignals, bus, ikeData(), vanosGraph, pd);
  } else if (currentPage == PAGE_TORQUE) {
    CanTorque torque = torqueData();
    torque.torqueNm = shownTorqueNm;
    renderPage2(gfx, bus, torque, computePowerPs(shownTorqueNm, shownRpm), torquePowerGraph, pd);
  } else if (currentPage == PAGE_VIDEO) {
    char line1[40];
    char line2[96];
    videoPlayer.statusText(line1, sizeof(line1), line2, sizeof(line2));
    renderMediaPage(gfx, bus, "VIDEO", line1, line2, "Long press: settings / next video");
  } else if (currentPage == PAGE_PHOTOS) {
    char line1[40];
    char line2[96];
    photos.statusText(line1, sizeof(line1), line2, sizeof(line2));
    renderMediaPage(gfx, bus, "PHOTOS", line1, line2, "Long press: settings / next photo");
  } else if (currentPage == PAGE_NAV) {
    NavState nav = navBle.snapshot();
    // Copy the arrow only when the manoeuvre names a different one.
    if (navIcon != nullptr && nav.hasIcon && (!navIconValid || navIconId != nav.iconId)) {
      navIconValid = navBle.copyIcon(nav.iconId, navIcon);
      navIconId = nav.iconId;
    }
    bool iconShown = nav.hasIcon && navIconValid && navIconId == nav.iconId;
    renderNavPage(gfx, bus, nav, iconShown ? navIcon : nullptr, millis(), pd);
  } else {  // PAGE_USB_C
    renderPage3(gfx, bus, pd);
  }
  // SD logging indicator: breathes while logging (pages draw it at full brightness).
  if (sdLogger.isLogging()) drawSdIndicator(gfx, bus, sdBreatheBrightness(millis()));
  if (DEMO_MODE) {
    // Bottom right, just left of the SD card indicator, so a demo is never mistaken
    // for real readings.
    gfx->setTextSize(2);
    gfx->setTextColor(RGB565_RED);
    gfx->setCursor(SCREEN_WIDTH - 44 - 4 * 12, SCREEN_HEIGHT - 26);
    gfx->print("DEMO");
  }
  if (settingsOpen) drawSettingsOverlayOn(gfx);
  gfx->flush();
}

// Redraws the screen every DISPLAY_FRAME_INTERVAL_MS with the shown values eased one step
// further. Runs from loop() and from the DS2 idle hook (via pollButtons()), so the
// screen keeps moving while a K-Line exchange is waiting for the DME.
// A full-screen message (e.g. a firmware update that failed) stays up until this millis():
// the page isn't redrawn over it meanwhile.
uint32_t screenHeldUntil = 0;

constexpr const char *PHONE_UPDATE_PAUSE = "Firmware update from the phone in progress";

void renderFrameIfDue() {
  if (gfx == nullptr) return;
  if (screenHeldUntil != 0) {
    if (static_cast<int32_t>(millis() - screenHeldUntil) < 0) return;
    screenHeldUntil = 0;
  }
  if (currentPage == PAGE_VIDEO) {
    // Video frames go out as soon as they are due, not on the dashboard's frame tick.
    // A firmware update from the phone pauses it: the SD card and the Bluetooth chip share
    // one SDMMC bus, and video reads starve the update until it times out.
    if (bus.fwUpdatePercent >= 0) {
      videoPlayer.setAllowed(false, PHONE_UPDATE_PAUSE);
    } else {
      videoPlayer.setAllowed(videoAllowedBySpeed());
    }
    if (videoPlayer.showFrameIfDue() || videoPlayer.playing()) return;
  }
  if (currentPage == PAGE_PHOTOS) {
    if (bus.fwUpdatePercent >= 0) {
      photos.setAllowed(false, PHONE_UPDATE_PAUSE);
    } else {
      photos.setAllowed(PHOTOS_ONLY_WHEN_STOPPED ? videoAllowedBySpeed() : true);
    }
    photos.setLogging(sdLogger.isLogging() && mediaOverlays);  // breathing dot on the photo
    if (photos.showIfDue() || photos.showing()) return;
  }
  uint32_t now = millis();
  if (static_cast<int32_t>(now - nextFrameDue) < 0) return;
  nextFrameDue = now + DISPLAY_FRAME_INTERVAL_MS;
  easeShownValues(now);
  renderCurrentPage();
}

// Closes the log file before an upload restarts the board (upload_reset.h).
void prepareForUploadRestart() {
  sdLogger.stop();
}

// Opens the settings overlay. A video or photo slideshow keeps playing underneath: they
// draw the overlay on their own frames (setOverlay()).
void openSettings() {
  settingsOpen = true;
  refreshMediaOverlays();
  settingsMenu = MENU_MAIN;
  settingsSelected = 0;  // the first option: Next video/photo on the media pages, else SD logging
  settingsBusyText = nullptr;
  settingsNoticeText = nullptr;
  settingsLastInputMs = millis();
  Serial.println("Settings: open");
  renderCurrentPage();
}

void closeSettings() {
  settingsOpen = false;
  settingsMenu = MENU_MAIN;
  settingsBusyText = nullptr;
  refreshMediaOverlays();
  Serial.println("Settings: closed");
  nextPageFlipDue = millis() + PAGE_AUTO_CYCLE_INTERVAL_MS;
  renderCurrentPage();
}

// Display settings kept in the internal flash (NVS) so they survive power-off:
//   retro look - pixel font and amber (off = smooth text: PanelDisplay::write(),
//                smooth_font.h, and the modern colour: ui.h)
//   media overlays - see MEDIA_OVERLAYS_DEFAULT
constexpr const char *PREFS_RETRO_LOOK = "retroLook";
constexpr const char *PREFS_OLD_RETRO_TEXT = "retroText";  // before Retro look: carried over
constexpr const char *PREFS_MEDIA_OVERLAYS = "mediaOverlays";
constexpr const char *PREFS_DME_LINK_OFF = "dmeLinkOff";  // DME link (K-Line) switched off
constexpr const char *PREFS_UNITS_F = "unitsF";      // temperatures in deg F (units.h)
constexpr const char *PREFS_UNITS_MPH = "unitsMph";  // speeds in mph

// Retro look: the built-in pixel font and BMW amber together; off = smooth text and the
// modern colour.
void applyRetroLook(bool retro) {
  gfx->setSmoothText(!retro);
  setClassicLook(retro);
}

void saveSetting(const char *key, bool value) {
  Preferences prefs;
  if (prefs.begin(PREFS_NAMESPACE, false)) {
    prefs.putBool(key, value);
    prefs.end();
  } else {
    Serial.println("Settings: could not save to flash (NVS)");
  }
}

void loadDisplaySettings() {
  Preferences prefs;
  bool retro = RETRO_LOOK_DEFAULT;
  if (prefs.begin(PREFS_NAMESPACE, true)) {  // read-only; fails until first saved
    // Not saved yet: take the old "Retro text" choice, if any.
    retro = prefs.getBool(PREFS_RETRO_LOOK, prefs.getBool(PREFS_OLD_RETRO_TEXT, RETRO_LOOK_DEFAULT));
    mediaOverlays = prefs.getBool(PREFS_MEDIA_OVERLAYS, MEDIA_OVERLAYS_DEFAULT);
    bus.dmeOff = prefs.getBool(PREFS_DME_LINK_OFF, false);
    g_unitsFahrenheit = prefs.getBool(PREFS_UNITS_F, false);
    g_unitsMiles = prefs.getBool(PREFS_UNITS_MPH, false);
    prefs.end();
  }
  if (bus.dmeOff) Serial.println("Settings: DME link (K-Line) off - not polling the DME");
  videoPlayer.setInfoShown(mediaOverlays);
  applyRetroLook(retro);
  Serial.printf("Settings: retro look %s, media overlays %s, units %s and %s\n",
                retro ? "on" : "off", mediaOverlays ? "on" : "off",
                g_unitsFahrenheit ? "deg F" : "deg C", g_unitsMiles ? "mph" : "km/h");
}

void toggleRetroLook() {
  bool retro = gfx->smoothText();  // smooth now -> retro after the switch, and vice versa
  applyRetroLook(retro);
  saveSetting(PREFS_RETRO_LOOK, retro);
  Serial.printf("Settings: retro look %s\n", retro ? "on" : "off");
}

void toggleMediaOverlays() {
  mediaOverlays = !mediaOverlays;
  videoPlayer.setInfoShown(mediaOverlays);
  saveSetting(PREFS_MEDIA_OVERLAYS, mediaOverlays);
  Serial.printf("Settings: media overlays %s\n", mediaOverlays ? "on" : "off");
}

// SD card CSV logging on/off. Starting writes a fresh header row; nothing here ever runs
// automatically at boot (see setup() and sd_logger.h). The file name carries the date and
// time once the car has given them.
void toggleLogging() {
  if (sdLogger.isLogging()) {
    sdLogger.stop();
  } else {
    tryCardNow();  // no card mounted (e.g. powered on without one): have a go first
    char stamp[20];
    carClock.formatFileStamp(stamp, sizeof(stamp));
    if (sdLogger.start(stamp)) writeSdHeader();
  }
  bus.sdLogging = sdLogger.isLogging();
}

// Wi-Fi on/off. Starting takes a second or two while the ESP32-C6 comes up, so the
// overlay says so first; the status row then shows the network name and password until
// a device joins.
void toggleWifi() {
  settingsBusyText = wifiPortal.running() ? "Stopping Wi-Fi..." : "Starting Wi-Fi...";
  renderCurrentPage();
  // Over a playing video or slideshow the message goes out with the next frame: give it
  // one before the start blocks this loop.
  for (uint32_t t0 = millis(); millis() - t0 < 80;) {
    renderFrameIfDue();
    delay(5);
  }
  wifiPortal.toggle();
  bus.wifiOn = wifiPortal.running();
  bus.wifiAddress = wifiPortal.address();
  bus.wifiClient = false;
  settingsBusyText = nullptr;
  Serial.printf("Settings: Wi-Fi %s\n", bus.wifiOn ? "on" : "off");
}

// Looks for a firmware update on the card (firmware_update.h) and, if there's one newer
// than the running firmware, opens the FIRMWARE UPDATE prompt. Returns whether it did.
// asked: from Settings > About > Check SD card for update - offers a version the driver
// said "Not now" to as well.
bool offerFirmwareUpdate(bool asked = false) {
  if (!sdLogger.cardPresent() || sdLogger.usbShared()) return false;
  if (!firmwareUpdate.scan(sdLogger, asked)) return false;
  if (!settingsOpen) openSettings();
  showSettingsMenu(MENU_UPDATE, SETTINGS_UPDATE_INSTALL);
  settingsNoticeText = "Keep the ignition on while it installs (about 30 s)";
  settingsNoticeUntilMs = millis() + 20000;
  renderCurrentPage();
  return true;
}

// The screen while an update is written: what's happening and a progress bar.
// What drawUpdateProgress() names: the version being installed from the SD card.
char updatingVersion[24] = "";

void drawUpdateProgress(uint8_t percent) {
  const uint16_t fg = gfx->smoothText() ? COLOR_MODERN_MAIN : COLOR_CLASSIC_MAIN;
  const uint16_t dim = gfx->smoothText() ? COLOR_MODERN_DIM : COLOR_CLASSIC_DIM;
  gfx->fillScreen(RGB565_BLACK);
  gfx->setTextColor(fg);
  gfx->setTextSize(3);
  gfx->setCursor(40, 90);
  gfx->printf("Installing firmware %s", updatingVersion);
  gfx->setTextSize(2);
  gfx->setCursor(40, 140);
  gfx->print("Keep the ignition on. The unit restarts when it's done.");
  const int16_t x = 40, y = 210, w = SCREEN_WIDTH - 80, h = 36;
  gfx->drawRect(x, y, w, h, fg);
  gfx->fillRect(x + 3, y + 3, w - 6, h - 6, dim);
  gfx->fillRect(x + 3, y + 3, static_cast<int16_t>((w - 6) * percent / 100), h - 6, fg);
  gfx->setTextSize(3);
  gfx->setCursor(40, 270);
  gfx->printf("%u %%", percent);
  gfx->flush();
}

// Installs the update the prompt offered. Stops anything else using the card first. On
// success the unit restarts into the new firmware; on failure the prompt stays open with
// the reason and the running firmware is unchanged.
void installFirmwareUpdate() {
  if (sdLogger.usbShared()) {
    settingsNoticeText = "Card shared over USB - eject it first";
    settingsNoticeUntilMs = millis() + 6000;
    renderCurrentPage();
    return;
  }
  if (currentPage == PAGE_VIDEO || currentPage == PAGE_PHOTOS) setPage(PAGE_ENGINE);
  if (sdLogger.isLogging()) {
    sdLogger.stop();
    bus.sdLogging = false;
  }
  videoPlayer.setOverlay(nullptr);
  photos.setOverlay(nullptr);
  Serial.printf("Update: installing %s from %s\n", firmwareUpdate.version(), firmwareUpdate.path());
  strlcpy(updatingVersion, firmwareUpdate.version(), sizeof(updatingVersion));
  drawUpdateProgress(0);
  if (firmwareUpdate.install(sdLogger, drawUpdateProgress)) {
    gfx->fillScreen(RGB565_BLACK);
    gfx->setTextColor(gfx->smoothText() ? COLOR_MODERN_MAIN : COLOR_CLASSIC_MAIN);
    gfx->setTextSize(3);
    gfx->setCursor(40, 170);
    gfx->printf("Firmware %s installed - restarting", firmwareUpdate.version());
    gfx->flush();
    delay(1500);
    ESP.restart();
  }
  settingsNoticeText = firmwareUpdate.error();
  settingsNoticeUntilMs = millis() + 10000;
  settingsLastInputMs = millis();
  renderCurrentPage();
}

// A firmware update sent by the phone app (nav_ble.h): while it arrives, a ring in the
// middle of the status row fills with the progress and the pages carry on as usual; once it's
// installed the unit restarts. If it fails, the reason shows for 6 s (screenHeldUntil) and
// the pages come back (a cancel from the phone just takes the ring away). Returns false: the
// rest of loop() carries on either way.
bool handlePhoneUpdate() {
  NavFirmware fw = navBle.firmware();
  int8_t percent = fw.phase == NavFwPhase::Receiving ? static_cast<int8_t>(fw.percent) : -1;
  if (percent != bus.fwUpdatePercent) {
    bool started = bus.fwUpdatePercent < 0 && percent >= 0;
    bool ended = bus.fwUpdatePercent >= 0 && percent < 0;
    bus.fwUpdatePercent = percent;
    if (started || ended) refreshMediaOverlays();
    if (started) Serial.println("Update: firmware coming from the phone.");
    if (ended && fw.phase == NavFwPhase::Failed) {
      gfx->fillScreen(RGB565_BLACK);
      gfx->setTextColor(gfx->smoothText() ? COLOR_MODERN_MAIN : COLOR_CLASSIC_MAIN);
      gfx->setTextSize(3);
      gfx->setCursor(40, 150);
      gfx->print("Firmware update not installed");
      gfx->setTextSize(2);
      gfx->setCursor(40, 200);
      gfx->print(fw.error);
      gfx->setCursor(40, 230);
      gfx->print("The running firmware is unchanged.");
      gfx->flush();
      screenHeldUntil = (millis() + 6000) | 1;  // renderFrameIfDue() leaves it up
      Serial.printf("Update: from the phone not installed - %s.\n", fw.error);
    }
  }
  if (fw.phase == NavFwPhase::Done) {
    gfx->fillScreen(RGB565_BLACK);
    gfx->setTextColor(gfx->smoothText() ? COLOR_MODERN_MAIN : COLOR_CLASSIC_MAIN);
    gfx->setTextSize(3);
    gfx->setCursor(40, 170);
    gfx->printf("Firmware %s installed - restarting", fw.version);
    gfx->flush();
    delay(1500);
    ESP.restart();
  }
  return false;
}

// A press while the settings overlay is open: short = next option, long = carry out the
// highlighted one (pollButtons() sends LongPress once the hold fills the option).
void handleSettingsButton(ButtonEvent event) {
  settingsLastInputMs = millis();
  SettingsOption options[SETTINGS_MAX_OPTIONS];
  uint8_t count = settingsOptions(options);
  if (settingsSelected >= count) settingsSelected = count - 1;
  if (event == ButtonEvent::ShortPress) {
    settingsSelected = (settingsSelected + 1) % count;
    renderCurrentPage();
  } else if (event == ButtonEvent::LongPress) {
    switch (options[settingsSelected]) {
      case SETTINGS_NEXT_MEDIA:
        // Close first (the page carries on), then skip.
        closeSettings();
        if (currentPage == PAGE_VIDEO) videoPlayer.next();
        if (currentPage == PAGE_PHOTOS) photos.next();
        renderCurrentPage();
        break;
      case SETTINGS_LOGGING: {
        bool wanted = !sdLogger.isLogging();
        toggleLogging();
        Serial.printf("Settings: SD logging %s\n", sdLogger.isLogging() ? "on" : "off");
        if (sdLogger.isLogging() != wanted) {
          // Didn't start: say why (try again once it's sorted).
          settingsNoticeText = sdLogger.usbShared()     ? "Card shared over USB - eject it first"
                               : !sdLogger.cardPresent() ? "No SD card"
                                                         : "Couldn't start - see serial log";
          settingsNoticeUntilMs = millis() + 4000;
        }
        renderCurrentPage();
        break;
      }
      case SETTINGS_DME_LINK:
        // Off: the board stops polling the DME and leaves the K-Line idle, so a
        // diagnostic tester on the OBD port has it to itself. Kept in flash: it stays off
        // across power-ups until switched back on here.
        bus.dmeOff = !bus.dmeOff;
        if (bus.dmeOff) bus.dme = false;
        saveSetting(PREFS_DME_LINK_OFF, bus.dmeOff);
        Serial.printf("Settings: DME link (K-Line) %s\n", bus.dmeOff ? "off" : "on");
        renderCurrentPage();
        break;
      case SETTINGS_RETRO_LOOK:
        toggleRetroLook();
        renderCurrentPage();
        break;
      case SETTINGS_MEDIA_OVERLAYS:
        toggleMediaOverlays();
        renderCurrentPage();
        break;
      case SETTINGS_WIFI_MENU:
        showSettingsMenu(MENU_WIFI, SETTINGS_WIFI);
        break;
      case SETTINGS_PHONE_MENU:
        showSettingsMenu(MENU_PHONE, SETTINGS_PAIR_PHONE);
        break;
      case SETTINGS_UNITS_MENU:
        showSettingsMenu(MENU_UNITS, SETTINGS_UNITS_TEMP);
        break;
      case SETTINGS_UNITS_TEMP:
        g_unitsFahrenheit = !g_unitsFahrenheit;
        saveSetting(PREFS_UNITS_F, g_unitsFahrenheit);
        Serial.printf("Settings: temperatures in %s\n", g_unitsFahrenheit ? "deg F" : "deg C");
        renderCurrentPage();
        break;
      case SETTINGS_UNITS_SPEED:
        g_unitsMiles = !g_unitsMiles;
        saveSetting(PREFS_UNITS_MPH, g_unitsMiles);
        Serial.printf("Settings: speeds in %s\n", g_unitsMiles ? "mph" : "km/h");
        renderCurrentPage();
        break;
      case SETTINGS_ABOUT_MENU:
        showSettingsMenu(MENU_ABOUT, SETTINGS_ABOUT_PRODUCT);
        break;
      case SETTINGS_ABOUT_PRODUCT:
      case SETTINGS_ABOUT_VERSION:
      case SETTINGS_ABOUT_DISPLAY:
      case SETTINGS_ABOUT_BOARD:
      case SETTINGS_ABOUT_WEBSITE:
        break;  // information only: a long press does nothing
      case SETTINGS_ABOUT_CHECK_UPDATE:
        if (!offerFirmwareUpdate(true)) {
          settingsNoticeText = !sdLogger.cardPresent() ? "No SD card"
                               : sdLogger.usbShared()  ? "Card shared over USB - eject it first"
                                                       : "No newer update in /firmware";
          settingsNoticeUntilMs = millis() + 4000;
          renderCurrentPage();
        }
        break;
      case SETTINGS_UPDATE_INSTALL:
        installFirmwareUpdate();
        break;
      case SETTINGS_UPDATE_LATER:
        firmwareUpdate.skip();
        closeSettings();
        break;
      case SETTINGS_BACK:
        showSettingsMenu(MENU_MAIN, settingsMenu == MENU_WIFI    ? SETTINGS_WIFI_MENU
                                    : settingsMenu == MENU_UNITS ? SETTINGS_UNITS_MENU
                                    : settingsMenu == MENU_ABOUT ? SETTINGS_ABOUT_MENU
                                                                 : SETTINGS_PHONE_MENU);
        break;
      case SETTINGS_PAIR_PHONE:
        if (navBle.pairingOpen()) {
          navBle.closePairing();
          renderCurrentPage();
        } else if (navBle.openPairing()) {
          // The NAV page shows what to do next, then the passkey.
          closeSettings();
          setPage(PAGE_NAV);
          navShownByItself = true;
          renderCurrentPage();
        } else {
          settingsNoticeText = "Bluetooth isn't running";
          settingsNoticeUntilMs = millis() + 4000;
          renderCurrentPage();
        }
        break;
      case SETTINGS_WIFI_PASSWORD: {
        // Wi-Fi on: it restarts with the new password, which takes a second or two.
        if (wifiPortal.running()) {
          settingsBusyText = "New password - restarting Wi-Fi...";
          renderCurrentPage();
          for (uint32_t t0 = millis(); millis() - t0 < 80;) {
            renderFrameIfDue();
            delay(5);
          }
        }
        bool saved = wifiPortal.newPassword();
        settingsBusyText = nullptr;
        bus.wifiOn = wifiPortal.running();
        bus.wifiAddress = wifiPortal.address();
        bus.wifiClient = false;
        static char notice[48];
        snprintf(notice, sizeof(notice), saved ? "New password: %s" : "New password %s (not saved)",
                 wifiPortal.password());
        settingsNoticeText = notice;
        settingsNoticeUntilMs = millis() + 6000;
        settingsLastInputMs = millis();
        renderCurrentPage();
        break;
      }
      case SETTINGS_FORGET_PHONES:
        navBle.forgetPhones();
        settingsNoticeText = "Paired phones forgotten";
        settingsNoticeUntilMs = millis() + 4000;
        renderCurrentPage();
        break;
      case SETTINGS_WIFI:
        toggleWifi();
        settingsLastInputMs = millis();  // the start may have taken a while
        renderCurrentPage();
        break;
      case SETTINGS_EXIT:
      default:
        closeSettings();
        break;
    }
  }
}

// Called from loop(): closes the overlay after SETTINGS_TIMEOUT_MS without a press.
void pollSettingsTimeout() {
  if (settingsOpen && millis() - settingsLastInputMs >= SETTINGS_TIMEOUT_MS) {
    Serial.println("Settings: no press for a while");
    closeSettings();
  }
}

// Checks the button and acts on it, once per loop() iteration. (DS2 requests run in their
// own task, klineTask(), so a slow DME no longer holds up loop().)
void pollButtons();


// Full screen while display setup waits for 399 or 340 on the serial console
// (display_config.h). Stays up until a choice restarts the board or setup times out.
void showDisplaySetupScreen() {
  gfx->fillScreen(RGB565_BLACK);
  gfx->setTextColor(gfx->smoothText() ? COLOR_MODERN_MAIN : COLOR_CLASSIC_MAIN);
  gfx->setTextSize(3);
  gfx->setCursor(40, 110);
  gfx->print("DISPLAY SETUP");
  gfx->setTextSize(2);
  gfx->setCursor(40, 160);
  gfx->printf("Now: board %s, %s, rotation %u", boardRevisionName(boardRevision()),
              EAM_PANEL == 340 ? "3.4\" GL34004C40 (340)" : "3.99\" ER-TFT3.99-1 (399)",
              LCD_FLIP_180 ? 180 : 0);
  gfx->setCursor(40, 200);
  gfx->print("On the computer's serial console (make monitor), answer: board");
  gfx->setCursor(40, 228);
  gfx->print("revision (e.g. 2.6), panel 399 or 340, then rotation 0 or 180.");
  gfx->setCursor(40, 256);
  gfx->print("Enter alone keeps a setting as it is.");
  gfx->setCursor(40, 296);
  gfx->print("The board saves them and restarts. Nothing typed: ends in 2 minutes.");
  gfx->flush();
  screenHeldUntil = (millis() + DISPLAY_SETUP_TIMEOUT_MS + 1000) | 1;
}

void pollButtons() {
  // An upload from the computer restarts into download mode from here (upload_reset.h).
  uploadResetService(prepareForUploadRestart);
  renderFrameIfDue();
  ButtonEvent event = button.poll();
  // BTN, BOOT and the touch pad do the same jobs. All are polled every time so each keeps
  // its own debounce and press timing; if several report a press at once, BTN's wins.
  ButtonEvent bootEvent = BOOT_BUTTON_PIN >= 0 ? bootButton.poll() : ButtonEvent::None;
  if (event == ButtonEvent::None) event = bootEvent;
  ButtonEvent touchEvent = TOUCH_PAD_PIN >= 0 ? touchPad.poll() : ButtonEvent::None;
  // BOOT or the touch pad held for DISPLAY_SETUP_HOLD_MS (20 s): display setup over the USB
  // serial console. Not the main button.
  static bool setupHoldUsed = false;
  if (BOOT_BUTTON_PIN >= 0 || TOUCH_PAD_PIN >= 0) {
    uint32_t held = BOOT_BUTTON_PIN >= 0 ? bootButton.pressedMs() : 0;
    if (TOUCH_PAD_PIN >= 0 && touchPad.pressedMs() > held) held = touchPad.pressedMs();
    if (held == 0) {
      setupHoldUsed = false;
    } else if (held >= DISPLAY_SETUP_HOLD_MS && !setupHoldUsed && !displaySetupActive()) {
      setupHoldUsed = true;
      if (settingsOpen) closeSettings();
      startDisplaySetup();
      showDisplaySetupScreen();
    }
  }
  if (displaySetupActive()) return;  // the screen is up; nothing else until it ends
  if (event == ButtonEvent::None) event = touchEvent;
  if (settingsOpen) {
    // In the overlay an option is selected as soon as the fill is full (held for
    // BUTTON_LONG_PRESS_MS), without waiting for the release; that press is then used up.
    bool bootHeld = BOOT_BUTTON_PIN >= 0 && bootButton.heldMs() >= BUTTON_LONG_PRESS_MS;
    bool touchHeld = TOUCH_PAD_PIN >= 0 && touchPad.heldMs() >= BUTTON_LONG_PRESS_MS;
    // A button being held counts as a press: the time-left bar stays full meanwhile.
    if (button.heldMs() > 0 || (BOOT_BUTTON_PIN >= 0 && bootButton.heldMs() > 0) ||
        (TOUCH_PAD_PIN >= 0 && touchPad.heldMs() > 0)) {
      settingsLastInputMs = millis();
    }
    if (button.heldMs() >= BUTTON_LONG_PRESS_MS || bootHeld || touchHeld) {
      button.consumePress();
      if (BOOT_BUTTON_PIN >= 0) bootButton.consumePress();
      if (TOUCH_PAD_PIN >= 0) touchPad.consumePress();
      event = ButtonEvent::LongPress;
    }
    if (event != ButtonEvent::None) {
      handleSettingsButton(event);
    } else {
      // Here as well as in loop(): loop() can be held up for seconds by a DS2 exchange,
      // which would leave the panel open after its time-left bar has run out.
      pollSettingsTimeout();
    }
    return;
  }
  if (event == ButtonEvent::None) return;
  if (event == ButtonEvent::ShortPress) {
    setPage(nextPage(currentPage));
    nextPageFlipDue = millis() + PAGE_AUTO_CYCLE_INTERVAL_MS;
    renderCurrentPage();
  } else {
    // Long press (0.8-5 s, on release) - or a hold past BUTTON_VERY_LONG_PRESS_MS - opens
    // the settings overlay: SD logging, Wi-Fi, and Next video/photo on the media pages.
    openSettings();
  }
}

// Maps the LCM's raw dimmer byte to a backlight percent (see the calibration note next
// to IBUS_DIMMER_RAW_MIN/MAX in board_config.h). Falls back to a fixed brightness until
// a valid, recent reading is available (e.g. I-Bus not connected, or car not running).
void updateBacklightFromDimmer() {
  uint8_t percent = BACKLIGHT_FALLBACK_PERCENT;

  // The LCM may only send its level when it changes, so the last level holds for as long
  // as the I-Bus is alive.
  bool fresh = ibus.dimmerValid() && ibus.lastFrameMs() != 0 &&
               (millis() - ibus.lastFrameMs() < IBUS_STALE_AFTER_MS);
  if (fresh) {
    int span = static_cast<int>(IBUS_DIMMER_RAW_MAX) - static_cast<int>(IBUS_DIMMER_RAW_MIN);
    int rel = static_cast<int>(ibus.dimmerRaw()) - static_cast<int>(IBUS_DIMMER_RAW_MIN);
    float t = span != 0 ? static_cast<float>(rel) / static_cast<float>(span) : 0.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    if (IBUS_DIMMER_INVERT) t = 1.0f - t;
    percent = static_cast<uint8_t>(BACKLIGHT_MIN_PERCENT + t * (100 - BACKLIGHT_MIN_PERCENT));
  }

  if (usbDrive.sharing() && percent > USB_DRIVE_BACKLIGHT_PERCENT) {
    percent = USB_DRIVE_BACKLIGHT_PERCENT;
  }
  setBacklightPercent(percent);
}
}  // namespace

// Display bring-up aid (DISPLAY_TEST_PATTERN in board_config.h). Solid fills show
// whether each colour reaches the panel cleanly; the bars show whether columns and rows
// land where they should (landscape: left to right, then top to bottom).
void runDisplayTestPattern() {
  struct Fill {
    const char *name;
    uint16_t color;
  };
  static const Fill FILLS[] = {
      {"white", RGB565_WHITE}, {"red", RGB565_RED},   {"green", RGB565_LIME},
      {"blue", RGB565_BLUE},   {"black", RGB565_BLACK},
  };
  for (const Fill &f : FILLS) {
    Serial.printf("Display test: solid %s\n", f.name);
    gfx->fillScreen(f.color);
    gfx->flush();
    delay(DISPLAY_TEST_STEP_MS);
  }

  // White, yellow, cyan, green, magenta, red, blue, black.
  static const uint16_t BARS[8] = {RGB565_WHITE, RGB565_YELLOW, RGB565_CYAN, RGB565_LIME,
                                   RGB565_MAGENTA, RGB565_RED, RGB565_BLUE, RGB565_BLACK};
  Serial.println("Display test: vertical bars, left to right: white yellow cyan green "
                 "magenta red blue black");
  for (uint8_t i = 0; i < 8; i++) {
    gfx->fillRect(i * SCREEN_WIDTH / 8, 0, SCREEN_WIDTH / 8, SCREEN_HEIGHT, BARS[i]);
  }
  gfx->flush();
  delay(DISPLAY_TEST_STEP_MS);

  Serial.println("Display test: horizontal bars, top to bottom: white yellow cyan green "
                 "magenta red blue black");
  for (uint8_t i = 0; i < 8; i++) {
    gfx->fillRect(0, i * SCREEN_HEIGHT / 8, SCREEN_WIDTH, SCREEN_HEIGHT / 8, BARS[i]);
  }
  gfx->flush();
  delay(DISPLAY_TEST_STEP_MS);

  // The same eight colours written straight into the panel's own portrait frame buffer,
  // with no rotation in between (see PanelDisplay::showNativeBands()).
  Serial.println("Display test (native, no rotation): 8 bands down the panel's 960 lines "
                 "(120 lines each) - tests the row/gate scanning");
  gfx->showNativeBands(true, BARS, 8);
  delay(DISPLAY_TEST_STEP_MS);
  Serial.println("Display test (native, no rotation): 8 bands across the panel's 400 "
                 "columns (50 columns each) - tests the column/source driver");
  gfx->showNativeBands(false, BARS, 8);
  delay(DISPLAY_TEST_STEP_MS);

  // Data-line check: one smooth left-to-right ramp per colour, every level of that
  // channel (red 32, green 64, blue 32). A healthy line gives an even ramp from black to
  // full. A dead (always low) bit makes the ramp drop back to dark and climb again - a
  // dead top bit gives two half-height ramps, the next bit down four, and so on - and a
  // bit stuck high gives a ramp that never reaches black.
  Serial.println("Display test: ramps, top to bottom: red (32 levels), green (64), blue "
                 "(32), then green again in 6 blocks per bit G5..G0 (left to right)");
  gfx->fillScreen(RGB565_BLACK);
  const int16_t band = SCREEN_HEIGHT / 4;
  for (int16_t x = 0; x < SCREEN_WIDTH; x++) {
    uint16_t r = (uint32_t)x * 32 / SCREEN_WIDTH;
    uint16_t g = (uint32_t)x * 64 / SCREEN_WIDTH;
    uint16_t b = (uint32_t)x * 32 / SCREEN_WIDTH;
    gfx->drawFastVLine(x, 0, band - 4, r << 11);
    gfx->drawFastVLine(x, band, band - 4, g << 5);
    gfx->drawFastVLine(x, 2 * band, band - 4, b);
  }
  // Bottom band: each block lights one green line alone (G5 on the left, G0 on the
  // right). G5 is the brightest; G0 is 1/63 of full, so the last two are hard to see.
  for (uint8_t i = 0; i < 6; i++) {
    gfx->fillRect(i * SCREEN_WIDTH / 6 + 4, 3 * band, SCREEN_WIDTH / 6 - 8, band - 4,
                  (uint16_t)(1u << (10 - i)));
  }
  gfx->flush();
  delay(DISPLAY_TEST_STEP_MS * 3);

  // One block per data line, lit alone at that line's own weight: red R4..R0 on top,
  // green G5..G0 in the middle, blue B4..B0 at the bottom (most significant on the left).
  // A clean line gives an even block; specks or flicker in one block point at that line.
  Serial.println("Display test: one block per data line, each alone. Top: red R4..R0 "
                 "(GPIO53,10,11,12,13); middle: green G5..G0 (GPIO25,24,4,5,6,7); bottom: "
                 "blue B4..B0 (GPIO8,45,46,47,48), most significant on the left");
  gfx->fillScreen(RGB565_BLACK);
  const int16_t row = SCREEN_HEIGHT / 3;
  for (uint8_t i = 0; i < 5; i++) {
    gfx->fillRect(i * SCREEN_WIDTH / 6 + 4, 4, SCREEN_WIDTH / 6 - 8, row - 8,
                  (uint16_t)(1u << (15 - i)));
    gfx->fillRect(i * SCREEN_WIDTH / 6 + 4, 2 * row + 4, SCREEN_WIDTH / 6 - 8, row - 8,
                  (uint16_t)(1u << (4 - i)));
  }
  for (uint8_t i = 0; i < 6; i++) {
    gfx->fillRect(i * SCREEN_WIDTH / 6 + 4, row + 4, SCREEN_WIDTH / 6 - 8, row - 8,
                  (uint16_t)(1u << (10 - i)));
  }
  gfx->flush();
  delay(DISPLAY_TEST_STEP_MS * 3);

  // The same, but with every line toggling: alternating full-colour and black columns.
  // Lines that pass the static blocks but speckle here are being upset by the switching
  // of their neighbours (crosstalk, ground bounce or timing).
  Serial.println("Display test: 1-pixel stripes - top: red/black, middle: green/black, "
                 "bottom: blue/black, then white/black at the far right");
  gfx->fillScreen(RGB565_BLACK);
  for (int16_t x = 0; x < SCREEN_WIDTH; x += 2) {
    uint16_t c = x >= SCREEN_WIDTH * 5 / 6 ? RGB565_WHITE : 0;
    gfx->drawFastVLine(x, 0, row - 4, c ? c : RGB565_RED);
    gfx->drawFastVLine(x, row, row - 4, c ? c : RGB565_LIME);
    gfx->drawFastVLine(x, 2 * row, row - 4, c ? c : RGB565_BLUE);
  }
  gfx->flush();
  delay(DISPLAY_TEST_STEP_MS * 3);
}

// Why the chip restarted, and - after a crash - which task crashed and where. The crash
// message itself goes to UART0, which is not connected on this board, but ESP-IDF also
// saves a core dump to flash; its summary is printed here once and then erased.
// Decode the PC with: riscv32-esp-elf-addr2line -e .pio/build/e46-ashtray-p4/firmware.elf <PC>
// The serial console is USB CDC, so a monitor that reconnects after the restart misses
// these lines; they are kept in resetReport and printed again by repeatResetReport().
char resetReport[224] = "";
bool lastCrashWasBle = false;  // the last reset was a crash in the Bluetooth task

void logLastReset() {
  const char *reason;
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   reason = "power-on"; break;
    case ESP_RST_SW:        reason = "software restart"; break;
    case ESP_RST_PANIC:     reason = "crash (panic)"; break;
    case ESP_RST_INT_WDT:   reason = "interrupt watchdog"; break;
    case ESP_RST_TASK_WDT:  reason = "task watchdog"; break;
    case ESP_RST_WDT:       reason = "other watchdog"; break;
    case ESP_RST_BROWNOUT:  reason = "brownout (supply dipped)"; break;
    case ESP_RST_USB:       reason = "USB reset"; break;
    case ESP_RST_EXT:       reason = "reset pin"; break;
    default:                reason = "other"; break;
  }
  int n = snprintf(resetReport, sizeof(resetReport), "Boot: %s firmware %s (%s, %s), last reset - %s.\n",
                   PRODUCT_NAME, EAM_VERSION_STR, EAM_GIT_HASH, FirmwareUpdate::variant(), reason);

  if (esp_core_dump_image_check() == ESP_OK) {
    esp_core_dump_summary_t *summary =
        static_cast<esp_core_dump_summary_t *>(malloc(sizeof(esp_core_dump_summary_t)));
    if (summary != nullptr && esp_core_dump_get_summary(summary) == ESP_OK) {
      snprintf(resetReport + n, sizeof(resetReport) - n,
               "Boot: previous crash in task '%s' at PC 0x%08lx.\n", summary->exc_task,
               static_cast<unsigned long>(summary->exc_pc));
      lastCrashWasBle = esp_reset_reason() == ESP_RST_PANIC && strcmp(summary->exc_task, "nav_ble") == 0;
    }
    free(summary);
    esp_core_dump_image_erase();
  }
  Serial.print(resetReport);
}

// Prints the reset report again 3 s and 10 s after boot, by which time a reconnecting
// serial monitor is back.
void repeatResetReport() {
  static uint8_t done = 0;
  static const uint32_t AT_MS[] = {3000, 10000};
  if (done < 2 && millis() >= AT_MS[done]) {
    Serial.print(resetReport);
    done++;
  }
}

void setup() {
  // Must be the very first thing done - holds the backlight off until the panel has
  // been initialised and cleared (see forceBacklightOff()'s comment in ui.h).
  forceBacklightOff();

  // Before the host settles on a high-speed connection: drop the USB port to full speed
  // if USB_FORCE_FULL_SPEED (usb_speed.h).
  usbForceFullSpeed();

  // Next: GPIO39-48 power up in a 1.8 V domain on this module, and the SD card and display
  // lines on them need 3.3 V - see io_power.h. Done before anything else
  // touches those pins.
  bool ioSupplyOk = setIoSupplyVoltage();

  Serial.begin(115200);
  uploadResetBegin();  // lets `make upload` restart into download mode (upload_reset.h)
  delay(300);
  Serial.println("E46 dashboard monitor (board V2.5) starting...");
  logLastReset();
  appHealthBegin();  // a new firmware on trial? an update rolled back?
  if (!ioSupplyOk) Serial.println("WARNING: GPIO39-48 supply is not at 3.3 V.");

  for (uint8_t i = 0; i < SIG_COUNT; i++) signals[i] = 0.0f;

  // Which board layout (display VSYNC, touch pad and PD interrupt pins depend on it).
  detectBoard();
  // Which display panel is fitted (kept in flash; display_config.h), before it starts.
  loadDisplayConfig();
  if (!displaySetupConfirmed()) {
    // The backlight is still held off and the display isn't started: no picture until the
    // board revision, panel and rotation are set over serial (display_config.h). The board
    // restarts once they are.
    waitForDisplaySetup([] { uploadResetService(nullptr); });
  }

  // USB-C port first: this is what guarantees VBUS is off until a device is attached.
  pdSource.begin();

  gfx = initDisplay();
  loadDisplaySettings();  // retro/smooth text, colours, media overlays - from the internal flash
  if (DISPLAY_TEST_PATTERN) runDisplayTestPattern();
  if (DISPLAY_SOLID_GREEN_HOLD) {
    Serial.println("Display test: holding 100% green (0x07E0) - G0..G5 high, FPC1 pins "
                   "22..27. Set DISPLAY_SOLID_GREEN_HOLD = false to run normally.");
    gfx->fillScreen(RGB565_LIME);
    gfx->flush();
    for (;;) {
      uploadResetService(nullptr);  // keep `make flash` working without the BOOT button
      delay(10);
    }
  }
  drawSplashScreen(gfx);
  gfx->flush();
  delay(SPLASH_DURATION_MS);

  knockGraph.begin(6, -4.0f, 2.0f);         // typical knock retard range, deg
  vanosGraph.begin(4, -10.0f, 70.0f);       // typical VANOS travel, deg
  torquePowerGraph.begin(2, 0.0f, 500.0f);  // torque (Nm) + power (PS), shared y-axis

  button.begin(BUTTON_PIN);
  if (BOOT_BUTTON_PIN >= 0) bootButton.begin(BOOT_BUTTON_PIN);
  if (TOUCH_PAD_PIN >= 0) touchPad.beginTouch(TOUCH_PAD_PIN);
  dme.begin(KLINE_RX_PIN, KLINE_TX_PIN);
  // DS2 requests run in klineTask(): while one waits for the DME, the task just yields.
  dme.setIdleHook(klineYield);
  ibus.begin(IBUS_RX_PIN, IBUS_TX_PIN);
  can.begin(CAN_CONTROLLER_ID, CAN_TX_PIN, CAN_RX_PIN, CAN_STB_PIN, CAN_BITRATE);
  wideband.begin(WIDEBAND_CONTROLLER_ID, WIDEBAND_TX_PIN, WIDEBAND_RX_PIN, WIDEBAND_STB_PIN,
                 WIDEBAND_BITRATE, WIDEBAND_LISTEN_ONLY);

  // Only mounts the card / reports whether one is present - logging itself always
  // starts OFF and is only ever started by a long button press (see pollButtons()).
  bus.sdCardPresent =
      sdLogger.begin();
  bus.sdLogging = false;
  // Resume on the page shown before power-off (flash; the old SD card marker once).
  if (PAGE_REMEMBER) {
    int saved = loadSavedPage();
    const char *from = "flash";
    if (saved < 0) {
      saved = pageFromOldCardMarker();
      from = "the SD card's old page marker";
    }
    if (saved >= 0) {
      currentPage = static_cast<uint8_t>(saved);
      Serial.printf("Page: resuming on page %d (from %s).\n", saved, from);
    }
    pageSaved = loadSavedPage() >= 0 ? saved : -1;  // an old card marker gets saved to flash
  }
  usbDrive.begin(sdLogger);
  videoPlayer.begin(sdLogger, gfx);
  photos.begin(sdLogger, gfx);
  // DEFAULT_PAGE may be one of the media pages.
  if (currentPage == PAGE_VIDEO) videoPlayer.enter();
  if (currentPage == PAGE_PHOTOS) photos.enter();
  // Wi-Fi log download page: off until switched on in the settings overlay (or WIFI_START_ON_BOOT). Never
  // fatal - if the C6 doesn't answer, everything else runs.
  if (wifiPortal.begin(sdLogger)) {
    bus.wifiSsid = WIFI_AP_SSID;
    bus.wifiPassword = wifiPortal.password();
    if (WIFI_START_ON_BOOT) wifiPortal.start();
    bus.wifiOn = wifiPortal.running();
    bus.wifiAddress = wifiPortal.address();
  }
  // Bluetooth for the NAV page, after Wi-Fi so the two don't bring up the C6 link at the
  // same moment. Starts in the background. If the ESP32-C6 link fails, the ESP-Hosted
  // library aborts rather than returning an error (no ESP-Hosted firmware on the C6, or a
  // module whose C6 isn't wired as expected) - so after a crash in the Bluetooth task it is
  // left off until the next power-on, instead of the board restarting over and over.
  {
    Preferences prefs;
    bool bleCrashed = false;
    if (prefs.begin("health", false)) {
      if (lastCrashWasBle) prefs.putBool("bleCrash", true);
      bleCrashed = prefs.getBool("bleCrash", false);
      if (bleCrashed && esp_reset_reason() == ESP_RST_POWERON) {
        prefs.putBool("bleCrash", false);  // power-on: try again
        bleCrashed = false;
      }
      prefs.end();
    }
    if (bleCrashed) {
      Serial.println("Nav: Bluetooth crashed at the last start-up (ESP32-C6 not answering? "
                     "make c6-flash) - left off until the next power-on.");
    } else {
      navBle.begin();
    }
  }

  char ident[32];
  if (DEMO_MODE) {
    Serial.println("DEMO MODE: showing simulated readings (DEMO_MODE in board_config.h).");
    demoUpdate(millis(), demo);
    for (uint8_t i = 0; i < SIG_COUNT; i++) signals[i] = demo.signals[i];
    bus.dme = bus.ibus = bus.canBus = bus.wideband = bus.widebandSeen = true;
  } else if (bus.dmeOff) {
    // DME link switched off in settings: leave the K-Line alone.
  } else if (dme.readIdent(ident, sizeof(ident))) {
    dmeKind = dmeKindFromIdent(ident);
    Serial.printf("DME ident: %s - %s\n", ident, dmeKindName(dmeKind));
    bus.dme = true;
  } else {
    Serial.println("DME not responding yet (ignition on?) - will keep retrying.");
  }
  if (!DEMO_MODE) {
    blocksLock = xSemaphoreCreateMutex();
    klinePage = currentPage;
    klineComprehensive = false;
    klineOff = bus.dmeOff;
    klineOk = bus.dme;
    if (xTaskCreate(klineTask, "kline", 6144, nullptr, 2, nullptr) != pdPASS) {
      Serial.println("K-Line: could not start its task - no DME data");
    }
  }

  renderCurrentPage();
  updateCheckDue = bus.sdCardPresent;  // a firmware update on the card? (loop())
  navIcon = static_cast<uint8_t *>(heap_caps_malloc(NAV_ICON_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  logInternalRam("after start-up");
  nextSampleDue = millis();
  nextBacklightUpdateDue = millis();
}

void loop() {
  repeatResetReport();
  // Display setup (BOOT or the touch pad held 20 s): asks panel and rotation on the serial console, saves and
  // restarts; otherwise serial input is ignored. When it times out, the page comes back.
  {
    bool wasActive = displaySetupActive();
    serviceDisplaySetup();
    if (!wasActive && displaySetupActive()) {  // started by typing "setup"
      if (settingsOpen) closeSettings();
      showDisplaySetupScreen();
    } else if (wasActive && !displaySetupActive()) {
      screenHeldUntil = 0;
      renderCurrentPage();
    }
  }
  ibus.poll();      // non-blocking; parses I-Bus traffic, queries the LCM and the cluster clock
  {
    bool fromIbus;
    diagIbusService(ibus, navBle, resolveRpm(fromIbus));  // the phone's fault memory requests to I-Bus units
  }
  carClock.update(ibus.clock());  // sets the board's clock when the cluster reports the time
  syncClockFromPhone(millis());
  can.poll();       // non-blocking; drains the TWAI RX queue and decodes/logs CAN frames
  wideband.poll();  // non-blocking; drains CAN bus 2 and decodes/logs wideband frames

  pollButtons();
  pollPageMemory();

  // Card inserted or taken out (found by SdLogger's probe task): mount/unmount, stop logging.
  if (sdLogger.pollCard()) {
    bus.sdCardPresent = sdLogger.cardPresent();
    if (bus.sdCardPresent) cardReturned();
    bus.sdLogging = sdLogger.isLogging();
    renderCurrentPage();
  }

  // A computer/phone plugged in while no card is mounted: try the card straight away, so the
  // drive appears without waiting for the probe.
  static bool usbHostWas = false;
  static bool usbCardTryPending = false;
  bool usbHost = usbDrive.hostPresent();
  if (usbHost && !usbHostWas) usbCardTryPending = true;
  if (!usbHost) usbCardTryPending = false;
  usbHostWas = usbHost;
  if (usbCardTryPending) {
    bool attempted = false;
    bool found = tryCardNow(&attempted);
    if (found || attempted) usbCardTryPending = false;  // else rate-limited: next pass
    if (found) renderCurrentPage();
  }

  // USB drive mode: shares the card with a connected computer/phone while logging is off.
  bool wasSharing = bus.usbDrive;
  usbDrive.update();
  bus.usbDrive = usbDrive.sharing();
  if (bus.usbDrive != wasSharing) {
    bus.sdCardPresent = sdLogger.cardPresent();  // refreshed by the remount after sharing
    if (!bus.usbDrive) cardReturned();  // the host may have changed the card
    updateBacklightFromDimmer();
    renderCurrentPage();
  }

  pollSettingsTimeout();

  // A card was mounted: offer a firmware update from it (not over an open menu).
  if (updateCheckDue && !settingsOpen && navBle.firmware().phase != NavFwPhase::Receiving) {
    updateCheckDue = false;
    offerFirmwareUpdate();
  }

  uint32_t now = millis();
  appHealthUpdate(now);  // confirms a new firmware once it has run normally for a while

  // Pairing window, and dropping connections from phones that aren't paired.
  navBle.update(now);
  // A firmware update from the phone: the ring in the status row; a failure message.
  handlePhoneUpdate();
  // PHONE in the status row.
  if (NAV_BLE_ENABLED) {
    NavState link = navBle.snapshot();
    bus.phone = link.authenticated ? BusStatus::PhoneLink::Connected
                : link.connected   ? BusStatus::PhoneLink::NotPaired
                                   : BusStatus::PhoneLink::None;
  }
  // A passkey to show: the NAV page must be on screen for the phone's owner to read it.
  if (currentPage != PAGE_NAV && navBle.pairingOpen() && navBle.snapshot().passkeyShown) {
    if (settingsOpen) closeSettings();
    setPage(PAGE_NAV);
    navShownByItself = true;
    renderCurrentPage();
  }

  // Navigating: the phone says a route is being followed and has sent something in the
  // last NAV_STALE_MS (a phone that drops out mid-route counts until then). Pairing keeps
  // the page up too, for the passkey.
  {
    NavState link = navBle.snapshot();
    bool navigating = NAV_BLE_ENABLED && link.active && link.updatedMs != 0 &&
                      now - link.updatedMs < NAV_STALE_MS;
    bool wanted = navigating || navBle.pairingOpen();
    // Google Maps started a route (or came back after dropping out): show it
    // (NAV_SHOW_PAGE_ON_START). Not over the settings overlay.
    bool started = navBle.takeStarted() || (navigating && !navWasNavigating);
    navNavigating = navigating;
    if (started && NAV_SHOW_PAGE_ON_START && !settingsOpen && currentPage != PAGE_NAV) {
      Serial.println("Nav: navigation started - showing the NAV page.");
      setPage(PAGE_NAV);
      navShownByItself = true;
      nextPageFlipDue = now + PAGE_AUTO_CYCLE_INTERVAL_MS;
      renderCurrentPage();
    }
    // Navigation ended (and no pairing): back to the page the NAV page replaced.
    if (!wanted && currentPage == PAGE_NAV && !settingsOpen) {
      Serial.println("Nav: navigation ended - back to the previous page.");
      setPage(pageBeforeNav);
      nextPageFlipDue = now + PAGE_AUTO_CYCLE_INTERVAL_MS;
      renderCurrentPage();
    }
    navWasNavigating = navigating;
  }

  if (PAGE_AUTO_CYCLE && !settingsOpen && static_cast<int32_t>(now - nextPageFlipDue) >= 0) {
    if (nextPageFlipDue != 0) {  // the first pass only starts the timer
      setPage(nextPage(currentPage));
      renderCurrentPage();
    }
    nextPageFlipDue = now + PAGE_AUTO_CYCLE_INTERVAL_MS;
  }

  // Status row: network name and password until someone joins, then the name in green
  // with the password hidden.
  if (wifiPortal.running() && static_cast<int32_t>(now - nextWifiStatusDue) >= 0) {
    nextWifiStatusDue = now + WIFI_STATUS_INTERVAL_MS;
    bool client = wifiPortal.clientCount() > 0;
    if (client != bus.wifiClient) {
      bus.wifiClient = client;
      renderCurrentPage();
    }
  }

  // Bus-connected status: DME is updated per K-Line sample below; I-Bus/CAN/wideband are
  // purely passive so "connected" just means we've heard a valid frame recently.
  if (!DEMO_MODE) {
    bus.ibus = ibus.lastFrameMs() != 0 && (now - ibus.lastFrameMs() < IBUS_STALE_AFTER_MS);
    bus.canBus = can.lastFrameMs() != 0 && (now - can.lastFrameMs() < CAN_STALE_AFTER_MS);
    bus.wideband = wideband.lastFrameMs() != 0 &&
                   (now - wideband.lastFrameMs() < WIDEBAND_STALE_AFTER_MS);
    if (bus.wideband && !bus.widebandSeen) {
      bus.widebandSeen = true;  // "O2" appears on the status row from now on
      renderCurrentPage();
    }
  }

  if (static_cast<int32_t>(now - nextBacklightUpdateDue) >= 0) {
    nextBacklightUpdateDue += BACKLIGHT_UPDATE_INTERVAL_MS;
    updateBacklightFromDimmer();
  }

  // A sample: graphs and the SD log row follow each finished K-Line sample. When none
  // arrives (DME silent, link off, demo), they run on a SAMPLE_IDLE_INTERVAL_MS timer so
  // the CAN-only torque graph and the log keep going.
  bool sampleNow = false;
  if (DEMO_MODE) {
    if (static_cast<int32_t>(now - nextSampleDue) >= 0) {
      nextSampleDue = now + SAMPLE_INTERVAL_MS;
      demoUpdate(now, demo);
      for (uint8_t i = 0; i < SIG_COUNT; i++) signals[i] = demo.signals[i];
      bus.dme = bus.ibus = bus.canBus = bus.wideband = bus.widebandSeen = true;
      sampleNow = true;
    }
  } else {
    klinePage = currentPage;
    klineComprehensive = sdLogger.isLogging();
    klineOff = bus.dmeOff;
    static uint32_t seenSeq = 0;
    uint32_t seq = klineSampleSeq;
    if (seq != seenSeq) {
      seenSeq = seq;
      bus.dme = klineOk && !bus.dmeOff;
      bool ms43 = dmeKind == DmeKind::Ms43;
      if (ms43 != bus.dmeMs43) {
        // The two DMEs' VANOS readings need different scales (updateGraphs()).
        bus.dmeMs43 = ms43;
        vanosGraph.begin(4, ms43 ? 0.0f : -10.0f, ms43 ? 160.0f : 70.0f);
      }
      decodeAllSignals();
      sampleNow = true;
      nextSampleDue = now + SAMPLE_IDLE_INTERVAL_MS;
    } else if (static_cast<int32_t>(now - nextSampleDue) >= 0) {
      nextSampleDue = now + SAMPLE_IDLE_INTERVAL_MS;
      sampleNow = true;
    }
    if (bus.dmeOff) bus.dme = false;  // K-Line left to an OBD tester (settings)
  }
  if (sampleNow) {
    updateGraphs(currentPage);
    sampleCounter++;
    if (sdLogger.isLogging()) writeSdRow();
  }

  renderFrameIfDue();
}
