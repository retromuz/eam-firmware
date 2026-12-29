#include "wifi_portal.h"

#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>

#include <stdarg.h>
#include <stdio.h>

#include <algorithm>
#include <vector>

#include "board_config.h"
#include "esp32-hal-hosted.h"
#include "esp_log.h"
#include "serial_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sd_logger.h"

namespace {
WebServer server(80);
SdLogger *logger = nullptr;
volatile bool apRunning = false;
volatile uint8_t stationCount = 0;  // refreshed by the web task, read by loop()
volatile bool serverWanted = false;   // set by start()/stop(), acted on by the web task
volatile bool serverRunning = false;  // the web task's acknowledgement
bool taskStarted = false;
bool pinsSet = false;
char apPassword[9] = "";  // 8 hex digits, loaded/made in begin()
// Where the password is kept: the same NVS namespace as the display settings (main.cpp).
constexpr const char *PREFS_NAMESPACE = "e46dash";
constexpr const char *PREFS_WIFI_PASSWORD = "wifiPw";

bool validPassword(const String &pw) {
  if (pw.length() != 8) return false;
  for (size_t i = 0; i < pw.length(); i++) {
    if (!isxdigit(static_cast<unsigned char>(pw[i]))) return false;
  }
  return true;
}

// A new random password (esp_random() is the chip's hardware random number generator),
// saved to flash. Returns false if it could not be saved (it is used anyway).
bool makePassword() {
  snprintf(apPassword, sizeof(apPassword), "%08lX", static_cast<unsigned long>(esp_random()));
  Preferences prefs;
  bool saved = prefs.begin(PREFS_NAMESPACE, false) &&
               prefs.putString(PREFS_WIFI_PASSWORD, apPassword) == strlen(apPassword);
  prefs.end();
  if (!saved) Serial.println("Wi-Fi: could not save the password to flash (NVS).");
  return saved;
}
char apAddress[16] = "";  // the access point's IP address, set in start()

constexpr uint32_t CARD_LOCK_TIMEOUT_MS = 200;
constexpr uint32_t STATION_POLL_INTERVAL_MS = 1000;

// WIFI_DEBUG_LOG: ESP-Hosted's and the SDIO driver's log lines normally go to UART0,
// which is not wired on this board (serial_log.h).
void enableWifiDebugLog() { routeLogsToSerial(); }

// Holds a shared use of the card (SdLogger::lockCardShared()) for the length of one
// request - side by side with a playing video or slideshow, but not the USB drive.
class CardGuard {
 public:
  CardGuard() {
    if (logger != nullptr && logger->lockCardShared(CARD_LOCK_TIMEOUT_MS)) {
      if (logger->cardPresent() && !logger->usbShared()) {
        _ok = true;
      } else {
        logger->unlockCardShared();
      }
    }
  }
  ~CardGuard() {
    if (_ok) logger->unlockCardShared();
  }
  bool ok() const { return _ok; }

 private:
  bool _ok = false;
};

struct FileEntry {
  String name;
  size_t size;
};

String htmlEscape(const String &in) {
  String out;
  out.reserve(in.length() + 8);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    switch (c) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      case '\'': out += "&#39;"; break;
      default: out += c;
    }
  }
  return out;
}

String urlEncode(const String &in) {
  static const char HEX_DIGITS[] = "0123456789ABCDEF";
  String out;
  out.reserve(in.length() * 3);
  for (size_t i = 0; i < in.length(); i++) {
    uint8_t c = static_cast<uint8_t>(in[i]);
    if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
      out += static_cast<char>(c);
    } else {
      out += '%';
      out += HEX_DIGITS[c >> 4];
      out += HEX_DIGITS[c & 0x0F];
    }
  }
  return out;
}

// Only plain file names in the card's root: no paths, no hidden/system files.
bool validFileName(const String &name) {
  if (name.length() == 0 || name.length() > 96 || name[0] == '.') return false;
  for (size_t i = 0; i < name.length(); i++) {
    char c = name[i];
    if (c == '/' || c == '\\' || c == ':' || static_cast<uint8_t>(c) < 0x20) return false;
  }
  return true;
}

bool isCsv(const String &name) {
  String lower = name;
  lower.toLowerCase();
  return lower.endsWith(".csv");
}

String formatSize(size_t bytes) {
  char buf[24];
  if (bytes < 1024) {
    snprintf(buf, sizeof(buf), "%u B", static_cast<unsigned>(bytes));
  } else if (bytes < 1024UL * 1024UL) {
    snprintf(buf, sizeof(buf), "%.1f KB", bytes / 1024.0);
  } else {
    snprintf(buf, sizeof(buf), "%.2f MB", bytes / (1024.0 * 1024.0));
  }
  return String(buf);
}

const char PAGE_HEAD[] =
    "<!DOCTYPE html><html><head><meta charset=\"utf-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
    "<title>E46 Dash logs</title><style>"
    "body{font-family:-apple-system,system-ui,sans-serif;margin:16px;background:#111;color:#eee}"
    "a{color:#7cf}h2{margin:0 0 12px}p{color:#aaa}"
    "table{border-collapse:collapse;width:100%}"
    "td,th{padding:10px 6px;border-bottom:1px solid #333;text-align:left}"
    "td.r,th.r{text-align:right}.rec{color:#fa0}"
    "button{background:#933;color:#fff;border:0;padding:6px 10px;border-radius:4px}"
    "form{margin:0}</style></head><body><h2>E46 Dash &ndash; SD card</h2>";
const char PAGE_TAIL[] = "</body></html>";

void sendMessagePage(int code, const String &message) {
  String body = PAGE_HEAD;
  body += "<p>" + htmlEscape(message) + "</p><p><a href=\"/\">Back to the file list</a></p>";
  body += PAGE_TAIL;
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "text/html", body);
}

void sendCardUnavailable() {
  if (logger != nullptr && logger->usbShared()) {
    sendMessagePage(503,
                    "The SD card is connected to a computer or phone as a USB drive. "
                    "Eject it there, then reload this page.");
  } else {
    sendMessagePage(503, "No SD card is mounted.");
  }
}

void handleRoot() {
  CardGuard guard;
  if (!guard.ok()) {
    sendCardUnavailable();
    return;
  }

  std::vector<FileEntry> files;
  File root = logger->cardFs().open("/");
  if (root && root.isDirectory()) {
    File f = root.openNextFile();
    while (f) {
      if (!f.isDirectory()) {
        String name = f.name();
        int slash = name.lastIndexOf('/');
        if (slash >= 0) name = name.substring(slash + 1);
        if (validFileName(name)) files.push_back({name, f.size()});
      }
      f.close();
      f = root.openNextFile();
    }
  }
  if (root) root.close();
  // log_NNNN.csv names sort by number, so newest first is simply descending order.
  std::sort(files.begin(), files.end(),
            [](const FileEntry &a, const FileEntry &b) { return a.name > b.name; });

  String active = logger->activeLogName();

  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  server.sendContent(PAGE_HEAD);

  String line;
  line.reserve(512);
  line = "<p>";
  line += String(static_cast<unsigned>(files.size())) + " file(s).";
  if (active.length() > 0) {
    line += " <span class=\"rec\">Recording to " + htmlEscape(active) +
            " &ndash; long-press the button to stop before downloading it.</span>";
  }
  line += "</p><table><tr><th>File</th><th class=\"r\">Size</th><th></th></tr>";
  server.sendContent(line);

  for (const FileEntry &e : files) {
    String nameHtml = htmlEscape(e.name);
    String nameUrl = urlEncode(e.name);
    line = "<tr><td>";
    if (e.name == active) {
      line += nameHtml + " <span class=\"rec\">(recording)</span></td><td class=\"r\">" +
              formatSize(e.size) + "</td><td></td></tr>";
    } else {
      line += "<a href=\"/download?name=" + nameUrl + "\">" + nameHtml + "</a></td>";
      line += "<td class=\"r\">" + formatSize(e.size) + "</td><td class=\"r\">";
      if (isCsv(e.name)) {
        line += "<form method=\"post\" action=\"/delete\" "
                "onsubmit=\"return confirm('Delete this log file?')\">"
                "<input type=\"hidden\" name=\"name\" value=\"";
        line += nameHtml + "\"><button>Delete</button></form>";
      }
      line += "</td></tr>";
    }
    server.sendContent(line);
  }
  server.sendContent("</table>");
  server.sendContent(PAGE_TAIL);
  server.sendContent("");  // ends the chunked response
}

void handleDownload() {
  String name = server.arg("name");
  if (!validFileName(name)) {
    sendMessagePage(400, "Bad file name.");
    return;
  }
  if (logger != nullptr && name == logger->activeLogName()) {
    sendMessagePage(409, name + " is being recorded. Long-press the button to stop logging, "
                               "then download it.");
    return;
  }
  CardGuard guard;
  if (!guard.ok()) {
    sendCardUnavailable();
    return;
  }
  File f = logger->cardFs().open("/" + name, FILE_READ);
  if (!f || f.isDirectory()) {
    if (f) f.close();
    sendMessagePage(404, name + " was not found.");
    return;
  }
  server.sendHeader("Content-Disposition", "attachment; filename=\"" + name + "\"");
  server.streamFile(f, isCsv(name) ? "text/csv" : "application/octet-stream");
  f.close();
}

void handleDelete() {
  String name = server.arg("name");
  if (!validFileName(name) || !isCsv(name)) {
    sendMessagePage(400, "Only .csv log files can be deleted here.");
    return;
  }
  if (logger != nullptr && name == logger->activeLogName()) {
    sendMessagePage(409, name + " is being recorded and can't be deleted now.");
    return;
  }
  CardGuard guard;
  if (!guard.ok()) {
    sendCardUnavailable();
    return;
  }
  if (!logger->cardFs().remove("/" + name)) {
    sendMessagePage(500, "Could not delete " + name + ".");
    return;
  }
  Serial.printf("Wi-Fi: deleted %s\n", name.c_str());
  server.sendHeader("Location", "/");
  server.send(303, "text/plain", "");
}

void handleNotFound() { sendMessagePage(404, "Page not found."); }

void webTask(void *) {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/download", HTTP_GET, handleDownload);
  server.on("/delete", HTTP_POST, handleDelete);
  server.onNotFound(handleNotFound);

  uint32_t nextStationPoll = 0;
  for (;;) {
    // The WebServer object is only ever touched from this task; start()/stop() just ask.
    if (serverWanted && !serverRunning) {
      server.begin();
      serverRunning = true;
    } else if (!serverWanted && serverRunning) {
      server.stop();
      serverRunning = false;
      stationCount = 0;
    }

    if (serverRunning) {
      server.handleClient();
      uint32_t now = millis();
      if (static_cast<int32_t>(now - nextStationPoll) >= 0) {
        nextStationPoll = now + STATION_POLL_INTERVAL_MS;
        stationCount = WiFi.softAPgetStationNum();
      }
      vTaskDelay(pdMS_TO_TICKS(2));
    } else {
      vTaskDelay(pdMS_TO_TICKS(50));
    }
  }
}
}  // namespace

bool WifiPortal::begin(SdLogger &sdLogger) {
  logger = &sdLogger;
  if (!WIFI_PORTAL_ENABLED) return false;

  // The password made the first time, from flash; a new one if there is none yet.
  String saved;
  Preferences prefs;
  if (prefs.begin(PREFS_NAMESPACE, true)) {  // read-only; fails until something is saved
    saved = prefs.getString(PREFS_WIFI_PASSWORD, "");
    prefs.end();
  }
  if (validPassword(saved)) {
    snprintf(apPassword, sizeof(apPassword), "%s", saved.c_str());
  } else {
    makePassword();
    Serial.println("Wi-Fi: made a new password and saved it.");
  }

  // Core 0, low priority: the Wi-Fi stack's own tasks also run there, and loop() (core 1)
  // keeps the display, buses and logger going during long downloads. The task idles until
  // start() asks for the web server.
  if (xTaskCreatePinnedToCore(webTask, "wifi_portal", 8192, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("Wi-Fi: could not start the web server task.");
    return false;
  }
  taskStarted = true;
  return true;
}

bool WifiPortal::start() {
  if (apRunning) return true;
  if (!taskStarted) return false;

  // The SDIO pins can only be given before ESP-Hosted starts; Bluetooth (nav_ble.cpp)
  // may already have started it with the same pins.
  if (!pinsSet) {
    if (!hostedIsInitialized()) {
      WiFi.setPins(WIFI_C6_SDIO_CLK, WIFI_C6_SDIO_CMD, WIFI_C6_SDIO_D0, WIFI_C6_SDIO_D1,
                   WIFI_C6_SDIO_D2, WIFI_C6_SDIO_D3, WIFI_C6_RESET);
    }
    WiFi.persistent(false);  // don't store the network settings in flash
    pinsSet = true;
  }
  if (WIFI_DEBUG_LOG) {
    enableWifiDebugLog();
    Serial.printf("Wi-Fi debug: starting ESP-Hosted - SDIO CLK %d CMD %d D0-D3 %d/%d/%d/%d, "
                  "C6 reset GPIO%d\n",
                  WIFI_C6_SDIO_CLK, WIFI_C6_SDIO_CMD, WIFI_C6_SDIO_D0, WIFI_C6_SDIO_D1,
                  WIFI_C6_SDIO_D2, WIFI_C6_SDIO_D3, WIFI_C6_RESET);
  }
  uint32_t startMs = millis();
  if (!WiFi.mode(WIFI_AP)) {
    Serial.println("Wi-Fi: the ESP32-C6 did not respond (ESP-Hosted firmware missing?).");
    if (WIFI_DEBUG_LOG) {
      Serial.printf("Wi-Fi debug: gave up after %lu ms. Errors above (if any) are from the "
                    "core and ESP-Hosted; none at all usually means the C6 never answered on "
                    "SDIO (no C6, no ESP-Hosted firmware, or held in reset).\n",
                    static_cast<unsigned long>(millis() - startMs));
    }
    return false;
  }

  uint32_t major = 0, minor = 0, patch = 0;
  hostedGetSlaveVersion(&major, &minor, &patch);
  Serial.printf("Wi-Fi: ESP32-C6 running ESP-Hosted %lu.%lu.%lu.\n", static_cast<unsigned long>(major),
                static_cast<unsigned long>(minor), static_cast<unsigned long>(patch));
  if (WIFI_DEBUG_LOG) {
    uint32_t hostMajor = 0, hostMinor = 0, hostPatch = 0;
    hostedGetHostVersion(&hostMajor, &hostMinor, &hostPatch);
    Serial.printf("Wi-Fi debug: C6 answered after %lu ms; this firmware expects ESP-Hosted "
                  "%lu.%lu.%lu%s\n",
                  static_cast<unsigned long>(millis() - startMs),
                  static_cast<unsigned long>(hostMajor), static_cast<unsigned long>(hostMinor),
                  static_cast<unsigned long>(hostPatch),
                  (hostMajor == major && hostMinor == minor && hostPatch == patch)
                      ? " (match)."
                      : " - versions differ.");
  }

  if (!WiFi.softAP(WIFI_AP_SSID, apPassword, WIFI_AP_CHANNEL, /*ssid_hidden=*/0,
                   WIFI_AP_MAX_CLIENTS)) {
    Serial.println("Wi-Fi: could not start the access point.");
    WiFi.mode(WIFI_OFF);
    return false;
  }
  snprintf(apAddress, sizeof(apAddress), "%s", WiFi.softAPIP().toString().c_str());
  serverWanted = true;
  apRunning = true;
  Serial.printf("Wi-Fi: on. Network \"%s\", password %s - open http://%s\n", WIFI_AP_SSID,
                apPassword, apAddress);
  return true;
}

void WifiPortal::stop() {
  if (!apRunning) return;
  serverWanted = false;
  // Give the web task a moment to close the server. A download in progress may keep it
  // busy; dropping the access point below ends that connection anyway.
  for (int i = 0; i < 40 && serverRunning; i++) delay(50);
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  apRunning = false;
  stationCount = 0;
  Serial.println("Wi-Fi: off.");
}

bool WifiPortal::toggle() {
  if (apRunning) {
    stop();
  } else {
    start();
  }
  return apRunning;
}

bool WifiPortal::running() const { return apRunning; }

uint8_t WifiPortal::clientCount() const { return apRunning ? stationCount : 0; }

const char *WifiPortal::password() const { return apPassword; }

bool WifiPortal::newPassword() {
  bool saved = makePassword();
  Serial.printf("Wi-Fi: new password %s%s\n", apPassword, saved ? "" : " (not saved)");
  if (apRunning) {
    stop();
    start();
  }
  return saved;
}

const char *WifiPortal::address() const { return apAddress; }
