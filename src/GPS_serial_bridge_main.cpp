#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <EEPROM.h>
#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <Adafruit_NeoPixel.h>

#define EEPROM_SIZE 512
#define CONFIG_MAGIC 0x47505342UL   // "GPSB"
constexpr uint32_t DEBUG_BOOT_DELAY_MS = 3000;
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000;
constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 5000;
constexpr char FALLBACK_AP_SSID[] = "GPS-Serial-Bridge";
constexpr char FALLBACK_AP_PASSWORD[] = "gpsbridge123";
constexpr uint32_t STATUS_LED_BLINK_MS = 250;
constexpr uint32_t BNO_SAMPLE_INTERVAL_MS = 200;

#ifndef GPS_UART_RX_PIN
#define GPS_UART_RX_PIN 20
#endif

#ifndef GPS_UART_TX_PIN
#define GPS_UART_TX_PIN 21
#endif

#ifndef BNO055_SDA_PIN
#define BNO055_SDA_PIN 6
#endif

#ifndef BNO055_SCL_PIN
#define BNO055_SCL_PIN 7
#endif

constexpr uint8_t BNO055_I2C_ADDR_LOW = 0x28;
constexpr uint8_t BNO055_I2C_ADDR_HIGH = 0x29;

WebServer webServer(80);
WiFiServer *tcpServer = nullptr;
WiFiClient tcpClient;
HardwareSerial gpsSerial(1);
Adafruit_NeoPixel statusPixel(1, BOARD_WS2812_PIN, NEO_RGB + NEO_KHZ800);
Adafruit_BNO055 bno055(55, BNO055_I2C_ADDR_LOW, &Wire);
#define debugSerial Serial

// ---------------- CONFIG ----------------

struct Config {
  uint32_t magic;
  char ssid[32];
  char password[64];
  char hostname[32];
  uint32_t gpsBaud;
  uint16_t tcpPort;
};

Config config;

String lastNMEALine = "";
String uartLineBuffer = "";
wl_status_t lastWiFiStatus = WL_IDLE_STATUS;
bool bnoReady = false;
uint8_t bnoAddress = 0;
unsigned long lastBnoSampleMs = 0;
float lastHeadingDeg = NAN;
float lastRollDeg = NAN;
float lastPitchDeg = NAN;

struct BnoCalibration {
  uint8_t system;
  uint8_t gyro;
  uint8_t accel;
  uint8_t mag;
};

BnoCalibration lastBnoCalibration = {0, 0, 0, 0};

enum LedState {
  LED_OFF,
  LED_CONNECTING,
  LED_CONNECTED,
  LED_FAILSAFE
};

LedState currentLedState = LED_OFF;
bool ledBlinkOn = false;
unsigned long lastLedToggleMs = 0;

// ---------------- HELPERS ----------------

String htmlEscape(const String &s) {
  String out;
  out.reserve(s.length());
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') out += F("&amp;");
    else if (c == '<') out += F("&lt;");
    else if (c == '>') out += F("&gt;");
    else if (c == '"') out += F("&quot;");
    else out += c;
  }
  return out;
}

void debugPrint(const String &msg) {
  debugSerial.println(msg);
}

void showPixel(uint8_t r, uint8_t g, uint8_t b) {
  statusPixel.setPixelColor(0, statusPixel.Color(r, g, b));
  statusPixel.show();
}

void setLedState(LedState state) {
  currentLedState = state;

  switch (state) {
    case LED_OFF:
      ledBlinkOn = false;
      showPixel(0, 0, 0);
      break;
    case LED_CONNECTING:
      ledBlinkOn = true;
      lastLedToggleMs = millis();
      showPixel(96, 64, 0);
      break;
    case LED_CONNECTED:
      ledBlinkOn = false;
      showPixel(0, 96, 0);
      break;
    case LED_FAILSAFE:
      ledBlinkOn = false;
      showPixel(96, 0, 0);
      break;
  }
}

void serviceLed() {
  if (currentLedState != LED_CONNECTING) {
    return;
  }

  unsigned long now = millis();
  if (now - lastLedToggleMs < STATUS_LED_BLINK_MS) {
    return;
  }

  lastLedToggleMs = now;
  ledBlinkOn = !ledBlinkOn;
  if (ledBlinkOn) {
    showPixel(96, 64, 0);
  } else {
    showPixel(0, 0, 0);
  }
}

const char *wifiStatusToString(wl_status_t status) {
  switch (status) {
    case WL_NO_SHIELD: return "NO_SHIELD";
    case WL_IDLE_STATUS: return "IDLE";
    case WL_NO_SSID_AVAIL: return "NO_SSID";
    case WL_SCAN_COMPLETED: return "SCAN_DONE";
    case WL_CONNECTED: return "CONNECTED";
    case WL_CONNECT_FAILED: return "CONNECT_FAILED";
    case WL_CONNECTION_LOST: return "CONNECTION_LOST";
    case WL_DISCONNECTED: return "DISCONNECTED";
    default: return "UNKNOWN";
  }
}

void setDefaultConfig() {
  memset(&config, 0, sizeof(config));
  config.magic = CONFIG_MAGIC;
  strncpy(config.ssid, "Guppy", sizeof(config.ssid) - 1);
  strncpy(config.password, "Sm0rg4s0st", sizeof(config.password) - 1);
  strncpy(config.hostname, "gps-serial-bridge", sizeof(config.hostname) - 1);
  config.gpsBaud = 9600;
  config.tcpPort = 10110;
}

void saveConfig() {
  EEPROM.put(0, config);
  EEPROM.commit();
  debugPrint("Config saved");
}

void loadConfig() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.get(0, config);

  if (config.magic != CONFIG_MAGIC) {
    debugPrint("No valid config in EEPROM, loading defaults");
    setDefaultConfig();
    saveConfig();
  }

  if (config.gpsBaud < 1200 || config.gpsBaud > 115200) {
    config.gpsBaud = 9600;
  }
  if (config.tcpPort == 0) {
    config.tcpPort = 10110;
  }
  if (strlen(config.hostname) == 0) {
    strncpy(config.hostname, "gps-serial-bridge", sizeof(config.hostname) - 1);
  }
}

void restartTCPServer() {
  if (tcpClient) {
    tcpClient.stop();
  }

  if (tcpServer != nullptr) {
    delete tcpServer;
    tcpServer = nullptr;
  }

  tcpServer = new WiFiServer(config.tcpPort);
  tcpServer->begin();
  tcpServer->setNoDelay(true);

  debugPrint("TCP server started on port " + String(config.tcpPort));
}

void startFallbackAP() {
  if (WiFi.softAPgetStationNum() >= 0 && WiFi.getMode() == WIFI_MODE_APSTA) {
    return;
  }

  if (WiFi.softAP(FALLBACK_AP_SSID, FALLBACK_AP_PASSWORD)) {
    debugPrint("Fallback AP started: " + String(FALLBACK_AP_SSID));
    debugPrint("Fallback AP IP: " + WiFi.softAPIP().toString());
  } else {
    debugPrint("Failed to start fallback AP");
  }
}

void stopFallbackAP() {
  if (WiFi.getMode() != WIFI_MODE_AP && WiFi.getMode() != WIFI_MODE_APSTA) {
    return;
  }

  if (WiFi.softAPdisconnect(true)) {
    debugPrint("Fallback AP stopped");
  } else {
    debugPrint("Fallback AP stop requested");
  }

  WiFi.mode(WIFI_STA);
}

void connectWiFi() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.setHostname(config.hostname);
  WiFi.begin(config.ssid, config.password);
  setLedState(LED_CONNECTING);

  debugPrint("Connecting to WiFi: " + String(config.ssid));
  debugPrint("Fallback AP SSID: " + String(FALLBACK_AP_SSID));

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_CONNECT_TIMEOUT_MS) {
    serviceLed();
    delay(50);
  }

  wl_status_t status = WiFi.status();
  lastWiFiStatus = status;

  if (status == WL_CONNECTED) {
    stopFallbackAP();
    setLedState(LED_CONNECTED);
    debugPrint("WiFi connected");
    debugPrint("IP: " + WiFi.localIP().toString());
  } else {
    setLedState(LED_FAILSAFE);
    debugPrint("WiFi connect timeout, status=" + String(wifiStatusToString(status)));
  }
}

void ensureWiFiConnected() {
  static unsigned long lastAttempt = 0;
  wl_status_t status = WiFi.status();
  if (status != lastWiFiStatus) {
    debugPrint("WiFi status: " + String(wifiStatusToString(status)));
    if (status == WL_CONNECTED) {
      stopFallbackAP();
      setLedState(LED_CONNECTED);
      debugPrint("WiFi IP: " + WiFi.localIP().toString());
    }
    lastWiFiStatus = status;
  }

  if (status == WL_CONNECTED) {
    return;
  }

  unsigned long now = millis();
  if (now - lastAttempt < WIFI_RETRY_INTERVAL_MS) {
    return;
  }
  lastAttempt = now;

  debugPrint("WiFi disconnected, reconnecting (status=" + String(wifiStatusToString(status)) + ")");
  // Keep the LED in failsafe red while the recovery AP is available.
  setLedState(LED_FAILSAFE);
  startFallbackAP();
  WiFi.mode(WIFI_AP_STA);
  WiFi.reconnect();
}

void acceptTCPClient() {
  if (tcpClient && tcpClient.connected()) {
    return;
  }

  if (tcpClient) {
    tcpClient.stop();
  }

  if (tcpServer == nullptr) {
    return;
  }

  WiFiClient newClient = tcpServer->available();
  if (newClient) {
    newClient.setNoDelay(true);
    tcpClient = newClient;
    debugPrint("TCP client connected from " + tcpClient.remoteIP().toString());
  }
}

bool looksLikeNMEA(const String &line) {
  return line.length() > 6 && line[0] == '$';
}

String formatNMEAChecksum(uint8_t checksum) {
  const char hexDigits[] = "0123456789ABCDEF";
  String out;
  out += hexDigits[(checksum >> 4) & 0x0F];
  out += hexDigits[checksum & 0x0F];
  return out;
}

String formatHexByte(uint8_t value) {
  const char hexDigits[] = "0123456789ABCDEF";
  String out = "0x";
  out += hexDigits[(value >> 4) & 0x0F];
  out += hexDigits[value & 0x0F];
  return out;
}

String makeNMEASentence(const String &payload) {
  uint8_t checksum = 0;
  for (size_t i = 0; i < payload.length(); ++i) {
    checksum ^= static_cast<uint8_t>(payload[i]);
  }

  String line;
  line.reserve(payload.length() + 5);
  line += '$';
  line += payload;
  line += '*';
  line += formatNMEAChecksum(checksum);
  return line;
}

float normalizeHeadingDegrees(float headingDeg) {
  while (headingDeg < 0.0f) {
    headingDeg += 360.0f;
  }
  while (headingDeg >= 360.0f) {
    headingDeg -= 360.0f;
  }
  return headingDeg;
}

void forwardLineToTCP(const String &line) {
  if (!tcpClient || !tcpClient.connected()) {
    return;
  }

  tcpClient.print(line);
  tcpClient.print("\r\n");
}

void forwardLineToUsbSerial(const String &line) {
  debugSerial.print(line);
  debugSerial.print("\r\n");
}

void publishNMEALine(const String &line) {
  if (line.length() == 0) {
    return;
  }

  lastNMEALine = line;
  forwardLineToUsbSerial(line);
  forwardLineToTCP(line);
}

void logBnoCalibration() {
  if (!bnoReady) {
    return;
  }

  uint8_t system = 0;
  uint8_t gyro = 0;
  uint8_t accel = 0;
  uint8_t mag = 0;
  bno055.getCalibration(&system, &gyro, &accel, &mag);

  if (system == lastBnoCalibration.system &&
      gyro == lastBnoCalibration.gyro &&
      accel == lastBnoCalibration.accel &&
      mag == lastBnoCalibration.mag) {
    return;
  }

  lastBnoCalibration = {system, gyro, accel, mag};
  debugPrint(
    "BNO055 calib SYS=" + String(system) +
    " G=" + String(gyro) +
    " A=" + String(accel) +
    " M=" + String(mag));
}

void scanI2CBus() {
  uint8_t deviceCount = 0;

  debugPrint(
    "Scanning I2C bus on SDA=" + String(BNO055_SDA_PIN) +
    " SCL=" + String(BNO055_SCL_PIN));

  for (uint8_t address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    uint8_t error = Wire.endTransmission();

    if (error == 0) {
      debugPrint("I2C device found at " + formatHexByte(address));
      ++deviceCount;
    }
  }

  if (deviceCount == 0) {
    debugPrint("No I2C devices detected");
  } else {
    debugPrint("I2C scan complete, devices found: " + String(deviceCount));
  }
}

void setupBno055() {
  Wire.begin(BNO055_SDA_PIN, BNO055_SCL_PIN);
  Wire.setClock(400000);
  scanI2CBus();

  const uint8_t candidateAddresses[] = {BNO055_I2C_ADDR_LOW, BNO055_I2C_ADDR_HIGH};
  bnoReady = false;
  bnoAddress = 0;

  for (uint8_t address : candidateAddresses) {
    Adafruit_BNO055 candidate(55, address, &Wire);
    if (!candidate.begin()) {
      debugPrint("BNO055 not found at " + formatHexByte(address));
      continue;
    }

    bno055 = candidate;
    bnoReady = true;
    bnoAddress = address;
    break;
  }

  if (!bnoReady) {
    debugPrint("BNO055 not detected on I2C at 0x28 or 0x29");
    return;
  }

  delay(20);
  bno055.setExtCrystalUse(true);
  debugPrint(
    "BNO055 ready at " + formatHexByte(bnoAddress) +
    " on SDA=" + String(BNO055_SDA_PIN) +
    " SCL=" + String(BNO055_SCL_PIN));
}

void handleBno055Input() {
  if (!bnoReady) {
    return;
  }

  unsigned long now = millis();
  if (now - lastBnoSampleMs < BNO_SAMPLE_INTERVAL_MS) {
    return;
  }
  lastBnoSampleMs = now;

  imu::Vector<3> euler = bno055.getVector(Adafruit_BNO055::VECTOR_EULER);
  float headingDeg = normalizeHeadingDegrees(euler.x());
  float rollDeg = euler.y();
  float pitchDeg = euler.z();

  if (isnan(headingDeg) || isnan(rollDeg) || isnan(pitchDeg)) {
    return;
  }

  lastHeadingDeg = headingDeg;
  lastRollDeg = rollDeg;
  lastPitchDeg = pitchDeg;
  logBnoCalibration();

  publishNMEALine(makeNMEASentence("HCHDM," + String(headingDeg, 1) + ",M"));
  publishNMEALine(makeNMEASentence(
    "HCXDR,A," + String(rollDeg, 1) + ",D,ROLL,A," + String(pitchDeg, 1) + ",D,PITCH"));
}

void handleUARTInput() {
  while (gpsSerial.available() > 0) {
    char c = (char)gpsSerial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      String line = uartLineBuffer;
      uartLineBuffer = "";

      line.trim();
      if (line.length() > 0 && looksLikeNMEA(line)) {
        publishNMEALine(line);
      }
    } else {
      if (uartLineBuffer.length() < 120) {
        uartLineBuffer += c;
      } else {
        uartLineBuffer = "";
      }
    }
  }
}

void handleTCPInputToUART() {
  if (!tcpClient || !tcpClient.connected()) {
    return;
  }

  while (tcpClient.available() > 0) {
    char c = (char)tcpClient.read();
    gpsSerial.write((uint8_t)c);
  }
}

String makePage() {
  String page;
  page.reserve(4700);

  page += F("<!doctype html><html><head><meta charset='utf-8'>");
  page += F("<meta name='viewport' content='width=device-width,initial-scale=1'>");
  page += F("<title>GPS Serial Bridge</title>");
  page += F("<style>");
  page += F("body{font-family:Arial,sans-serif;max-width:720px;margin:20px auto;padding:0 12px;}");
  page += F("input{width:100%;padding:8px;margin:4px 0 12px 0;box-sizing:border-box;}");
  page += F("button{padding:10px 16px;}");
  page += F("pre{background:#f4f4f4;padding:12px;overflow:auto;}");
  page += F(".card{border:1px solid #ddd;border-radius:8px;padding:14px;margin-bottom:16px;}");
  page += F("</style></head><body>");

  page += F("<h1>GPS Serial Bridge</h1>");

  page += F("<div class='card'>");
  page += F("<h2>Status</h2>");
  page += F("<p><b>WiFi:</b> ");
  page += (WiFi.status() == WL_CONNECTED) ? "Connected" : "Disconnected";
  page += F("</p>");

  page += F("<p><b>WiFi status:</b> ");
  page += wifiStatusToString(WiFi.status());
  page += F("</p>");

  page += F("<p><b>IP:</b> ");
  page += (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "-";
  page += F("</p>");

  page += F("<p><b>Fallback AP:</b> ");
  page += htmlEscape(String(FALLBACK_AP_SSID));
  page += F("</p>");

  page += F("<p><b>Fallback AP IP:</b> ");
  page += WiFi.softAPIP().toString();
  page += F("</p>");

  page += F("<p><b>Hostname:</b> ");
  page += htmlEscape(String(config.hostname));
  page += F("</p>");

  page += F("<p><b>TCP Port:</b> ");
  page += String(config.tcpPort);
  page += F("</p>");

  page += F("<p><b>GPS Baud:</b> ");
  page += String(config.gpsBaud);
  page += F("</p>");

  page += F("<p><b>GPS RX Pin:</b> ");
  page += String(GPS_UART_RX_PIN);
  page += F("</p>");

  page += F("<p><b>GPS TX Pin:</b> ");
  page += String(GPS_UART_TX_PIN);
  page += F("</p>");

  page += F("<p><b>BNO055:</b> ");
  page += bnoReady ? "Detected" : "Not detected";
  page += F("</p>");

  page += F("<p><b>BNO055 I2C:</b> SDA ");
  page += String(BNO055_SDA_PIN);
  page += F(", SCL ");
  page += String(BNO055_SCL_PIN);
  if (bnoAddress != 0) {
    page += F(", addr ");
    page += formatHexByte(bnoAddress);
  }
  page += F("</p>");

  page += F("<p><b>BNO055 calibration:</b> SYS ");
  page += String(lastBnoCalibration.system);
  page += F(", G ");
  page += String(lastBnoCalibration.gyro);
  page += F(", A ");
  page += String(lastBnoCalibration.accel);
  page += F(", M ");
  page += String(lastBnoCalibration.mag);
  page += F("</p>");

  page += F("<p><b>Last heading/roll/pitch:</b> ");
  if (bnoReady && !isnan(lastHeadingDeg) && !isnan(lastRollDeg) && !isnan(lastPitchDeg)) {
    page += String(lastHeadingDeg, 1);
    page += F(" deg / ");
    page += String(lastRollDeg, 1);
    page += F(" deg / ");
    page += String(lastPitchDeg, 1);
    page += F(" deg");
  } else {
    page += F("-");
  }
  page += F("</p>");

  page += F("<p><b>TCP Client:</b> ");
  page += (tcpClient && tcpClient.connected()) ? tcpClient.remoteIP().toString() : "None";
  page += F("</p>");

  page += F("<p><b>Last NMEA line:</b></p><pre>");
  page += htmlEscape(lastNMEALine.length() ? lastNMEALine : "(none yet)");
  page += F("</pre>");
  page += F("</div>");

  page += F("<div class='card'>");
  page += F("<h2>Configuration</h2>");
  page += F("<form method='POST' action='/save'>");

  page += F("<label>WiFi SSID</label>");
  page += F("<input name='ssid' maxlength='31' value='");
  page += htmlEscape(String(config.ssid));
  page += F("'>");

  page += F("<label>WiFi Password</label>");
  page += F("<input name='password' maxlength='63' value='");
  page += htmlEscape(String(config.password));
  page += F("'>");

  page += F("<label>Hostname</label>");
  page += F("<input name='hostname' maxlength='31' value='");
  page += htmlEscape(String(config.hostname));
  page += F("'>");

  page += F("<label>GPS Baud</label>");
  page += F("<input name='gpsBaud' type='number' value='");
  page += String(config.gpsBaud);
  page += F("'>");

  page += F("<label>TCP Port</label>");
  page += F("<input name='tcpPort' type='number' value='");
  page += String(config.tcpPort);
  page += F("'>");

  page += F("<button type='submit'>Save and Reboot</button>");
  page += F("</form>");
  page += F("</div>");

  page += F("<div class='card'>");
  page += F("<h2>Actions</h2>");
  page += F("<form method='POST' action='/reboot'><button type='submit'>Reboot now</button></form><br>");
  page += F("<form method='POST' action='/defaults'><button type='submit'>Restore defaults and Reboot</button></form>");
  page += F("</div>");

  page += F("</body></html>");
  return page;
}

void handleRoot() {
  webServer.send(200, "text/html", makePage());
}

void handleSave() {
  if (webServer.hasArg("ssid")) {
    memset(config.ssid, 0, sizeof(config.ssid));
    strncpy(config.ssid, webServer.arg("ssid").c_str(), sizeof(config.ssid) - 1);
  }

  if (webServer.hasArg("password")) {
    memset(config.password, 0, sizeof(config.password));
    strncpy(config.password, webServer.arg("password").c_str(), sizeof(config.password) - 1);
  }

  if (webServer.hasArg("hostname")) {
    memset(config.hostname, 0, sizeof(config.hostname));
    strncpy(config.hostname, webServer.arg("hostname").c_str(), sizeof(config.hostname) - 1);
  }

  if (webServer.hasArg("gpsBaud")) {
    uint32_t baud = webServer.arg("gpsBaud").toInt();
    if (baud >= 1200 && baud <= 115200) {
      config.gpsBaud = baud;
    }
  }

  if (webServer.hasArg("tcpPort")) {
    uint16_t port = (uint16_t)webServer.arg("tcpPort").toInt();
    if (port > 0) {
      config.tcpPort = port;
    }
  }

  config.magic = CONFIG_MAGIC;
  saveConfig();

  webServer.send(200, "text/html",
    "<html><body><h1>Saved</h1><p>Rebooting...</p></body></html>");
  delay(1000);
  ESP.restart();
}

void handleReboot() {
  webServer.send(200, "text/html",
    "<html><body><h1>Rebooting...</h1></body></html>");
  delay(1000);
  ESP.restart();
}

void handleDefaults() {
  setDefaultConfig();
  saveConfig();

  webServer.send(200, "text/html",
    "<html><body><h1>Defaults restored</h1><p>Rebooting...</p></body></html>");
  delay(1000);
  ESP.restart();
}

void setupWeb() {
  webServer.on("/", HTTP_GET, handleRoot);
  webServer.on("/save", HTTP_POST, handleSave);
  webServer.on("/reboot", HTTP_POST, handleReboot);
  webServer.on("/defaults", HTTP_POST, handleDefaults);

  webServer.begin();
  debugPrint("Web server started on port 80");
}

void setup() {
  debugSerial.begin(115200);
  delay(200);
  statusPixel.begin();
  statusPixel.setBrightness(32);
  setLedState(LED_OFF);
  debugPrint("");
  debugPrint("Booting GPS Serial Bridge");
  debugPrint("Debug startup delay " + String(DEBUG_BOOT_DELAY_MS) + " ms");

  // Give USB CDC time to enumerate and let a serial monitor attach
  // before the rest of the firmware starts touching Wi-Fi and UART.
  uint32_t debugDelayStart = millis();
  while (millis() - debugDelayStart < DEBUG_BOOT_DELAY_MS) {
    delay(10);
  }

  loadConfig();
  startFallbackAP();

  gpsSerial.begin(config.gpsBaud, SERIAL_8N1, GPS_UART_RX_PIN, GPS_UART_TX_PIN);
  delay(50);
  debugPrint("GPS UART RX=" + String(GPS_UART_RX_PIN) + " TX=" + String(GPS_UART_TX_PIN));

  setupBno055();
  connectWiFi();
  restartTCPServer();
  setupWeb();

  debugPrint("Ready");
}

void loop() {
  serviceLed();
  ensureWiFiConnected();
  acceptTCPClient();
  handleUARTInput();
  handleBno055Input();
  handleTCPInputToUART();
  webServer.handleClient();

  if (tcpClient && !tcpClient.connected()) {
    tcpClient.stop();
  }

  delay(1);
}
