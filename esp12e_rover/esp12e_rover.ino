/*
  ESP-12E (NodeMCU) 2WD IoT Rover Controller (v2.0.0)
  --------------------------------------------------
  Hardware:
    - ESP-12E / NodeMCU v2 or v3 (ESP8266)
    - 1x L293D Dual H-Bridge Motor Driver
    - 2x DC Gear Motors (Left & Right) + 1x Caster Wheel

  Exact Pin Mapping (Single L293D):
    IN1 -> D8 (GPIO15)  [Left  Motor +]  (must stay LOW at boot)
    IN2 -> D7 (GPIO13)  [Left  Motor -]
    IN3 -> D6 (GPIO12)  [Right Motor +]
    IN4 -> D5 (GPIO14)  [Right Motor -]

    (D3, D2, D1, D0 are now FREE for ultrasonic/IR/servo sensors!)

  L293D Enable & Power:
    EN1,2 (pin 1) & EN3,4 (pin 9) -> 5V (always enabled)
    VCC1 (pin 16) -> 5V logic
    VCC2 (pin 8)  -> External motor battery (6V-9V recommended)
    GND (pins 4,5,12,13) -> Common GND (Battery- AND ESP-12E GND together)

  Libraries required (Arduino IDE -> Library Manager):
    - PubSubClient by Nick O'Leary
    (ESP8266WiFi comes built-in with the ESP8266 board package)

  Board settings (Arduino IDE):
    - Board: "NodeMCU 1.0 (ESP-12E Module)"
    - Upload Speed: 115200
    - Serial Monitor: 115200 baud

  Wi-Fi Credentials:
    - Put your real Wi-Fi name/password in esp12e_rover/secrets.h (gitignored)
      OR edit the fallback constants below directly.
*/

#include <ESP8266WiFi.h>
#include <PubSubClient.h>

#if __has_include("secrets.h")
#include "secrets.h"
#endif

// ============================================================
// 1. USER CONFIGURATION (EDIT THESE OR USE secrets.h)
// ============================================================
#ifdef WIFI_SSID_SECRET
const char* WIFI_SSID     = WIFI_SSID_SECRET;
const char* WIFI_PASSWORD = WIFI_PASSWORD_SECRET;
#else
const char* WIFI_SSID     = "YOUR_WIFI_NAME";      // 2.4 GHz Wi-Fi only
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
#endif

// MQTT broker (must match the GitHub Pages web dashboard)
const char*    MQTT_BROKER = "broker.emqx.io";
const uint16_t MQTT_PORT   = 1883;                 // TCP port for ESP-12E
const char*    MQTT_USER   = "";                   // Leave blank for public broker
const char*    MQTT_PASS   = "";

// Unique Rover ID — must match the Rover ID in the GitHub Pages dashboard Settings.
const char* ROVER_ID = "rover-7e4a9b2c";

// Flip either motor to true if that wheel spins backward on "Forward"
bool invertL = false;
bool invertR = false;

// Default timing settings (also adjustable live from the website)
unsigned long failsafeMs  = 1500;   // Auto-stop timeout in HOLD mode (ms)
unsigned long telemetryMs = 1000;   // Telemetry publish interval (ms)

const char* FW_VERSION = "2.0.0";

// ============================================================
// 2. PIN DEFINITIONS (NodeMCU / ESP-12E — SINGLE L293D)
// ============================================================
#ifndef D5
#define D5 14  // GPIO14
#endif
#ifndef D6
#define D6 12  // GPIO12
#endif
#ifndef D7
#define D7 13  // GPIO13
#endif
#ifndef D8
#define D8 15  // GPIO15 - boot pin (must stay LOW at boot)
#endif

const uint8_t LEFT_IN1  = D8;  // Left  Motor +
const uint8_t LEFT_IN2  = D7;  // Left  Motor -
const uint8_t RIGHT_IN3 = D6;  // Right Motor +
const uint8_t RIGHT_IN4 = D5;  // Right Motor -

// All 4 motor control pins in fixed order for initialization & reporting
const uint8_t MOTOR_PINS[4] = { LEFT_IN1, LEFT_IN2, RIGHT_IN3, RIGHT_IN4 };
uint8_t pinState[4] = {0, 0, 0, 0};

// ============================================================
// 3. RUNTIME STATE
// ============================================================
WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);

String topicBase;
String topicCmd;
String topicConfig;
String topicTelemetry;
String topicStatus;
String topicEvent;

String currentState = "stop";
String driveMode    = "hold";    // "hold" (auto-stop failsafe) or "latch" (stays on)
String lastCmd      = "boot";
long   lastSeq      = 0;
unsigned long cmdCount = 0;
bool   estopActive  = false;

// Motor directions: -1 (reverse), 0 (stop), +1 (forward)
int8_t motorL = 0;
int8_t motorR = 0;

unsigned long lastCmdTime       = 0;
unsigned long lastTelemetryTime = 0;
unsigned long lastWifiAttempt   = 0;
unsigned long lastMqttAttempt   = 0;
unsigned long lastWifiLog       = 0;
bool          wasWifiConnected  = false;
bool          hasScannedWifi    = false;
bool          pendingReboot     = false;
unsigned long rebootAt          = 0;

// Timed pulse (optional duration field in JSON commands)
bool          pulseActive = false;
unsigned long pulseEndMs  = 0;

// ============================================================
// 4. LIGHTWEIGHT JSON HELPERS (NO ArduinoJson REQUIRED)
// ============================================================
String jsonEscape(const String& s) {
  String out;
  out.reserve(s.length() + 4);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (c == '\n') {
      out += "\\n";
    } else if (c == '\r') {
      out += "\\r";
    } else if (c >= 0x20) {
      out += c;
    }
  }
  return out;
}

int findJsonValueStart(const String& json, const char* key) {
  String pattern = "\"";
  pattern += key;
  pattern += "\"";
  int keyPos = json.indexOf(pattern);
  if (keyPos < 0) return -1;
  int colonPos = json.indexOf(':', keyPos + pattern.length());
  if (colonPos < 0) return -1;
  int pos = colonPos + 1;
  while (pos < (int)json.length() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) {
    pos++;
  }
  return pos < (int)json.length() ? pos : -1;
}

bool extractJsonString(const String& json, const char* key, String& out) {
  int pos = findJsonValueStart(json, key);
  if (pos < 0 || json[pos] != '"') return false;
  pos++;
  String val;
  while (pos < (int)json.length()) {
    char c = json[pos++];
    if (c == '\\' && pos < (int)json.length()) {
      val += json[pos++];
    } else if (c == '"') {
      out = val;
      return true;
    } else {
      val += c;
    }
  }
  return false;
}

bool extractJsonLong(const String& json, const char* key, long& out) {
  int pos = findJsonValueStart(json, key);
  if (pos < 0) return false;
  int end = pos;
  if (json[end] == '-') end++;
  if (end >= (int)json.length() || !isDigit(json[end])) return false;
  while (end < (int)json.length() && isDigit(json[end])) end++;
  out = json.substring(pos, end).toInt();
  return true;
}

bool extractJsonBool(const String& json, const char* key, bool& out) {
  int pos = findJsonValueStart(json, key);
  if (pos < 0) return false;
  if (json.startsWith("true", pos))  { out = true;  return true; }
  if (json.startsWith("false", pos)) { out = false; return true; }
  if (json[pos] == '1') { out = true;  return true; }
  if (json[pos] == '0') { out = false; return true; }
  return false;
}

// ============================================================
// 5. MOTOR & PIN CONTROL (2WD DIFFERENTIAL DRIVE)
// ============================================================
void writeMotorPin(uint8_t idx, uint8_t level) {
  pinState[idx] = level ? 1 : 0;
  digitalWrite(MOTOR_PINS[idx], level ? HIGH : LOW);
}

void writeAllLow() {
  for (uint8_t i = 0; i < 4; i++) {
    writeMotorPin(i, LOW);
  }
}

void driveSingleMotor(uint8_t idxA, uint8_t idxB, int8_t dir, bool invert) {
  int8_t effective = invert ? (int8_t)(-dir) : dir;
  if (effective > 0) {
    writeMotorPin(idxA, HIGH);
    writeMotorPin(idxB, LOW);
  } else if (effective < 0) {
    writeMotorPin(idxA, LOW);
    writeMotorPin(idxB, HIGH);
  } else {
    writeMotorPin(idxA, LOW);
    writeMotorPin(idxB, LOW);
  }
}

void applyMotors(int8_t leftDir, int8_t rightDir, const char* stateLabel) {
  // Brief shoot-through dead-time when reversing direction directly
  bool reversing =
    (motorL != 0 && leftDir  != 0 && motorL != leftDir) ||
    (motorR != 0 && rightDir != 0 && motorR != rightDir);

  if (reversing) {
    writeAllLow();
    delay(15);
  }

  motorL = leftDir;
  motorR = rightDir;
  currentState = stateLabel;

  // Single L293D: D8/D7 (Left), D6/D5 (Right)
  driveSingleMotor(0, 1, leftDir,  invertL);
  driveSingleMotor(2, 3, rightDir, invertR);
}

void stopAllMotors(const char* label = "stop") {
  pulseActive = false;
  applyMotors(0, 0, label);
}

// ============================================================
// 6. MQTT PUBLISHING
// ============================================================
void publishEvent(const char* level, const String& msg) {
  Serial.printf("[%s] %s\n", level, msg.c_str());
  if (!mqtt.connected()) return;
  String payload;
  payload.reserve(200);
  payload += "{\"level\":\"";
  payload += level;
  payload += "\",\"msg\":\"";
  payload += jsonEscape(msg);
  payload += "\",\"state\":\"";
  payload += currentState;
  payload += "\",\"uptime_s\":";
  payload += String(millis() / 1000);
  payload += "}";
  mqtt.publish(topicEvent.c_str(), payload.c_str(), false);
}

void publishOnlineStatus() {
  if (!mqtt.connected()) return;
  String payload;
  payload.reserve(160);
  payload += "{\"online\":true,\"id\":\"";
  payload += jsonEscape(ROVER_ID);
  payload += "\",\"ip\":\"";
  payload += WiFi.localIP().toString();
  payload += "\",\"fw\":\"";
  payload += FW_VERSION;
  payload += "\",\"wheels\":2}";
  mqtt.publish(topicStatus.c_str(), payload.c_str(), true);  // retained
}

void publishTelemetry() {
  lastTelemetryTime = millis();
  if (!mqtt.connected()) return;

  String ipStr = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "0.0.0.0";
  long rssi    = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
  int  adcRaw  = analogRead(A0);

  char buf[640];
  int len = snprintf(
    buf, sizeof(buf),
    "{\"online\":true,\"wheels\":2,\"id\":\"%s\",\"fw\":\"%s\","
    "\"state\":\"%s\",\"mode\":\"%s\",\"estop\":%s,"
    "\"motors\":{\"l\":%d,\"r\":%d},"
    "\"pins\":{\"D8\":%u,\"D7\":%u,\"D6\":%u,\"D5\":%u},"
    "\"invert\":{\"l\":%s,\"r\":%s},"
    "\"rssi\":%ld,\"ip\":\"%s\",\"ssid\":\"%s\","
    "\"uptime_s\":%lu,\"heap\":%u,\"adc\":%d,"
    "\"failsafe_ms\":%lu,\"telemetry_ms\":%lu,"
    "\"cmd_count\":%lu,\"last_cmd\":\"%s\",\"last_seq\":%ld}",
    ROVER_ID, FW_VERSION,
    currentState.c_str(), driveMode.c_str(), estopActive ? "true" : "false",
    motorL, motorR,
    pinState[0], pinState[1], pinState[2], pinState[3],
    invertL ? "true" : "false", invertR ? "true" : "false",
    rssi, ipStr.c_str(), jsonEscape(WiFi.SSID()).c_str(),
    millis() / 1000UL, ESP.getFreeHeap(), adcRaw,
    failsafeMs, telemetryMs,
    cmdCount, jsonEscape(lastCmd).c_str(), lastSeq
  );

  if (len > 0 && len < (int)sizeof(buf)) {
    mqtt.publish(topicTelemetry.c_str(), buf, false);
  }
}

// ============================================================
// 7. COMMAND HANDLER (USED BY BOTH MQTT & USB SERIAL)
// ============================================================
bool executeMovement(const String& rawCmd, const String& mode, unsigned long durationMs, long seq, const char* source) {
  String cmd = rawCmd;
  cmd.trim();
  cmd.toLowerCase();

  // Short aliases for convenience
  if      (cmd == "f")  cmd = "forward";
  else if (cmd == "b")  cmd = "backward";
  else if (cmd == "l")  cmd = "left";
  else if (cmd == "r")  cmd = "right";
  else if (cmd == "fl") cmd = "forward_left";
  else if (cmd == "fr") cmd = "forward_right";
  else if (cmd == "bl") cmd = "backward_left";
  else if (cmd == "br") cmd = "backward_right";
  else if (cmd == "s")  cmd = "stop";

  if (seq > 0) lastSeq = seq;
  lastCmdTime = millis();
  cmdCount++;
  lastCmd = cmd;

  if (mode == "hold" || mode == "latch") {
    driveMode = mode;
  }

  // Ping / status never move motors
  if (cmd == "ping" || cmd == "status") {
    publishTelemetry();
    return true;
  }

  if (cmd == "estop") {
    estopActive = true;
    stopAllMotors("estop");
    publishEvent("warn", String("E-STOP activated from ") + source);
    publishTelemetry();
    return true;
  }

  if (cmd == "clear_estop" || cmd == "reset_estop") {
    estopActive = false;
    stopAllMotors("stop");
    publishEvent("info", String("E-STOP cleared from ") + source);
    publishTelemetry();
    return true;
  }

  if (cmd == "stop") {
    stopAllMotors("stop");
    publishTelemetry();
    return true;
  }

  // Block motion while E-STOP is latched
  if (estopActive) {
    publishEvent("warn", "Ignored '" + cmd + "' — E-STOP is active");
    publishTelemetry();
    return false;
  }

  // Match all 2WD directions (Left, Right)
  bool matched = true;
  if      (cmd == "forward")        applyMotors( 1,  1, "forward");
  else if (cmd == "backward")       applyMotors(-1, -1, "backward");
  else if (cmd == "left")           applyMotors(-1,  1, "left");
  else if (cmd == "right")          applyMotors( 1, -1, "right");
  else if (cmd == "forward_left")   applyMotors( 0,  1, "forward_left");
  else if (cmd == "forward_right")  applyMotors( 1,  0, "forward_right");
  else if (cmd == "backward_left")  applyMotors( 0, -1, "backward_left");
  else if (cmd == "backward_right") applyMotors(-1,  0, "backward_right");
  // Individual wheel tests
  else if (cmd == "test_l_fwd")     applyMotors( 1,  0, "test_l_fwd");
  else if (cmd == "test_l_rev")     applyMotors(-1,  0, "test_l_rev");
  else if (cmd == "test_r_fwd")     applyMotors( 0,  1, "test_r_fwd");
  else if (cmd == "test_r_rev")     applyMotors( 0, -1, "test_r_rev");
  else matched = false;

  if (!matched) {
    publishEvent("warn", "Unknown command: " + cmd);
    publishTelemetry();
    return false;
  }

  if (durationMs > 0 && durationMs <= 15000) {
    pulseActive = true;
    pulseEndMs  = millis() + durationMs;
  } else {
    pulseActive = false;
  }

  publishEvent("cmd", String(source) + " -> " + cmd + " (" + driveMode + ")");
  publishTelemetry();
  return true;
}

void handleConfigMessage(const String& json) {
  bool b;
  long n;
  bool changed = false;

  if (extractJsonBool(json, "invert_l", b)) { invertL = b; changed = true; }
  if (extractJsonBool(json, "invert_r", b)) { invertR = b; changed = true; }

  if (extractJsonLong(json, "failsafe_ms", n)) {
    if (n >= 300 && n <= 30000) { failsafeMs = (unsigned long)n; changed = true; }
  }
  if (extractJsonLong(json, "telemetry_ms", n)) {
    if (n >= 250 && n <= 10000) { telemetryMs = (unsigned long)n; changed = true; }
  }

  if (extractJsonBool(json, "reboot", b) && b) {
    stopAllMotors("stop");
    publishEvent("warn", "Remote reboot requested");
    pendingReboot = true;
    rebootAt = millis() + 400;
    return;
  }

  if (changed) {
    // Re-apply current motor states immediately so polarity flips take effect live
    applyMotors(motorL, motorR, currentState.c_str());
    publishEvent("info", "Configuration updated");
    publishTelemetry();
  }
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  String msg;
  msg.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) {
    msg += (char)payload[i];
  }
  msg.trim();

  String topicStr(topic);
  if (topicStr == topicConfig) {
    handleConfigMessage(msg);
    return;
  }

  if (topicStr == topicCmd) {
    if (msg.startsWith("{")) {
      String cmd;
      String mode = driveMode;
      long duration = 0;
      long seq = 0;
      if (!extractJsonString(msg, "cmd", cmd)) {
        publishEvent("warn", "Invalid JSON command (missing 'cmd')");
        return;
      }
      extractJsonString(msg, "mode", mode);
      extractJsonLong(msg, "duration", duration);
      extractJsonLong(msg, "seq", seq);
      executeMovement(cmd, mode, duration > 0 ? (unsigned long)duration : 0, seq, "web");
    } else {
      executeMovement(msg, driveMode, 0, 0, "mqtt");
    }
  }
}

// ============================================================
// 8. WI-FI & MQTT CONNECTION MANAGEMENT (NON-BLOCKING)
// ============================================================
const char* wifiStatusName(wl_status_t st) {
  switch (st) {
    case WL_IDLE_STATUS:     return "IDLE (starting)";
    case WL_NO_SSID_AVAIL:   return "NO_SSID_AVAIL (2.4 GHz network not found)";
    case WL_SCAN_COMPLETED:  return "SCAN_COMPLETED";
    case WL_CONNECTED:       return "CONNECTED";
    case WL_CONNECT_FAILED:  return "CONNECT_FAILED (check password or WPA2/WPA3 mode)";
    case WL_CONNECTION_LOST: return "CONNECTION_LOST";
    case WL_WRONG_PASSWORD:  return "WRONG_PASSWORD";
    case WL_DISCONNECTED:    return "DISCONNECTED (connecting/handshaking)";
    default:                 return "UNKNOWN";
  }
}

const char* mqttStateName(int rc) {
  switch (rc) {
    case -4: return "CONNECTION_TIMEOUT";
    case -3: return "CONNECTION_LOST";
    case -2: return "CONNECT_FAILED (DNS/TCP/internet blocked)";
    case -1: return "DISCONNECTED";
    case  1: return "BAD_PROTOCOL";
    case  2: return "BAD_CLIENT_ID";
    case  3: return "UNAVAILABLE";
    case  4: return "BAD_CREDENTIALS";
    case  5: return "UNAUTHORIZED";
    default: return "UNKNOWN";
  }
}

void scanNearbyWiFi() {
  Serial.println(F("\nScanning nearby 2.4 GHz Wi-Fi networks..."));
  int n = WiFi.scanNetworks(false, false);
  if (n <= 0) {
    Serial.println(F("No 2.4 GHz networks found (check antenna / router 2.4 GHz band)."));
  } else {
    Serial.printf("Found %d 2.4 GHz network(s):\n", n);
    for (int i = 0; i < n; i++) {
      Serial.printf("  %d) '%s' | RSSI: %d dBm | Ch: %d\n",
                    i + 1, WiFi.SSID(i).c_str(), WiFi.RSSI(i), WiFi.channel(i));
    }
  }
  Serial.println();
}

void startWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);
  WiFi.hostname(ROVER_ID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWifiAttempt = millis();
  lastWifiLog = millis();
  Serial.printf("Connecting to Wi-Fi '%s' ...\n", WIFI_SSID);
}

void maintainWiFi() {
  wl_status_t st = WiFi.status();
  bool connected = (st == WL_CONNECTED);
  if (connected && !wasWifiConnected) {
    wasWifiConnected = true;
    hasScannedWifi = false;
    Serial.printf("\nWi-Fi connected! IP: %s | RSSI: %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else if (!connected && wasWifiConnected) {
    wasWifiConnected = false;
    stopAllMotors("stop");
    Serial.printf("\nWi-Fi disconnected (%s) — motors stopped for safety.\n", wifiStatusName(st));
  }

  if (!connected && millis() - lastWifiLog > 4000UL) {
    lastWifiLog = millis();
    Serial.printf("Wi-Fi status (%d): %s\n", (int)st, wifiStatusName(st));
  }

  if (!connected && millis() - lastWifiAttempt > 15000UL) {
    lastWifiAttempt = millis();
    if (!hasScannedWifi) {
      hasScannedWifi = true;
      scanNearbyWiFi();
    }
    Serial.printf("Retrying Wi-Fi '%s'...\n", WIFI_SSID);
    WiFi.disconnect();
    delay(100);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

void maintainMqtt() {
  if (WiFi.status() != WL_CONNECTED) return;

  if (mqtt.connected()) {
    mqtt.loop();
    return;
  }

  // Stop rover immediately if MQTT drops while moving
  if (currentState != "stop" && currentState != "estop") {
    stopAllMotors("stop");
  }

  if (millis() - lastMqttAttempt < 3000UL) return;
  lastMqttAttempt = millis();

  String clientId = String("esp12e-") + ROVER_ID + "-" + String(ESP.getChipId(), HEX);
  String lwtPayload = String("{\"online\":false,\"id\":\"") + jsonEscape(ROVER_ID) + "\"}";

  Serial.printf("Connecting to MQTT %s:%u as %s ... ", MQTT_BROKER, MQTT_PORT, clientId.c_str());

  bool ok = false;
  if (strlen(MQTT_USER) > 0) {
    ok = mqtt.connect(clientId.c_str(), MQTT_USER, MQTT_PASS,
                      topicStatus.c_str(), 1, true, lwtPayload.c_str());
  } else {
    ok = mqtt.connect(clientId.c_str(),
                      topicStatus.c_str(), 1, true, lwtPayload.c_str());
  }

  if (ok) {
    Serial.println("CONNECTED!");
    mqtt.subscribe(topicCmd.c_str());
    mqtt.subscribe(topicConfig.c_str());
    publishOnlineStatus();
    publishEvent("info", "ESP-12E 2WD rover connected to MQTT broker");
    publishTelemetry();
  } else {
    int rc = mqtt.state();
    Serial.printf("failed (rc=%d: %s), retrying in 3s\n", rc, mqttStateName(rc));
  }
}

// ============================================================
// 9. USB SERIAL DEBUG COMMANDS (OPTIONAL OFFLINE TESTING)
// ============================================================
void handleSerialInput() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  String lower = line;
  lower.toLowerCase();

  if (lower == "help") {
    Serial.println(F("Serial commands: f, b, l, r, fl, fr, bl, br, s, estop, clear_estop, status"));
    return;
  }
  if (lower == "status") {
    Serial.printf("State=%s Mode=%s EStop=%d WiFi=%d IP=%s RSSI=%ld MQTT=%d\n",
                  currentState.c_str(), driveMode.c_str(), estopActive,
                  WiFi.status() == WL_CONNECTED, WiFi.localIP().toString().c_str(),
                  WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0, mqtt.connected());
    Serial.printf("Pins D8=%u D7=%u D6=%u D5=%u | A0=%d\n",
                  pinState[0], pinState[1], pinState[2], pinState[3], analogRead(A0));
    return;
  }

  // Serial commands default to latch mode so you can easily test motors
  executeMovement(lower, "latch", 0, 0, "serial");
}

// ============================================================
// 10. SETUP & LOOP
// ============================================================
void setup() {
  // Set all 4 motor control pins as OUTPUT and force LOW immediately
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
    pinState[i] = 0;
  }

  Serial.begin(115200);
  delay(100);
  Serial.println();
  Serial.println(F("=========================================="));
  Serial.println(F("  ESP-12E 2WD IoT Rover Firmware v2.0.0"));
  Serial.println(F("=========================================="));
  Serial.printf("Rover ID   : %s\n", ROVER_ID);
  Serial.printf("MQTT Broker: %s:%u\n", MQTT_BROKER, MQTT_PORT);
  Serial.println(F("Type 'help' for Serial test commands."));

  // Build MQTT topic names
  topicBase      = String("iot-rover/") + ROVER_ID;
  topicCmd       = topicBase + "/cmd";
  topicConfig    = topicBase + "/config";
  topicTelemetry = topicBase + "/telemetry";
  topicStatus    = topicBase + "/status";
  topicEvent     = topicBase + "/event";

  Serial.printf("CMD Topic  : %s\n", topicCmd.c_str());
  Serial.printf("TEL Topic  : %s\n", topicTelemetry.c_str());

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(768);
  mqtt.setKeepAlive(15);

  startWiFi();
}

void loop() {
  maintainWiFi();
  maintainMqtt();
  handleSerialInput();

  if (pendingReboot && millis() >= rebootAt) {
    ESP.restart();
  }

  // Stop timed pulse movement when duration expires
  if (pulseActive && (long)(millis() - pulseEndMs) >= 0) {
    pulseActive = false;
    stopAllMotors("stop");
    publishEvent("info", "Timed pulse finished");
    publishTelemetry();
  }

  // Safety auto-stop (dead-man switch) in HOLD mode
  if (!estopActive &&
      driveMode == "hold" &&
      currentState != "stop" &&
      !pulseActive &&
      (millis() - lastCmdTime > failsafeMs)) {
    stopAllMotors("stop");
    publishEvent("warn", "Failsafe auto-stop triggered (hold timeout)");
    publishTelemetry();
  }

  // Periodic live telemetry publish
  if (mqtt.connected() && (millis() - lastTelemetryTime >= telemetryMs)) {
    publishTelemetry();
  }
}
