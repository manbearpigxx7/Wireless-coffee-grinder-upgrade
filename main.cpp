/*
 * Coffee Grinder - Wi-Fi + Bluetooth (BLE) Web Controller Firmware
 * Target MCU : ESP32-C3FH4X (QFN-32, 4MB in-package flash, native USB)
 * Board Rev  : A11 (coffee.kicad_sch)
 *
 * Arduino IDE Settings (if not using PlatformIO):
 *   Board            : ESP32C3 Dev Module
 *   USB CDC On Boot  : Enabled
 *   Flash Mode       : DIO
 *   Flash Size       : 4MB (32Mb)
 *   Partition Scheme : Huge APP (3MB No OTA/1MB SPIFFS)
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ============================================================================
// Rev A11 Hardware Pin Definitions (verified from coffee.kicad_sch)
// ============================================================================
static constexpr int PIN_RELAY_CMD       = 0;   // U1 Pin 4  (GPIO0)  - Active HIGH -> Q1 -> K1 Relay
static constexpr int PIN_START_N         = 1;   // U1 Pin 5  (GPIO1)  - Active LOW  (TP3 START)
static constexpr int PIN_ARM_N           = 3;   // U1 Pin 8  (GPIO3)  - Active LOW  (J4 ARM DPST)
static constexpr int PIN_I2C_SDA         = 4;   // U1 Pin 9  (GPIO4)  - TUSB320LAI SDA (0x47)
static constexpr int PIN_I2C_SCL         = 5;   // U1 Pin 10 (GPIO5)  - TUSB320LAI SCL (0x47)
static constexpr int PIN_USB_CC_INT_N    = 6;   // U1 Pin 12 (GPIO6)  - TUSB320LAI ~INT
static constexpr int PIN_USB_SRC_FAULT_N = 7;   // U1 Pin 13 (GPIO7)  - TPS2553 ~FAULT (Active LOW)
static constexpr int PIN_STATUS_LED      = 10;  // U1 Pin 16 (GPIO10) - Active HIGH (D3 Green LED)

// TUSB320LAI I2C Configuration (ADDR pin = GND -> 7-bit address 0x47)
static constexpr uint8_t TUSB320_ADDR    = 0x47;
static constexpr uint8_t TUSB320_REG_08  = 0x08;
static constexpr uint8_t TUSB320_REG_0A  = 0x0A;

// ============================================================================
// Network & Safety Configuration
// ============================================================================
// Optional: Enter your 2.4 GHz Wi-Fi credentials to join your home network.
// Leave empty ("") to run solely as a standalone hotspot ("CoffeeGrinder").
static const char* WIFI_STA_SSID         = "";
static const char* WIFI_STA_PASS         = "";

static const char* WIFI_AP_SSID          = "CoffeeGrinder";
static const char* WIFI_AP_PASS          = "espresso123";  // min 8 chars
static const char* MDNS_HOSTNAME         = "grinder";      // http://grinder.local

static constexpr uint32_t MIN_GRIND_MS     = 500;          // 0.5 s minimum
static constexpr uint32_t MAX_GRIND_MS     = 60000;        // 60.0 s hard safety cap
static constexpr uint32_t DEFAULT_GRIND_MS = 12000;        // 12.0 s default
static constexpr uint32_t DEBOUNCE_MS      = 40;

// BLE GATT UUIDs (must match ble_webapp.html)
static const char* BLE_DEVICE_NAME       = "CoffeeGrinder";
static const char* BLE_SERVICE_UUID      = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
static const char* BLE_CHAR_CMD_UUID     = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
static const char* BLE_CHAR_STATUS_UUID  = "8b0c8c10-6f4a-4b7e-9c12-4b0e8d3f2a11";

// ============================================================================
// Global State
// ============================================================================
WebServer server(80);
Preferences prefs;

BLECharacteristic* pStatusChar = nullptr;
bool bleClientConnected = false;

bool     grinding       = false;
uint32_t grindStartMs   = 0;
uint32_t grindTargetMs  = 0;
uint32_t savedDefaultMs = DEFAULT_GRIND_MS;

bool     lastArmState   = false;
bool     lastFaultState = false;
bool     lastStartRaw   = HIGH;
bool     startStable    = HIGH;
uint32_t lastDebounceMs = 0;
uint32_t lastBlePushMs  = 0;

// ============================================================================
// Hardware Helpers
// ============================================================================
bool isArmed() {
    return digitalRead(PIN_ARM_N) == LOW;
}

bool isUsbFault() {
    return digitalRead(PIN_USB_SRC_FAULT_N) == LOW;
}

uint32_t remainingGrindMs() {
    if (!grinding) return 0;
    uint32_t elapsed = millis() - grindStartMs;
    return (elapsed >= grindTargetMs) ? 0 : (grindTargetMs - elapsed);
}

void setRelay(bool on) {
    // Hardware safety interlock: NEVER energize relay if ARM switch is open
    if (on && !isArmed()) {
        on = false;
    }
    digitalWrite(PIN_RELAY_CMD, on ? HIGH : LOW);
}

String buildStatusJson() {
    String json = "{";
    json += "\"armed\":" + String(isArmed() ? "true" : "false") + ",";
    json += "\"grinding\":" + String(grinding ? "true" : "false") + ",";
    json += "\"remaining_ms\":" + String(remainingGrindMs()) + ",";
    json += "\"target_ms\":" + String(grinding ? grindTargetMs : savedDefaultMs) + ",";
    json += "\"default_ms\":" + String(savedDefaultMs) + ",";
    json += "\"usb_fault\":" + String(isUsbFault() ? "true" : "false") + ",";
    json += "\"ble_connected\":" + String(bleClientConnected ? "true" : "false");
    json += "}";
    return json;
}

void notifyBleStatus() {
    if (pStatusChar && bleClientConnected) {
        String s = buildStatusJson();
        pStatusChar->setValue(s.c_str());
        pStatusChar->notify();
    }
}

void stopGrind(const char* reason) {
    setRelay(false);
    if (grinding) {
        grinding = false;
        grindTargetMs = 0;
        Serial.printf("[GRINDER] STOP (%s)\n", reason);
        notifyBleStatus();
    }
}

bool startGrind(uint32_t durationMs, const char* source) {
    if (!isArmed()) {
        Serial.printf("[GRINDER] Rejected start from %s: DISARMED\n", source);
        notifyBleStatus();
        return false;
    }
    if (durationMs < MIN_GRIND_MS) durationMs = MIN_GRIND_MS;
    if (durationMs > MAX_GRIND_MS) durationMs = MAX_GRIND_MS;

    grindStartMs  = millis();
    grindTargetMs = durationMs;
    grinding      = true;
    setRelay(true);
    Serial.printf("[GRINDER] START %lu ms (source: %s)\n", (unsigned long)durationMs, source);
    notifyBleStatus();
    return true;
}

void setDefaultDuration(uint32_t durationMs) {
    if (durationMs < MIN_GRIND_MS) durationMs = MIN_GRIND_MS;
    if (durationMs > MAX_GRIND_MS) durationMs = MAX_GRIND_MS;
    savedDefaultMs = durationMs;
    prefs.putUInt("default_ms", savedDefaultMs);
    notifyBleStatus();
}

// ============================================================================
// TUSB320LAI USB-C Port Controller Setup (0x47: 1.5A advertise + Try.SRC)
// ============================================================================
void initTusb320() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);

    // Check presence
    Wire.beginTransmission(TUSB320_ADDR);
    if (Wire.endTransmission() != 0) {
        Serial.println("[USB-C] TUSB320LAI not responding at 0x47");
        return;
    }

    // Reg 0x08: Bits[7:6] CURRENT_MODE_ADVERTISE = 01 (Medium / 1.5A)
    uint8_t reg08 = 0;
    Wire.beginTransmission(TUSB320_ADDR);
    Wire.write(TUSB320_REG_08);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(TUSB320_ADDR, (uint8_t)1) == 1) {
        reg08 = Wire.read();
    }
    reg08 = (reg08 & 0x3F) | 0x40;
    Wire.beginTransmission(TUSB320_ADDR);
    Wire.write(TUSB320_REG_08);
    Wire.write(reg08);
    Wire.endTransmission();

    // Reg 0x0A: Bits[2:1] SOURCE_PREF = 11 (Try.SRC); keep MODE_SELECT = 00 (PORT pin DRP)
    uint8_t reg0A = 0;
    Wire.beginTransmission(TUSB320_ADDR);
    Wire.write(TUSB320_REG_0A);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(TUSB320_ADDR, (uint8_t)1) == 1) {
        reg0A = Wire.read();
    }
    reg0A = (reg0A & ~0x06) | 0x06;
    Wire.beginTransmission(TUSB320_ADDR);
    Wire.write(TUSB320_REG_0A);
    Wire.write(reg0A);
    Wire.endTransmission();

    Serial.printf("[USB-C] TUSB320LAI configured: reg08=0x%02X (1.5A), reg0A=0x%02X (Try.SRC)\n", reg08, reg0A);
}

// ============================================================================
// BLE GATT Server Callbacks
// ============================================================================
class GrinderServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) override {
        bleClientConnected = true;
        Serial.println("[BLE] Client connected");
    }
    void onDisconnect(BLEServer* pServer) override {
        bleClientConnected = false;
        Serial.println("[BLE] Client disconnected - restarting advertising");
        BLEDevice::startAdvertising();
    }
};

class GrinderCmdCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* pChar) override {
        String cmd = String(pChar->getValue().c_str());
        cmd.trim();
        cmd.toUpperCase();
        Serial.printf("[BLE] Command: %s\n", cmd.c_str());

        if (cmd == "STOP") {
            stopGrind("BLE");
        } else if (cmd == "STATUS") {
            notifyBleStatus();
        } else if (cmd == "GRIND") {
            startGrind(savedDefaultMs, "BLE");
        } else if (cmd.startsWith("GRIND:")) {
            uint32_t ms = (uint32_t)cmd.substring(6).toInt();
            if (ms > 0) startGrind(ms, "BLE");
        } else if (cmd.startsWith("DEFAULT:")) {
            uint32_t ms = (uint32_t)cmd.substring(8).toInt();
            if (ms > 0) setDefaultDuration(ms);
        }
    }
};

void initBle() {
    BLEDevice::init(BLE_DEVICE_NAME);
    BLEServer* pServer = BLEDevice::createServer();
    pServer->setCallbacks(new GrinderServerCallbacks());

    BLEService* pService = pServer->createService(BLE_SERVICE_UUID);

    BLECharacteristic* pCmdChar = pService->createCharacteristic(
        BLE_CHAR_CMD_UUID,
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
    );
    pCmdChar->setCallbacks(new GrinderCmdCallbacks());

    pStatusChar = pService->createCharacteristic(
        BLE_CHAR_STATUS_UUID,
        BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
    );
    pStatusChar->addDescriptor(new BLE2902());
    pStatusChar->setValue(buildStatusJson().c_str());

    pService->start();

    BLEAdvertising* pAdv = BLEDevice::getAdvertising();
    pAdv->addServiceUUID(BLE_SERVICE_UUID);
    pAdv->setScanResponse(true);
    pAdv->setMinPreferred(0x06);
    BLEDevice::startAdvertising();

    Serial.println("[BLE] Advertising as 'CoffeeGrinder'");
}

// ============================================================================
// Embedded Wi-Fi WebApp (served at http://192.168.4.1 and http://grinder.local)
// ============================================================================
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Coffee Grinder Controller</title>
<style>
  :root { --bg:#12100e; --card:#1e1a17; --accent:#d98a4e; --danger:#e05252; --ok:#4caf7d; --txt:#f4efe9; --muted:#9e948a; }
  * { box-sizing:border-box; font-family:system-ui,-apple-system,sans-serif; }
  body { margin:0; min-height:100vh; display:flex; align-items:center; justify-content:center; background:var(--bg); color:var(--txt); padding:16px; }
  .card { width:100%; max-width:400px; background:var(--card); border-radius:20px; padding:24px; box-shadow:0 16px 40px rgba(0,0,0,.45); }
  h1 { margin:0 0 6px; font-size:1.4rem; }
  .sub { color:var(--muted); font-size:.85rem; margin-bottom:18px; }
  .badges { display:flex; gap:8px; flex-wrap:wrap; margin-bottom:20px; }
  .badge { padding:6px 12px; border-radius:999px; font-size:.8rem; font-weight:600; background:#2b2520; }
  .badge.ok { background:rgba(76,175,125,.18); color:var(--ok); }
  .badge.warn { background:rgba(224,82,82,.2); color:var(--danger); }
  .badge.run { background:rgba(217,138,78,.22); color:var(--accent); }
  .timer { text-align:center; font-size:3rem; font-weight:700; font-variant-numeric:tabular-nums; margin:10px 0 18px; }
  input[type=range] { width:100%; accent-color:var(--accent); }
  .presets { display:grid; grid-template-columns:repeat(3,1fr); gap:8px; margin:14px 0 20px; }
  button { border:0; border-radius:12px; padding:12px; font-size:.95rem; font-weight:600; cursor:pointer; color:var(--txt); background:#2d2722; }
  button:active { transform:scale(.98); }
  .btn-start { width:100%; padding:16px; font-size:1.1rem; background:var(--accent); color:#1a120b; margin-bottom:10px; }
  .btn-start:disabled { opacity:.35; cursor:not-allowed; }
  .btn-stop { width:100%; padding:16px; font-size:1.1rem; background:var(--danger); }
</style>
</head>
<body>
<div class="card">
  <h1>Coffee Grinder</h1>
  <div class="sub">ESP32-C3 Wi-Fi Web Controller</div>
  <div class="badges">
    <span id="bArm" class="badge">Checking...</span>
    <span id="bState" class="badge">Idle</span>
    <span id="bFault" class="badge" style="display:none">USB Fault</span>
  </div>
  <div class="timer" id="timer">12.0 s</div>
  <input id="slider" type="range" min="1" max="45" step="0.5" value="12" oninput="onSlide(this.value)">
  <div class="presets">
    <button onclick="setSec(6)">Single 6s</button>
    <button onclick="setSec(12)">Double 12s</button>
    <button onclick="setSec(18)">Pour 18s</button>
  </div>
  <button id="btnStart" class="btn-start" onclick="startGrind()">START GRIND</button>
  <button id="btnStop" class="btn-stop" onclick="stopGrind()">EMERGENCY STOP</button>
</div>
<script>
let selectedSec = 12.0;
let isGrinding = false;

function onSlide(v) {
  selectedSec = parseFloat(v);
  if (!isGrinding) document.getElementById('timer').textContent = selectedSec.toFixed(1) + ' s';
}
function setSec(s) {
  document.getElementById('slider').value = s;
  onSlide(s);
}
async function startGrind() {
  const ms = Math.round(selectedSec * 1000);
  await fetch('/api/grind?ms=' + ms, { method: 'POST' });
  poll();
}
async function stopGrind() {
  await fetch('/api/stop', { method: 'POST' });
  poll();
}
async function poll() {
  try {
    const r = await fetch('/api/status');
    const d = await r.json();
    isGrinding = d.grinding;
    const bArm = document.getElementById('bArm');
    bArm.textContent = d.armed ? 'ARMED' : 'DISARMED (Flip Switch)';
    bArm.className = 'badge ' + (d.armed ? 'ok' : 'warn');

    const bState = document.getElementById('bState');
    bState.textContent = d.grinding ? 'GRINDING' : 'IDLE';
    bState.className = 'badge ' + (d.grinding ? 'run' : '');

    document.getElementById('bFault').style.display = d.usb_fault ? 'inline-block' : 'none';
    document.getElementById('bFault').className = 'badge warn';

    document.getElementById('btnStart').disabled = !d.armed || d.grinding;
    if (d.grinding) {
      document.getElementById('timer').textContent = (d.remaining_ms / 1000).toFixed(1) + ' s';
    } else {
      document.getElementById('timer').textContent = selectedSec.toFixed(1) + ' s';
    }
  } catch (e) {}
}
setInterval(poll, 250);
poll();
</script>
</body>
</html>
)rawliteral";

// ============================================================================
// HTTP Routes (with CORS enabled so standalone webapp.html can also call it)
// ============================================================================
void sendCorsHeaders() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
    server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

void initWifiAndWeb() {
    bool useSta = (strlen(WIFI_STA_SSID) > 0);
    WiFi.mode(useSta ? WIFI_AP_STA : WIFI_AP);

    // Always expose fallback AP so you can connect anywhere
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
    Serial.printf("[WiFi] AP '%s' IP: %s\n", WIFI_AP_SSID, WiFi.softAPIP().toString().c_str());

    if (useSta) {
        WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASS);
        Serial.printf("[WiFi] Connecting to '%s'", WIFI_STA_SSID);
        uint32_t t0 = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) {
            delay(250);
            Serial.print(".");
        }
        Serial.println();
        if (WiFi.status() == WL_CONNECTED) {
            Serial.printf("[WiFi] Connected! STA IP: %s\n", WiFi.localIP().toString().c_str());
        } else {
            Serial.println("[WiFi] STA timeout - AP mode remains active.");
        }
    }

    if (MDNS.begin(MDNS_HOSTNAME)) {
        MDNS.addService("http", "tcp", 80);
        Serial.printf("[WiFi] mDNS ready: http://%s.local\n", MDNS_HOSTNAME);
    }

    server.on("/", HTTP_GET, []() {
        server.send_P(200, "text/html", INDEX_HTML);
    });

    server.on("/api/status", HTTP_OPTIONS, []() { sendCorsHeaders(); server.send(204); });
    server.on("/api/status", HTTP_GET, []() {
        sendCorsHeaders();
        server.send(200, "application/json", buildStatusJson());
    });

    server.on("/api/grind", HTTP_OPTIONS, []() { sendCorsHeaders(); server.send(204); });
    server.on("/api/grind", HTTP_POST, []() {
        sendCorsHeaders();
        uint32_t ms = server.hasArg("ms") ? (uint32_t)server.arg("ms").toInt() : savedDefaultMs;
        if (startGrind(ms, "WiFi")) {
            server.send(200, "application/json", buildStatusJson());
        } else {
            server.send(409, "application/json", "{\"error\":\"disarmed\"}");
        }
    });

    server.on("/api/stop", HTTP_OPTIONS, []() { sendCorsHeaders(); server.send(204); });
    server.on("/api/stop", HTTP_POST, []() {
        sendCorsHeaders();
        stopGrind("WiFi");
        server.send(200, "application/json", buildStatusJson());
    });

    server.begin();
    Serial.println("[HTTP] Web server started on port 80");
}

// ============================================================================
// Setup & Main Loop
// ============================================================================
void setup() {
    // 1. Force relay OFF immediately before anything else
    pinMode(PIN_RELAY_CMD, OUTPUT);
    digitalWrite(PIN_RELAY_CMD, LOW);

    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    pinMode(PIN_START_N, INPUT);
    pinMode(PIN_ARM_N, INPUT);
    pinMode(PIN_USB_CC_INT_N, INPUT);
    pinMode(PIN_USB_SRC_FAULT_N, INPUT);

    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== Coffee Grinder Controller (Rev A11) ===");

    prefs.begin("grinder", false);
    savedDefaultMs = prefs.getUInt("default_ms", DEFAULT_GRIND_MS);

    initTusb320();
    initWifiAndWeb();
    initBle();

    lastArmState   = isArmed();
    lastFaultState = isUsbFault();
}

void loop() {
    uint32_t now = millis();

    // 1. Hardware safety check: abort immediately if ARM switch opens
    bool armedNow = isArmed();
    if (grinding && !armedNow) {
        stopGrind("ARM switch opened");
    }

    // 2. Check grind timer expiration
    if (grinding && (now - grindStartMs >= grindTargetMs)) {
        stopGrind("Timer complete");
    }

    // 3. Debounce physical START button (TP3) - toggles grind start/stop
    bool startRaw = digitalRead(PIN_START_N);
    if (startRaw != lastStartRaw) {
        lastDebounceMs = now;
        lastStartRaw = startRaw;
    }
    if ((now - lastDebounceMs) >= DEBOUNCE_MS && startRaw != startStable) {
        startStable = startRaw;
        if (startStable == LOW) {
            if (grinding) {
                stopGrind("Physical START button");
            } else {
                startGrind(savedDefaultMs, "Physical START button");
            }
        }
    }

    // 4. Push BLE status notifications on state change or every 250ms while grinding
    bool faultNow = isUsbFault();
    if (armedNow != lastArmState || faultNow != lastFaultState) {
        lastArmState = armedNow;
        lastFaultState = faultNow;
        notifyBleStatus();
    } else if (grinding && (now - lastBlePushMs >= 250)) {
        lastBlePushMs = now;
        notifyBleStatus();
    }

    // 5. Status LED (D3): fast blink when grinding, solid when armed, slow pulse when disarmed
    if (grinding) {
        digitalWrite(PIN_STATUS_LED, ((now / 120) % 2) == 0 ? HIGH : LOW);
    } else if (armedNow) {
        digitalWrite(PIN_STATUS_LED, HIGH);
    } else {
        digitalWrite(PIN_STATUS_LED, ((now % 2000) < 150) ? HIGH : LOW);
    }

    // 6. Serve Wi-Fi HTTP requests
    server.handleClient();
}
