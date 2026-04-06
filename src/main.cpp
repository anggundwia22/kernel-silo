#include <LittleFS.h>
#include <Arduino.h>
#include <DHT.h>
#include <RTClib.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <time.h>

// ============================================================
//  KONFIGURASI
// ============================================================
const char* WIFI_SSID     = "SRS";
const char* WIFI_PASSWORD = "SRS@2023";
const int   WIFI_TIMEOUT  = 15;
const char* NTP_SERVER    = "id.pool.ntp.org";
const char* NTP_SERVER2   = "time.google.com";
const char* NTP_SERVER3   = "time.cloudflare.com";
const long  GMT_OFFSET    = 25200;
const int   DAYLIGHT_OFF  = 0;

// --- DHT21 ---
#define DHT_PIN_1   4
#define DHT_PIN_2   15
#define DHT_TYPE    DHT21
DHT dht1(DHT_PIN_1, DHT_TYPE);
DHT dht2(DHT_PIN_2, DHT_TYPE);

// --- RTC ---
RTC_DS3231 rtc;

// --- Relay (pasangan +/- per arah aktuator) ---
#define RELAY_OPEN_PLUS_PIN     27
#define RELAY_OPEN_MINUS_PIN    26
#define RELAY_CLOSE_PLUS_PIN    25
#define RELAY_CLOSE_MINUS_PIN   33
#define RELAY_ACTIVE_LOW        true

#define LED_OPEN_PIN  32

/** Stroke mekanik linear (batas atas aman untuk Y_max di UI) */
#define ACT_STROKE_PHYSICAL_CM  50.0f

// --- Preferences (NVS) ---
Preferences prefs;

// --- Log LittleFS ---
#define LOG_FILE          "/silo_log.json"
#define LOG_INTERVAL_MS   3600000UL  // 1 jam
unsigned long lastLogTime = 0;
bool littleFsReady = false;
bool firstLogDone = false;

// --- Web Server ---
WebServer server(80);

// --- Kalibrasi ---
float TEMP1_OFFSET = 0.0;
float HUM1_OFFSET  = 0.0;
float TEMP2_OFFSET = 0.0;
float HUM2_OFFSET  = 0.0;

// --- Data sensor global ---
float g_temp1 = 0, g_hum1 = 0;
float g_temp2 = 0, g_hum2 = 0;
float g_raw_temp1 = 0, g_raw_hum1 = 0;
float g_raw_temp2 = 0, g_raw_hum2 = 0;
String g_timestamp = "-";

// --- Status relay / aktuator ---
bool   g_valve_open   = false;
String g_valve_status = "0.0 cm";

// --- Setting aktuator linear (RH → posisi cm), disimpan NVS namespace "act" ---
float ACT_H_MIN        = 0.0f;
float ACT_H_MAX        = 10.0f;
float ACT_Y_MIN        = 0.0f;
float ACT_Y_MAX        = 30.0f;
float ACT_SPEED_CM_S   = 1.5f;
float ACT_MAX_DUR_S    = 20.0f;
/** Kalibrasi kontrol manual: stroke penuh (cm) dan waktu untuk stroke itu (s) → kecepatan = cm/s */
float MANUAL_REF_STROKE_CM   = 30.0f;
float MANUAL_REF_DURATION_S  = 17.4f;
float g_y_current      = 0.0f;
float g_y_target       = 0.0f;

// --- Mesin status gerak relay (non-blocking) ---
enum : uint8_t { ACT_ST_IDLE = 0, ACT_ST_SETTLE, ACT_ST_MOVE };
static uint8_t  g_actState     = ACT_ST_IDLE;
static unsigned long g_actPhaseEnd = 0;
static unsigned long g_actMoveMs   = 0;
static int8_t   g_actDir       = 0;
static float    g_actPendingY  = 0.0f;

// --- Interval relay ---
unsigned long RELAY_CHECK_MS  = 300000UL;
unsigned long lastRelayCheck  = 0;

// --- WiFi ---
bool wifiConnected = false;
unsigned long lastWifiCheck = 0;
#define WIFI_CHECK_INTERVAL 5000UL  // cek setiap 1 menit

// ============================================================
//  PREFERENCES — Simpan & Baca Kalibrasi ke NVS
// ============================================================
void loadCalibration() {
    prefs.begin("calib", true); // read-only
    TEMP1_OFFSET = prefs.getFloat("t1off", 0.0f);
    HUM1_OFFSET  = prefs.getFloat("h1off", 0.0f);
    TEMP2_OFFSET = prefs.getFloat("t2off", 0.0f);
    HUM2_OFFSET  = prefs.getFloat("h2off", 0.0f);
    prefs.end();

    Serial.printf("[NVS] Kalibrasi dimuat → T1:%.1f H1:%.1f T2:%.1f H2:%.1f\n",
                  TEMP1_OFFSET, HUM1_OFFSET, TEMP2_OFFSET, HUM2_OFFSET);
}

bool saveCalibrationToNVS() {
    prefs.begin("calib", false); // read-write
    prefs.putFloat("t1off", TEMP1_OFFSET);
    prefs.putFloat("h1off", HUM1_OFFSET);
    prefs.putFloat("t2off", TEMP2_OFFSET);
    prefs.putFloat("h2off", HUM2_OFFSET);
    prefs.end();

    Serial.printf("[NVS] Kalibrasi disimpan → T1:%.1f H1:%.1f T2:%.1f H2:%.1f\n",
                  TEMP1_OFFSET, HUM1_OFFSET, TEMP2_OFFSET, HUM2_OFFSET);
    return true;
}

void loadActuatorFromNVS() {
    prefs.begin("act", true);
    ACT_H_MIN      = prefs.getFloat("h_min", 0.0f);
    ACT_H_MAX      = prefs.getFloat("h_max", 10.0f);
    ACT_Y_MIN      = prefs.getFloat("y_min", 0.0f);
    ACT_Y_MAX      = prefs.getFloat("y_max", 30.0f);
    ACT_SPEED_CM_S = prefs.getFloat("spd", 1.5f);
    ACT_MAX_DUR_S  = prefs.getFloat("dur", 20.0f);
    MANUAL_REF_STROKE_CM  = prefs.getFloat("man_cm", 30.0f);
    MANUAL_REF_DURATION_S = prefs.getFloat("man_s", 17.4f);
    g_y_current    = prefs.getFloat("y_cur", 0.0f);
    prefs.end();

    if (ACT_H_MAX <= ACT_H_MIN) ACT_H_MAX = ACT_H_MIN + 0.1f;
    if (ACT_Y_MAX < ACT_Y_MIN) {
        float t = ACT_Y_MIN;
        ACT_Y_MIN = ACT_Y_MAX;
        ACT_Y_MAX = t;
    }
    if (ACT_Y_MAX > ACT_STROKE_PHYSICAL_CM) ACT_Y_MAX = ACT_STROKE_PHYSICAL_CM;
    if (ACT_SPEED_CM_S < 0.05f) ACT_SPEED_CM_S = 0.05f;
    if (ACT_MAX_DUR_S < 0.5f) ACT_MAX_DUR_S = 0.5f;
    if (MANUAL_REF_STROKE_CM < 0.5f) MANUAL_REF_STROKE_CM = 0.5f;
    if (MANUAL_REF_STROKE_CM > ACT_STROKE_PHYSICAL_CM)
        MANUAL_REF_STROKE_CM = ACT_STROKE_PHYSICAL_CM;
    if (MANUAL_REF_DURATION_S < 0.2f) MANUAL_REF_DURATION_S = 0.2f;
    if (MANUAL_REF_DURATION_S > 600.f) MANUAL_REF_DURATION_S = 600.f;
    if (g_y_current < ACT_Y_MIN) g_y_current = ACT_Y_MIN;
    if (g_y_current > ACT_Y_MAX) g_y_current = ACT_Y_MAX;
    g_y_target = g_y_current;
}

bool saveActuatorSettingsToNVS() {
    prefs.begin("act", false);
    prefs.putFloat("h_min", ACT_H_MIN);
    prefs.putFloat("h_max", ACT_H_MAX);
    prefs.putFloat("y_min", ACT_Y_MIN);
    prefs.putFloat("y_max", ACT_Y_MAX);
    prefs.putFloat("spd", ACT_SPEED_CM_S);
    prefs.putFloat("dur", ACT_MAX_DUR_S);
    prefs.putFloat("man_cm", MANUAL_REF_STROKE_CM);
    prefs.putFloat("man_s", MANUAL_REF_DURATION_S);
    prefs.end();
    Serial.printf("[NVS] Setting aktuator disimpan H:%.2f–%.2f Y:%.1f–%.1f v=%.2fcm/s maxT=%.1fs\n",
                  ACT_H_MIN, ACT_H_MAX, ACT_Y_MIN, ACT_Y_MAX, ACT_SPEED_CM_S, ACT_MAX_DUR_S);
    return true;
}

void saveActuatorPositionToNVS() {
    prefs.begin("act", false);
    prefs.putFloat("y_cur", g_y_current);
    prefs.end();
}

// ============================================================
//  RELAY
// ============================================================

void clearLog();
int countLogEntries();
float manualOpenCloseSpeedCmS();
bool openValve(float cmRequested);
bool closeValve(float cmRequested);
void updateActuatorFromHumidity();

void relayOn(uint8_t pin) {
    digitalWrite(pin, RELAY_ACTIVE_LOW ? LOW : HIGH);
}

void relayOff(uint8_t pin) {
    digitalWrite(pin, RELAY_ACTIVE_LOW ? HIGH : LOW);
}

/** Semua koil relay valve off (aman saat boot / antar siklus). */
void valveRelaysIdle() {
    relayOff(RELAY_OPEN_PLUS_PIN);
    relayOff(RELAY_OPEN_MINUS_PIN);
    relayOff(RELAY_CLOSE_PLUS_PIN);
    relayOff(RELAY_CLOSE_MINUS_PIN);
}

void updateValveStatusFromPosition() {
    char buf[24];
    snprintf(buf, sizeof(buf), "%.1f cm", g_y_current);
    g_valve_status = String(buf);
    g_valve_open   = (g_y_current > ACT_Y_MIN + 0.05f);
    digitalWrite(LED_OPEN_PIN, (g_y_current > 0.05f) ? LOW : HIGH);
}

bool actuatorIsBusy() {
    return g_actState != ACT_ST_IDLE;
}

void actuatorService() {
    if (g_actState == ACT_ST_IDLE) return;
    unsigned long now = millis();
    if (now < g_actPhaseEnd) return;

    if (g_actState == ACT_ST_SETTLE) {
        if (g_actDir > 0) {
            relayOn(RELAY_OPEN_PLUS_PIN);
            relayOn(RELAY_OPEN_MINUS_PIN);
        } else if (g_actDir < 0) {
            relayOn(RELAY_CLOSE_PLUS_PIN);
            relayOn(RELAY_CLOSE_MINUS_PIN);
        }
        g_actPhaseEnd = now + g_actMoveMs;
        g_actState    = ACT_ST_MOVE;
        return;
    }
    if (g_actState == ACT_ST_MOVE) {
        valveRelaysIdle();
        g_y_current = g_actPendingY;
        if (g_y_current < ACT_Y_MIN) g_y_current = ACT_Y_MIN;
        if (g_y_current > ACT_Y_MAX) g_y_current = ACT_Y_MAX;
        saveActuatorPositionToNVS();
        updateValveStatusFromPosition();
        g_actState = ACT_ST_IDLE;
        Serial.printf("[ACT] Posisi → %.2f cm (target UI %.2f)\n",
                      g_y_current, g_y_target);
    }
}

bool startActuatorMove(int8_t dir, unsigned long durationMs, float newY) {
    if (g_actState != ACT_ST_IDLE) return false;
    if (durationMs < 50) durationMs = 50;
    g_actDir       = dir;
    g_actMoveMs    = durationMs;
    g_actPendingY  = newY;
    valveRelaysIdle();
    g_actState     = ACT_ST_SETTLE;
    g_actPhaseEnd  = millis() + 500;
    return true;
}

bool writeLog(String event);

float manualOpenCloseSpeedCmS() {
    if (MANUAL_REF_DURATION_S < 0.05f) return 1.0f;
    return MANUAL_REF_STROKE_CM / MANUAL_REF_DURATION_S;
}

bool openValve(float cmRequested) {
    float maxSpan = ACT_Y_MAX - g_y_current;
    if (maxSpan <= 0.01f) return false;
    float cm = (cmRequested > 0.01f) ? fminf(cmRequested, maxSpan)
                                     : fminf(MANUAL_REF_STROKE_CM, maxSpan);
    float spd = manualOpenCloseSpeedCmS();
    if (spd < 0.01f) spd = 0.01f;
    unsigned long ms = (unsigned long)(cm / spd * 1000.f + 0.5f);
    if (ms < 80) ms = 80;
    if (!startActuatorMove(1, ms, g_y_current + cm)) return false;
    Serial.printf("[ACT] Manual BUKA %.2f cm → %lu ms (%.3f cm/s)\n", cm, ms, spd);
    if (littleFsReady) writeLog("VALVE_OPEN");
    return true;
}

bool closeValve(float cmRequested) {
    float maxSpan = g_y_current - ACT_Y_MIN;
    if (maxSpan <= 0.01f) return false;
    float cm = (cmRequested > 0.01f) ? fminf(cmRequested, maxSpan)
                                     : fminf(MANUAL_REF_STROKE_CM, maxSpan);
    float spd = manualOpenCloseSpeedCmS();
    if (spd < 0.01f) spd = 0.01f;
    unsigned long ms = (unsigned long)(cm / spd * 1000.f + 0.5f);
    if (ms < 80) ms = 80;
    if (!startActuatorMove(-1, ms, g_y_current - cm)) return false;
    Serial.printf("[ACT] Manual TUTUP %.2f cm → %lu ms (%.3f cm/s)\n", cm, ms, spd);
    if (littleFsReady) writeLog("VALVE_CLOSE");
    return true;
}

void updateActuatorFromHumidity() {
    float H = g_hum1;
    if (isnan(H)) {
        Serial.println("[ACT] RH tidak valid, lewati");
        return;
    }
    if (actuatorIsBusy()) return;

    float hMin = ACT_H_MIN, hMax = ACT_H_MAX;
    float yMin = ACT_Y_MIN, yMax = ACT_Y_MAX;
    if (hMax <= hMin) {
        Serial.println("[ACT] H_min >= H_max, lewati");
        return;
    }

    float Y_target;
    if (H <= hMin)
        Y_target = yMin;
    else if (H >= hMax)
        Y_target = yMax;
    else
        Y_target = yMin + (yMax - yMin) * (H - hMin) / (hMax - hMin);

    g_y_target = Y_target;

    float delta = Y_target - g_y_current;
    const float eps_cm = 0.15f;
    if (fabsf(delta) < eps_cm) {
        Serial.printf("[ACT] RH=%.2f%% → target %.2f cm (sudah ±%.2f cm)\n",
                      H, Y_target, eps_cm);
        return;
    }

    float maxStep = ACT_MAX_DUR_S * ACT_SPEED_CM_S;
    float step    = (delta > 0) ? fminf(delta, maxStep) : fmaxf(delta, -maxStep);
    float newY    = g_y_current + step;
    if (newY < yMin) newY = yMin;
    if (newY > yMax) newY = yMax;
    step          = newY - g_y_current;
    if (fabsf(step) < eps_cm) return;

    unsigned long moveMs =
        (unsigned long)((fabsf(step) / ACT_SPEED_CM_S) * 1000.f + 0.5f);
    if (moveMs < 80) moveMs = 80;

    int8_t dir = (step > 0) ? 1 : -1;
    Serial.printf("[ACT] RH=%.2f%% → Y*=%.2f cm  Δ=%.2f cm  jog %lu ms (%s)\n",
                  H, Y_target, step, moveMs, dir > 0 ? "buka" : "tutup");

    if (!startActuatorMove(dir, moveMs, newY))
        Serial.println("[ACT] Gerak ditolak (masih sibuk)");
}

// ============================================================
//  HELPER
// ============================================================
float applyCalibration(float value, float offset) {
    if (isnan(value)) return value;
    return value + offset;
}

String getTimestamp() {
    DateTime now = rtc.now();
    char buf[20];
    snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d",
             now.year(), now.month(), now.day(),
             now.hour(), now.minute(), now.second());
    return String(buf);
}

bool connectWiFi() {
    Serial.printf("[WiFi] Connecting to %s", WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    for (int i = 0; i < WIFI_TIMEOUT * 2; i++) {
        if (WiFi.status() == WL_CONNECTED) {
            Serial.println();
            Serial.printf("[WiFi] Connected! IP: http://%s\n",
                          WiFi.localIP().toString().c_str());
            return true;
        }
        delay(500);
        Serial.print(".");
    }
    Serial.println("\n[WiFi] Timeout!");
    return false;
}

bool syncNTP() {
    configTime(GMT_OFFSET, DAYLIGHT_OFF, NTP_SERVER, NTP_SERVER2, NTP_SERVER3);
    struct tm timeinfo;
    if (!getLocalTime(&timeinfo, 10000)) {
        Serial.println("[NTP] Gagal sync! Pakai waktu RTC.");
        return false;
    }
    rtc.adjust(DateTime(
        timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
        timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec
    ));
    Serial.printf("[NTP] Sync OK: %04d-%02d-%02d %02d:%02d:%02d\n",
                  timeinfo.tm_year+1900, timeinfo.tm_mon+1, timeinfo.tm_mday,
                  timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
    return true;
}

// ============================================================
//  HTML PAGE
// ============================================================
const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Kernel Silo Monitor</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body { font-family: Arial, sans-serif; background: #1a1a2e; color: #eee; padding: 16px; }
    h1 { text-align: center; color: #e94560; margin-bottom: 4px; font-size: 20px; }
    .subtitle { text-align: center; color: #aaa; font-size: 12px; margin-bottom: 16px; }
    .card { background: #16213e; border-radius: 12px; padding: 16px; margin-bottom: 12px; }
    .card h2 { color: #0f3460; background: #e94560; padding: 6px 12px;
               border-radius: 8px; font-size: 14px; margin-bottom: 12px; }
    .row { display: flex; justify-content: space-between; margin-bottom: 8px; }
    .label { color: #aaa; font-size: 13px; }
    .value { font-weight: bold; color: #fff; font-size: 13px; }
    .value.ok { color: #4ecca3; }
    .value.warn { color: #f5a623; }
    .divider { border: none; border-top: 1px solid #0f3460; margin: 8px 0; }
    .form-group { margin-bottom: 10px; }
    .form-group label { display: block; color: #aaa; font-size: 12px; margin-bottom: 4px; }
    .form-group input { width: 100%; padding: 8px; border-radius: 6px;
                        border: 1px solid #0f3460; background: #0f3460;
                        color: #fff; font-size: 14px; text-align: center; }
    .btn { width: 100%; padding: 12px; background: #e94560; color: white;
           border: none; border-radius: 8px; font-size: 15px;
           cursor: pointer; margin-top: 4px; }
    .btn:active { background: #c73652; }
    /* Sama gaya ukuran/warna seperti .btn, untuk ketik angka (bukan type=number → hindari scroll mouse mengubah nilai) */
    .interval-input {
      width: 100%; padding: 12px; background: #e94560; color: white;
      border: none; border-radius: 8px; font-size: 15px;
      cursor: text; margin-top: 4px; text-align: center;
      box-sizing: border-box;
    }
    .interval-input::placeholder { color: rgba(255,255,255,0.65); }
    .interval-input:focus { outline: 2px solid #fff; outline-offset: 2px; }
    .alert { padding: 10px; border-radius: 8px; text-align: center;
             font-size: 13px; margin-top: 8px; display: none; }
    .alert.success { background: #1a472a; color: #4ecca3; display: block; }
    .alert.error   { background: #4a1a1a; color: #e94560; display: block; }
    .timestamp { text-align: center; color: #555; font-size: 11px; margin-top: 8px; }
    .loading-overlay { display: none; position: fixed; top: 0; left: 0;
      width: 100%; height: 100%; background: rgba(0,0,0,0.6);
      z-index: 999; justify-content: center; align-items: center; flex-direction: column; }
    .loading-overlay.active { display: flex; }
    .spinner { width: 48px; height: 48px; border: 5px solid #0f3460;
      border-top: 5px solid #e94560; border-radius: 50%;
      animation: spin 0.8s linear infinite; }
    .loading-text { color: #fff; margin-top: 12px; font-size: 14px; }
    @keyframes spin { to { transform: rotate(360deg); } }
  </style>
</head>
<body>

  <!-- Loading Overlay -->
  <div class="loading-overlay" id="loading">
    <div class="spinner"></div>
    <p class="loading-text" id="loading_text">Memproses...</p>
  </div>

  <h1>🌾 Kernel Silo Monitor</h1>
  <p class="subtitle">Palm Kernel Moisture Control System</p>

  <!-- Warning WiFi Terputus -->
  <div class="card" id="wifi_card" style="display:none; background:#4a1a1a;">
    <div style="text-align:center; color:#e94560; font-size:13px;">
      ⚠️ Koneksi ke ESP32 terputus! Halaman tidak terupdate.
    </div>
  </div>

  <!-- Card Sensor 1 -->
  <div class="card">
    <h2>📡 Sensor 1 — Utama (GPIO 4)</h2>
    <div class="row">
      <span class="label">Suhu</span>
      <span class="value ok" id="temp1_cal">-</span>
    </div>
    <div class="row">
      <span class="label">Kelembaban</span>
      <span class="value ok" id="hum1_cal">-</span>
    </div>
  </div>

  <!-- Card Sensor 2 -->
  <div class="card">
    <h2>📡 Sensor 2 — Info (GPIO 15)</h2>
    <div class="row">
      <span class="label">Suhu</span>
      <span class="value ok" id="temp2_cal">-</span>
    </div>
    <div class="row">
      <span class="label">Kelembaban</span>
      <span class="value ok" id="hum2_cal">-</span>
    </div>
  </div>

  <!-- Card Valve / aktuator -->
  <div class="card">
    <h2>🔧 Aktuator linear</h2>
    <p style="color:#aaa; font-size:11px; margin-bottom:10px;">
      Stroke mekanik hingga <b id="act_stroke_lbl">50</b> cm. Posisi estimasi dari waktu × <span id="act_speed_lbl">1.5</span> cm/s.
    </p>
    <div class="row">
      <span class="label">Posisi (estimasi)</span>
      <span class="value ok" id="valve_status">-</span>
    </div>
    <div class="row">
      <span class="label">Target posisi (dari RH)</span>
      <span class="value" id="act_y_tgt_disp">-</span>
    </div>
    <div class="row">
      <span class="label">Kelembaban Sensor 1</span>
      <span class="value" id="avg_hum">-</span>
    </div>
    <div class="row">
      <span class="label">Peta RH → stem</span>
      <span class="value" style="color:#aaa; font-size:12px; text-align:right; max-width:58%;" id="act_map_hint">-</span>
    </div>
    <div class="row" id="act_busy_row" style="display:none;">
      <span class="label">Gerak</span>
      <span class="value warn">⏳ Relay aktif…</span>
    </div>
    <hr class="divider">

    <!-- Kontrol Manual -->
    <b style="color:#e94560; font-size:13px;">🖐 Kontrol Manual</b>
    <p style="color:#aaa; font-size:11px; margin:4px 0 6px 0;">
      Override otomatis — durasi relay = panjang gerak ÷ kecepatan kalibrasi (lihat kartu setting di bawah).
    </p>
    <div class="row" style="margin-bottom:6px;">
      <span class="label">Kalibrasi manual</span>
      <span class="value" style="color:#aaa; font-size:11px; text-align:right; max-width:62%;" id="man_cal_hint">-</span>
    </div>
    <div class="form-group" style="margin-bottom:8px;">
      <label>Panjang gerak (cm)</label>
      <input type="text" inputmode="decimal" id="manual_move_cm" autocomplete="off" class="interval-input" style="font-size:14px;"
        placeholder="contoh: 15"
        oninput="updateManualMoveHint()" onfocus="manualMoveEditing=true" onblur="manualMoveEditing=false">
      <p style="color:#888; font-size:11px; margin-top:6px;">
        Perkiraan waktu relay: <b id="manual_move_hint">-</b> (dibatasi sisa stroke ke <span id="act_y_max_hint">30</span> cm)
      </p>
    </div>
    <div style="display:flex; gap:8px; margin-bottom:8px;">
      <button type="button" onclick="manualValve('open')"
        style="flex:1; padding:12px; background:#1a472a; color:#4ecca3;
               border:none; border-radius:8px; font-size:14px; cursor:pointer;">
        🟢 Buka
      </button>
      <button type="button" onclick="manualValve('close')"
        style="flex:1; padding:12px; background:#4a1a1a; color:#e94560;
               border:none; border-radius:8px; font-size:14px; cursor:pointer;">
        🔴 Tutup
      </button>
    </div>
    <div id="valve_alert" class="alert"></div>

    <hr class="divider">
    <div class="row">
      <span class="label">Interval Cek</span>
      <span class="value ok" id="relay_interval">-</span>
    </div>
    <div style="margin-top:12px;">
      <b style="color:#e94560; font-size:13px;">⏱ Ubah Interval Cek</b>
      <p style="color:#aaa; font-size:11px; margin:8px 0 8px 0;">
        Isi interval dalam <b>detik</b> (5–86400), lalu klik Terapkan atau tekan Enter.
      </p>
      <div class="form-group" style="margin-bottom:0;">
        <label>Interval (detik)</label>
        <input type="text" inputmode="numeric" id="relay_interval_input" autocomplete="off"
          placeholder="contoh: 300"
          class="interval-input"
          onfocus="relayIntervalEditing=true"
          onblur="relayIntervalEditing=false"
          onkeydown="if(event.key==='Enter')applyCustomInterval();">
        <button type="button" onclick="applyCustomInterval()" class="btn">Terapkan interval</button>
      </div>
      <div id="interval_alert" class="alert" style="margin-top:4px;"></div>
    </div>
  </div>

  <!-- Setting aktuator (NVS) -->
  <div class="card">
    <h2>⚙️ Setting aktuator linear</h2>
    <p style="color:#aaa; font-size:11px; margin-bottom:10px;">
      RH di bawah/atas rentang → stem di Y min / Y maks. Di antaranya diinterpolasi linear.
      Satu langkah otomatis: maks <b>durasi</b> × kecepatan (cm) agar relay tidak panas terus-menerus.
    </p>
    <div style="display:grid; grid-template-columns:1fr 1fr; gap:10px;">
      <div class="form-group" style="margin:0;">
        <label>RH minimum (%)</label>
        <input type="text" inputmode="decimal" id="act_h_min" autocomplete="off" class="interval-input" style="font-size:14px;">
      </div>
      <div class="form-group" style="margin:0;">
        <label>RH maksimum (%)</label>
        <input type="text" inputmode="decimal" id="act_h_max" autocomplete="off" class="interval-input" style="font-size:14px;">
      </div>
      <div class="form-group" style="margin:0;">
        <label>Stroke min (cm)</label>
        <input type="text" inputmode="decimal" id="act_y_min" autocomplete="off" class="interval-input" style="font-size:14px;">
      </div>
      <div class="form-group" style="margin:0;">
        <label>Stroke maks (cm)</label>
        <input type="text" inputmode="decimal" id="act_y_max" autocomplete="off" class="interval-input" style="font-size:14px;">
      </div>
      <div class="form-group" style="margin:0;">
        <label>Kecepatan (cm/s)</label>
        <input type="text" inputmode="decimal" id="act_speed" autocomplete="off" class="interval-input" style="font-size:14px;">
      </div>
      <div class="form-group" style="margin:0;">
        <label>Durasi maks / gerak (s)</label>
        <input type="text" inputmode="decimal" id="act_max_dur" autocomplete="off" class="interval-input" style="font-size:14px;">
      </div>
      <div class="form-group" style="margin:0;">
        <label>Manual: stroke referensi (cm)</label>
        <input type="text" inputmode="decimal" id="man_stroke_full" autocomplete="off" class="interval-input" style="font-size:14px;" title="Mis. 30 cm penuh">
      </div>
      <div class="form-group" style="margin:0;">
        <label>Manual: durasi stroke itu (s)</label>
        <input type="text" inputmode="decimal" id="man_dur_full" autocomplete="off" class="interval-input" style="font-size:14px;" title="Mis. 17,4 s">
      </div>
    </div>
    <button type="button" class="btn" onclick="saveActuatorSettings()">💾 Simpan setting aktuator</button>
    <div id="actuator_alert" class="alert"></div>
  </div>

  <!-- Card Kalibrasi -->
  <div class="card">
    <h2>⚙️ Setting Kalibrasi</h2>
    <p style="color:#aaa; font-size:12px; margin-bottom:12px;">
      Offset = Nilai Referensi - Nilai Sensor<br>
      Contoh: ref=28.0, sensor=28.5 → offset=-0.5
    </p>

    <b style="color:#e94560; font-size:13px;">Sensor 1</b>
    <div style="display:flex; gap:8px; margin-top:8px; margin-bottom:12px;">
      <div class="form-group" style="flex:1">
        <label>Offset Suhu (°C)</label>
        <div style="display:flex; gap:4px;">
          <button onclick="adjustValue('t1off',-0.1)" style="padding:8px 12px; background:#0f3460; color:#fff; border:none; border-radius:6px; font-size:16px; cursor:pointer;">−</button>
          <input type="text" id="t1off" placeholder="0.0">
          <button onclick="adjustValue('t1off', 0.1)" style="padding:8px 12px; background:#0f3460; color:#fff; border:none; border-radius:6px; font-size:16px; cursor:pointer;">+</button>
        </div>
      </div>
      <div class="form-group" style="flex:1">
        <label>Offset RH (%)</label>
        <div style="display:flex; gap:4px;">
          <button onclick="adjustValue('h1off',-0.1)" style="padding:8px 12px; background:#0f3460; color:#fff; border:none; border-radius:6px; font-size:16px; cursor:pointer;">−</button>
          <input type="text" id="h1off" placeholder="0.0">
          <button onclick="adjustValue('h1off', 0.1)" style="padding:8px 12px; background:#0f3460; color:#fff; border:none; border-radius:6px; font-size:16px; cursor:pointer;">+</button>
        </div>
      </div>
    </div>

    <b style="color:#e94560; font-size:13px;">Sensor 2</b>
    <div style="display:flex; gap:8px; margin-top:8px; margin-bottom:12px;">
      <div class="form-group" style="flex:1">
        <label>Offset Suhu (°C)</label>
        <div style="display:flex; gap:4px;">
          <button onclick="adjustValue('t2off',-0.1)" style="padding:8px 12px; background:#0f3460; color:#fff; border:none; border-radius:6px; font-size:16px; cursor:pointer;">−</button>
          <input type="text" id="t2off" placeholder="0.0">
          <button onclick="adjustValue('t2off', 0.1)" style="padding:8px 12px; background:#0f3460; color:#fff; border:none; border-radius:6px; font-size:16px; cursor:pointer;">+</button>
        </div>
      </div>
      <div class="form-group" style="flex:1">
        <label>Offset RH (%)</label>
        <div style="display:flex; gap:4px;">
          <button onclick="adjustValue('h2off',-0.1)" style="padding:8px 12px; background:#0f3460; color:#fff; border:none; border-radius:6px; font-size:16px; cursor:pointer;">−</button>
          <input type="text" id="h2off" placeholder="0.0">
          <button onclick="adjustValue('h2off', 0.1)" style="padding:8px 12px; background:#0f3460; color:#fff; border:none; border-radius:6px; font-size:16px; cursor:pointer;">+</button>
        </div>
      </div>
    </div>

    <button class="btn" onclick="saveCalibration()">💾 Simpan Kalibrasi</button>
    <div id="alert" class="alert"></div>
  </div>

  <!-- Card Log Data -->
<div class="card">
  <h2>📊 Log Data Sensor</h2>
  <div class="row">
    <span class="label">Total Entri</span>
    <span class="value ok" id="log_entries">-</span>
  </div>
  <div class="row">
    <span class="label">Storage Terpakai</span>
    <span class="value" id="log_used">-</span>
  </div>
  <div class="row">
    <span class="label">Storage Tersisa</span>
    <span class="value ok" id="log_free">-</span>
  </div>
  <hr class="divider">
  <div style="display:flex; gap:8px; margin-top:8px;">
    <a href="/log/download" style="flex:2; text-decoration:none;">
      <button class="btn" style="width:100%;">
        ⬇️ Download Log
      </button>
    </a>
    <button onclick="clearLogData()" class="btn"
      style="flex:1; background:#4a1a1a; color:#e94560;">
      🗑 Hapus
    </button>
  </div>
  <div id="log_alert" class="alert"></div>
</div>

  <p class="timestamp" id="ts">Update terakhir: -</p>

  <script>
    let relayIntervalEditing = false;
    let manualMoveEditing = false;

    function showLoading(text = 'Memproses...') {
      document.getElementById('loading_text').textContent = text;
      document.getElementById('loading').classList.add('active');
    }
    function hideLoading() {
      document.getElementById('loading').classList.remove('active');
    }

    function formatIntervalMs(ms) {
      if (ms >= 60000) {
        const m = ms / 60000;
        return (Math.abs(m - Math.round(m)) < 1e-6 ? Math.round(m) : m.toFixed(1)) + ' menit';
      }
      return (ms / 1000) + ' detik';
    }

    function fetchData() {
  fetch('/data')
    .then(r => r.json())
    .then(d => {
    document.getElementById('wifi_card').style.display = 'none'; 
      document.getElementById('temp1_cal').textContent = d.temp1_cal + ' °C';
      document.getElementById('hum1_cal').textContent  = d.hum1_cal  + ' %';
      document.getElementById('temp2_cal').textContent = d.temp2_cal + ' °C';
      document.getElementById('hum2_cal').textContent  = d.hum2_cal  + ' %';
      document.getElementById('ts').textContent = 'Update terakhir: ' + d.timestamp;

      if (document.activeElement.id !== 't1off') document.getElementById('t1off').value = d.t1off;
      if (document.activeElement.id !== 'h1off') document.getElementById('h1off').value = d.h1off;
      if (document.activeElement.id !== 't2off') document.getElementById('t2off').value = d.t2off;
      if (document.activeElement.id !== 'h2off') document.getElementById('h2off').value = d.h2off;

      document.getElementById('valve_status').textContent = d.valve_status;
      document.getElementById('valve_status').style.color = '#4ecca3';
      document.getElementById('act_y_tgt_disp').textContent = d.act_y_tgt + ' cm';
      document.getElementById('avg_hum').textContent = d.avg_hum + ' %';
      document.getElementById('act_stroke_lbl').textContent = d.act_stroke_cm;
      document.getElementById('act_speed_lbl').textContent = d.act_speed;
      document.getElementById('act_map_hint').textContent =
        d.act_h_min + '–' + d.act_h_max + '% RH → ' + d.act_y_min + '–' + d.act_y_max + ' cm';
      document.getElementById('act_busy_row').style.display = d.act_busy ? 'flex' : 'none';
      document.getElementById('man_cal_hint').textContent =
        d.man_ref_cm + ' cm / ' + d.man_ref_s + ' s → ' + d.man_speed + ' cm/s';
      document.getElementById('act_y_max_hint').textContent = d.act_y_max;

      const actIds = ['act_h_min','act_h_max','act_y_min','act_y_max','act_speed','act_max_dur','man_stroke_full','man_dur_full'];
      const editingAct = document.activeElement && actIds.indexOf(document.activeElement.id) >= 0;
      if (!editingAct) {
        document.getElementById('act_h_min').value = d.act_h_min;
        document.getElementById('act_h_max').value = d.act_h_max;
        document.getElementById('act_y_min').value = d.act_y_min;
        document.getElementById('act_y_max').value = d.act_y_max;
        document.getElementById('act_speed').value = d.act_speed;
        document.getElementById('act_max_dur').value = d.act_max_dur;
        document.getElementById('man_stroke_full').value = d.man_ref_cm;
        document.getElementById('man_dur_full').value = d.man_ref_s;
      }
      if (!manualMoveEditing) updateManualMoveHint();

      const ms = d.relay_interval_ms;
      document.getElementById('relay_interval').textContent = formatIntervalMs(ms);
      if (!relayIntervalEditing)
        document.getElementById('relay_interval_input').value = Math.round(ms / 1000);

      fetchLogInfo();   // ← DI SINI yang benar ✅
    })
    .catch(() => {
      document.getElementById('ts').textContent = 'Gagal koneksi ke ESP32';
      document.getElementById('wifi_card').style.display = 'block';
    });
}

    function clearLogData() {
  if (!confirm('Yakin hapus semua log?')) return;
  showLoading('Menghapus log...');
  fetch('/log/clear')
    .then(r => r.json())
    .then(d => {
      hideLoading();
      const alert = document.getElementById('log_alert');
      alert.className = 'alert success';
      alert.textContent = '✅ Log berhasil dihapus!';
      setTimeout(() => alert.style.display = 'none', 3000);
      fetchLogInfo();
    })
    .catch(() => { hideLoading(); });
}

function fetchLogInfo() {
  fetch('/log/info')
    .then(r => r.json())
    .then(d => {
      document.getElementById('log_entries').textContent = d.entries + ' data';
      document.getElementById('log_used').textContent   = d.used_kb + ' KB';
      document.getElementById('log_free').textContent   = d.free_kb + ' KB';
    });
}

    function adjustValue(id, delta) {
      const input = document.getElementById(id);
      const current = parseFloat(input.value) || 0;
      input.value = (current + delta).toFixed(1);
    }

    function saveCalibration() {
      const t1 = parseFloat(document.getElementById('t1off').value);
      const h1 = parseFloat(document.getElementById('h1off').value);
      const t2 = parseFloat(document.getElementById('t2off').value);
      const h2 = parseFloat(document.getElementById('h2off').value);

      if (isNaN(t1) || isNaN(h1) || isNaN(t2) || isNaN(h2)) {
        const alert = document.getElementById('alert');
        alert.className = 'alert error';
        alert.textContent = '❌ Input tidak valid!';
        setTimeout(() => alert.style.display = 'none', 3000);
        return;
      }

      showLoading('Menyimpan kalibrasi...');
      fetch(`/calibrate?t1=${t1}&h1=${h1}&t2=${t2}&h2=${h2}`)
        .then(r => r.json())
        .then(d => {
          hideLoading();
          const alert = document.getElementById('alert');
          alert.className = 'alert ' + (d.success ? 'success' : 'error');
          alert.textContent = d.success
            ? `✅ Kalibrasi disimpan! T1:${t1} H1:${h1} T2:${t2} H2:${h2}`
            : '❌ Gagal menyimpan!';
          setTimeout(() => alert.style.display = 'none', 4000);
        })
        .catch(() => {
          hideLoading();
          const alert = document.getElementById('alert');
          alert.className = 'alert error';
          alert.textContent = '❌ Koneksi ke ESP32 gagal!';
          setTimeout(() => alert.style.display = 'none', 3000);
        });
    }

    function showIntervalAlert(ok, text) {
      const el = document.getElementById('interval_alert');
      el.style.display = 'block';
      el.className = 'alert ' + (ok ? 'success' : 'error');
      el.textContent = text;
      setTimeout(() => { el.style.display = 'none'; }, 3500);
    }

    function applyCustomInterval() {
      const raw = document.getElementById('relay_interval_input').value.trim();
      const sec = parseFloat(raw.replace(',', '.'));
      if (isNaN(sec) || sec < 5) {
        showIntervalAlert(false, '❌ Minimal 5 detik.');
        return;
      }
      if (sec > 86400) {
        showIntervalAlert(false, '❌ Maksimal 86400 detik (1 hari).');
        return;
      }
      setInterval_ms(Math.round(sec * 1000));
    }

    function setInterval_ms(ms) {
      showLoading('Mengubah interval...');
      fetch('/setinterval?ms=' + ms)
        .then(r => r.json())
        .then(d => {
          hideLoading();
          const applied = d.interval_ms;
          document.getElementById('relay_interval_input').value = Math.round(applied / 1000);
          document.getElementById('relay_interval').textContent = formatIntervalMs(applied);
          showIntervalAlert(true, '✅ Interval: ' + formatIntervalMs(applied));
        })
        .catch(() => {
          hideLoading();
          showIntervalAlert(false, '❌ Gagal mengubah interval.');
        });
    }

    function updateManualMoveHint() {
      const raw = document.getElementById('manual_move_cm').value.trim();
      const cm = parseFloat(raw.replace(',', '.'));
      const fullCm = parseFloat(String(document.getElementById('man_stroke_full').value).replace(',', '.'));
      const fullS = parseFloat(String(document.getElementById('man_dur_full').value).replace(',', '.'));
      const el = document.getElementById('manual_move_hint');
      if (isNaN(cm) || cm <= 0 || isNaN(fullCm) || fullCm <= 0 || isNaN(fullS) || fullS <= 0) {
        el.textContent = '-';
        return;
      }
      const spd = fullCm / fullS;
      el.textContent = '~' + (cm / spd).toFixed(2) + ' s';
    }

    function manualValve(action) {
      const raw = document.getElementById('manual_move_cm').value.trim();
      const cm = parseFloat(raw.replace(',', '.'));
      if (isNaN(cm) || cm <= 0) {
        const alert = document.getElementById('valve_alert');
        alert.style.display = 'block';
        alert.className = 'alert error';
        alert.textContent = '❌ Isi panjang gerak (cm) lebih dulu.';
        setTimeout(() => alert.style.display = 'none', 3500);
        return;
      }
      const secEst = document.getElementById('manual_move_hint').textContent;
      showLoading(action === 'open' ? '🟢 Membuka…' : '🔴 Menutup…');
      fetch('/valve/' + action + '?cm=' + encodeURIComponent(cm))
        .then(r => r.json().then(d => ({ ok: r.ok, d })))
        .then(({ ok, d }) => {
          hideLoading();
          const alert = document.getElementById('valve_alert');
          alert.style.display = 'block';
          if (ok && d.success) {
            alert.className = 'alert success';
            alert.textContent = action === 'open'
              ? ('✅ Buka ' + cm + ' cm dijadwalkan (' + secEst + ').')
              : ('✅ Tutup ' + cm + ' cm dijadwalkan (' + secEst + ').');
          } else {
            alert.className = 'alert error';
            alert.textContent = '❌ ' + (d.error || 'Gagal (sibuk atau sudah di ujung).');
          }
          setTimeout(() => alert.style.display = 'none', 5000);
        })
        .catch(() => {
          hideLoading();
          const alert = document.getElementById('valve_alert');
          alert.className = 'alert error';
          alert.textContent = '❌ Koneksi gagal!';
          setTimeout(() => alert.style.display = 'none', 3000);
        });
    }

    function saveActuatorSettings() {
      const hmin = parseFloat(String(document.getElementById('act_h_min').value).replace(',', '.'));
      const hmax = parseFloat(String(document.getElementById('act_h_max').value).replace(',', '.'));
      const ymin = parseFloat(String(document.getElementById('act_y_min').value).replace(',', '.'));
      const ymax = parseFloat(String(document.getElementById('act_y_max').value).replace(',', '.'));
      const spd  = parseFloat(String(document.getElementById('act_speed').value).replace(',', '.'));
      const dur  = parseFloat(String(document.getElementById('act_max_dur').value).replace(',', '.'));
      const mcm  = parseFloat(String(document.getElementById('man_stroke_full').value).replace(',', '.'));
      const mfs  = parseFloat(String(document.getElementById('man_dur_full').value).replace(',', '.'));
      if ([hmin,hmax,ymin,ymax,spd,dur,mcm,mfs].some(x => isNaN(x))) {
        const el = document.getElementById('actuator_alert');
        el.className = 'alert error';
        el.textContent = '❌ Semua field harus angka valid.';
        el.style.display = 'block';
        setTimeout(() => el.style.display = 'none', 3500);
        return;
      }
      const q = 'hmin=' + encodeURIComponent(hmin) + '&hmax=' + encodeURIComponent(hmax)
        + '&ymin=' + encodeURIComponent(ymin) + '&ymax=' + encodeURIComponent(ymax)
        + '&speed=' + encodeURIComponent(spd) + '&maxdur=' + encodeURIComponent(dur)
        + '&mstroke=' + encodeURIComponent(mcm) + '&mfulls=' + encodeURIComponent(mfs);
      showLoading('Menyimpan setting aktuator…');
      fetch('/actuator/save?' + q)
        .then(r => r.json())
        .then(d => {
          hideLoading();
          const el = document.getElementById('actuator_alert');
          el.style.display = 'block';
          el.className = 'alert ' + (d.success ? 'success' : 'error');
          el.textContent = d.success ? '✅ Setting aktuator disimpan (NVS).' : ('❌ ' + (d.error || 'Gagal'));
          setTimeout(() => el.style.display = 'none', 4000);
        })
        .catch(() => {
          hideLoading();
          const el = document.getElementById('actuator_alert');
          el.className = 'alert error';
          el.textContent = '❌ Koneksi gagal';
          el.style.display = 'block';
        });
    }

    fetchData();
    setInterval(fetchData, 5000);
    fetchLogInfo();
  </script>
</body>
</html>
)rawliteral";

// ============================================================
//  WEB SERVER
// ============================================================

void setupWebServer() {
    server.on("/", HTTP_GET, []() {
        server.send(200, "text/html", HTML_PAGE);
    });

    server.on("/data", HTTP_GET, []() {
        JsonDocument doc;
        doc["timestamp"]       = g_timestamp;
        doc["temp1_cal"]       = serialized(String(g_temp1, 2));
        doc["hum1_cal"]        = serialized(String(g_hum1, 2));
        doc["temp2_cal"]       = serialized(String(g_temp2, 2));
        doc["hum2_cal"]        = serialized(String(g_hum2, 2));
        doc["valve_status"]    = g_valve_status;
        doc["valve_open"]      = g_valve_open;
        doc["avg_hum"]         = serialized(String(g_hum1, 2));
        doc["t1off"]           = TEMP1_OFFSET;
        doc["h1off"]           = HUM1_OFFSET;
        doc["t2off"]           = TEMP2_OFFSET;
        doc["h2off"]           = HUM2_OFFSET;
        doc["relay_interval_ms"]  = RELAY_CHECK_MS;
        doc["relay_interval_min"] = serialized(String(RELAY_CHECK_MS / 60000.0f, 1));
        doc["act_h_min"]   = ACT_H_MIN;
        doc["act_h_max"]   = ACT_H_MAX;
        doc["act_y_min"]   = ACT_Y_MIN;
        doc["act_y_max"]   = ACT_Y_MAX;
        doc["act_speed"]   = ACT_SPEED_CM_S;
        doc["act_max_dur"] = ACT_MAX_DUR_S;
        doc["act_y_cur"]   = serialized(String(g_y_current, 2));
        doc["act_y_tgt"]   = serialized(String(g_y_target, 2));
        doc["act_busy"]    = actuatorIsBusy();
        doc["act_stroke_cm"] = ACT_STROKE_PHYSICAL_CM;
        doc["man_ref_cm"]    = MANUAL_REF_STROKE_CM;
        doc["man_ref_s"]     = MANUAL_REF_DURATION_S;
        doc["man_speed"]     = serialized(String(manualOpenCloseSpeedCmS(), 3));
        String json;
        serializeJson(doc, json);
        server.send(200, "application/json", json);
    });

    server.on("/actuator/save", HTTP_GET, []() {
        float nhmin = ACT_H_MIN, nhmax = ACT_H_MAX, nymin = ACT_Y_MIN, nymax = ACT_Y_MAX;
        float nspd = ACT_SPEED_CM_S, ndur = ACT_MAX_DUR_S;
        float nmcm = MANUAL_REF_STROKE_CM, nms = MANUAL_REF_DURATION_S;
        if (server.hasArg("hmin")) nhmin = server.arg("hmin").toFloat();
        if (server.hasArg("hmax")) nhmax = server.arg("hmax").toFloat();
        if (server.hasArg("ymin")) nymin = server.arg("ymin").toFloat();
        if (server.hasArg("ymax")) nymax = server.arg("ymax").toFloat();
        if (server.hasArg("speed")) nspd = server.arg("speed").toFloat();
        if (server.hasArg("maxdur")) ndur = server.arg("maxdur").toFloat();
        if (server.hasArg("mstroke")) nmcm = server.arg("mstroke").toFloat();
        if (server.hasArg("mfulls")) nms = server.arg("mfulls").toFloat();

        if (nymin < 0) nymin = 0;
        if (nymax > ACT_STROKE_PHYSICAL_CM) nymax = ACT_STROKE_PHYSICAL_CM;

        JsonDocument doc;
        if (nhmax <= nhmin) {
            doc["success"] = false;
            doc["error"]   = "RH max harus lebih besar dari RH min";
        } else if (nymax < nymin) {
            doc["success"] = false;
            doc["error"]   = "Stroke max harus >= stroke min";
        } else if (nmcm < 0.5f || nmcm > ACT_STROKE_PHYSICAL_CM) {
            doc["success"] = false;
            doc["error"]   = "Stroke referensi manual: 0.5–50 cm";
        } else if (nms < 0.2f || nms > 600.f) {
            doc["success"] = false;
            doc["error"]   = "Durasi referensi manual: 0.2–600 s";
        } else {
            if (nspd < 0.05f) nspd = 0.05f;
            if (nspd > 25.f) nspd = 25.f;
            if (ndur < 0.5f) ndur = 0.5f;
            if (ndur > 120.f) ndur = 120.f;
            ACT_H_MIN      = nhmin;
            ACT_H_MAX      = nhmax;
            ACT_Y_MIN      = nymin;
            ACT_Y_MAX      = nymax;
            ACT_SPEED_CM_S = nspd;
            ACT_MAX_DUR_S  = ndur;
            MANUAL_REF_STROKE_CM  = nmcm;
            MANUAL_REF_DURATION_S = nms;
            if (g_y_current < ACT_Y_MIN) g_y_current = ACT_Y_MIN;
            if (g_y_current > ACT_Y_MAX) g_y_current = ACT_Y_MAX;
            saveActuatorSettingsToNVS();
            saveActuatorPositionToNVS();
            updateValveStatusFromPosition();
            doc["success"] = true;
        }
        String json;
        serializeJson(doc, json);
        server.send(200, "application/json", json);
    });

    server.on("/calibrate", HTTP_GET, []() {
        if (server.hasArg("t1")) TEMP1_OFFSET = server.arg("t1").toFloat();
        if (server.hasArg("h1")) HUM1_OFFSET  = server.arg("h1").toFloat();
        if (server.hasArg("t2")) TEMP2_OFFSET = server.arg("t2").toFloat();
        if (server.hasArg("h2")) HUM2_OFFSET  = server.arg("h2").toFloat();
        bool saved = saveCalibrationToNVS();
        Serial.printf("[CAL] Offset baru → T1:%.1f H1:%.1f T2:%.1f H2:%.1f\n",
                      TEMP1_OFFSET, HUM1_OFFSET, TEMP2_OFFSET, HUM2_OFFSET);
        server.send(200, "application/json",
                    saved ? "{\"success\":true}" : "{\"success\":false}");
    });

    server.on("/setinterval", HTTP_GET, []() {
        if (server.hasArg("ms")) {
            long v = server.arg("ms").toInt();
            const long kMinMs = 5000L;
            const long kMaxMs = 86400000L;  // 1 hari
            if (v < kMinMs) v = kMinMs;
            if (v > kMaxMs) v = kMaxMs;
            RELAY_CHECK_MS = (unsigned long)v;
            Serial.printf("[INTERVAL] Diubah → %lu ms\n", RELAY_CHECK_MS);
        }
        JsonDocument doc;
        doc["success"]      = true;
        doc["interval_ms"]  = RELAY_CHECK_MS;
        String json;
        serializeJson(doc, json);
        server.send(200, "application/json", json);
    });

    server.on("/valve/open", HTTP_GET, []() {
        if (actuatorIsBusy()) {
            server.send(409, "application/json",
                        "{\"success\":false,\"error\":\"Aktuator sedang bergerak\"}");
            return;
        }
        float cmReq = server.hasArg("cm") ? server.arg("cm").toFloat() : -1.f;
        if (!openValve(cmReq)) {
            server.send(400, "application/json",
                        "{\"success\":false,\"error\":\"Sudah di posisi maks atau cm tidak valid\"}");
            return;
        }
        Serial.println("[MANUAL] Valve dibuka manual!");
        server.send(200, "application/json", "{\"success\":true,\"status\":\"OPEN\"}");
    });

    server.on("/valve/close", HTTP_GET, []() {
        if (actuatorIsBusy()) {
            server.send(409, "application/json",
                        "{\"success\":false,\"error\":\"Aktuator sedang bergerak\"}");
            return;
        }
        float cmReq = server.hasArg("cm") ? server.arg("cm").toFloat() : -1.f;
        if (!closeValve(cmReq)) {
            server.send(400, "application/json",
                        "{\"success\":false,\"error\":\"Sudah di posisi min atau cm tidak valid\"}");
            return;
        }
        Serial.println("[MANUAL] Valve ditutup manual!");
        server.send(200, "application/json", "{\"success\":true,\"status\":\"CLOSED\"}");
    });

    // Download log sebagai file JSON
server.on("/log/download", HTTP_GET, []() {
    File file = LittleFS.open(LOG_FILE, FILE_READ);
    if (!file) {
        server.send(404, "text/plain", "Log kosong, belum ada data.");
        return;
    }
    server.sendHeader("Content-Disposition",
                      "attachment; filename=silo_log.json");
    server.streamFile(file, "application/json");
    file.close();
    Serial.println("[WEB] Log didownload!");
});

// Lihat log langsung di browser
server.on("/log/view", HTTP_GET, []() {
    File file = LittleFS.open(LOG_FILE, FILE_READ);
    if (!file) {
        server.send(200, "text/plain", "Log kosong.");
        return;
    }
    server.streamFile(file, "text/plain");
    file.close();
});

// Hapus log
server.on("/log/clear", HTTP_GET, []() {
    clearLog();
    server.send(200, "application/json", "{\"success\":true}");
    Serial.println("[WEB] Log dihapus via web!");
});

// Info storage
server.on("/log/info", HTTP_GET, []() {
    JsonDocument doc;
    doc["total_kb"]   = LittleFS.totalBytes() / 1024;
    doc["used_kb"]    = LittleFS.usedBytes() / 1024;
    doc["free_kb"]    = (LittleFS.totalBytes() - LittleFS.usedBytes()) / 1024;
    doc["entries"]    = countLogEntries();
    String json;
    serializeJson(doc, json);
    server.send(200, "application/json", json);
});

    // Handle favicon — cegah error 'handler not found'
server.on("/favicon.ico", HTTP_GET, []() {
  server.send(204, "text/plain", "");
});

// Handle semua request yang tidak dikenal
server.onNotFound([]() {
  server.send(404, "text/plain", "Not found");
});

server.begin();
    Serial.println("[WEB] Server started!");
}

// Init LittleFS
bool initLittleFS() {
    if (!LittleFS.begin(true)) {
        Serial.println("[LittleFS] ERROR: Gagal mount!");
        return false;
    }
    Serial.printf("[LittleFS] OK. Total: %d KB, Used: %d KB\n",
                  LittleFS.totalBytes() / 1024,
                  LittleFS.usedBytes() / 1024);
    return true;
}

// Tulis log ke LittleFS
bool writeLog(String event = "SCHEDULED") {
  File file = LittleFS.open(LOG_FILE, FILE_APPEND);
  if (!file) {
      Serial.println("[LittleFS] ERROR: Gagal buka file log!");
      return false;
  }

  JsonDocument doc;
  doc["Time"]  = g_timestamp;
  doc["Event"] = event;
  doc["T1"]    = serialized(String(g_temp1, 2));
  doc["H1"]    = serialized(String(g_hum1, 2));
  doc["T2"]    = serialized(String(g_temp2, 2));
  doc["H2"]    = serialized(String(g_hum2, 2));
  doc["valve"] = g_valve_status;

  String line;
  serializeJson(doc, line);
  file.println(line);
  file.close();

  Serial.println("[LittleFS] Log [" + event + "]: " + line);
  return true;
}

// Hapus log
void clearLog() {
    if (LittleFS.exists(LOG_FILE)) {
        LittleFS.remove(LOG_FILE);
        Serial.println("[LittleFS] Log dihapus!");
    }
}

// Hitung jumlah baris log
int countLogEntries() {
    File file = LittleFS.open(LOG_FILE, FILE_READ);
    if (!file) return 0;
    int count = 0;
    while (file.available()) {
        file.readStringUntil('\n');
        count++;
    }
    file.close();
    return count;
}

void checkWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
      if (!wifiConnected) {
          // WiFi baru tersambung kembali
          wifiConnected = true;
          Serial.printf("[WiFi] Tersambung kembali! IP: http://%s\n",
                        WiFi.localIP().toString().c_str());
          syncNTP();
          setupWebServer();
      }
      return;
  }

  // WiFi terputus
  if (wifiConnected) {
      wifiConnected = false;
      Serial.println("[WiFi] ⚠️ TERPUTUS! Mencoba reconnect...");
  }

  // Coba reconnect
  Serial.print("[WiFi] Reconnecting");
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  for (int i = 0; i < 20; i++) {
      if (WiFi.status() == WL_CONNECTED) {
          wifiConnected = true;
          Serial.println();
          Serial.printf("[WiFi] Reconnect berhasil! IP: http://%s\n",
                        WiFi.localIP().toString().c_str());
          syncNTP();
          setupWebServer();
          return;
      }
      delay(500);
      Serial.print(".");
  }

  Serial.println("\n[WiFi] Reconnect gagal, coba lagi 1 menit.");
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("================================");
    Serial.println("  Kernel Silo Monitor + WebUI");
    Serial.println("================================");

    dht1.begin();
    Serial.println("[DHT21-1] Initialized GPIO 4");
    dht2.begin();
    Serial.println("[DHT21-2] Initialized GPIO 15");

    pinMode(RELAY_OPEN_PLUS_PIN,  OUTPUT);
    pinMode(RELAY_OPEN_MINUS_PIN, OUTPUT);
    pinMode(RELAY_CLOSE_PLUS_PIN, OUTPUT);
    pinMode(RELAY_CLOSE_MINUS_PIN, OUTPUT);
    valveRelaysIdle();
    pinMode(LED_OPEN_PIN, OUTPUT);
    digitalWrite(LED_OPEN_PIN, HIGH);  // Pastikan mati saat boot
    Serial.println("[LED] Initialized GPIO 32");
    Serial.println("[RELAY] Open 27/26, Close 25/33 (active-low)");

    Wire.begin();
    if (!rtc.begin()) {
        Serial.println("[RTC] ERROR: tidak ditemukan!");
        while (1) delay(100);
    }
    if (rtc.lostPower()) {
        rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }
    Serial.println("[RTC] Initialized");

    // Load kalibrasi dari NVS
    loadCalibration();
    loadActuatorFromNVS();
    updateValveStatusFromPosition();

    // Init LittleFS
    littleFsReady = initLittleFS();

    wifiConnected = connectWiFi();
    if (wifiConnected) {
        syncNTP();
        setupWebServer();
        Serial.printf("[WEB] Buka di browser: http://%s\n",
                      WiFi.localIP().toString().c_str());
    }

    Serial.println("[SYSTEM] Setup selesai!\n");
    delay(1000);
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  unsigned long nowMs = millis();  // ← pindah ke sini, paling atas

  actuatorService();
  if (wifiConnected) server.handleClient();

  // Cek WiFi setiap 1 menit
  if (nowMs - lastWifiCheck >= WIFI_CHECK_INTERVAL) {
      lastWifiCheck = nowMs;
      checkWiFi();
  }

  float raw_temp1 = dht1.readTemperature();
  float raw_hum1  = dht1.readHumidity();
  float raw_temp2 = dht2.readTemperature();
  float raw_hum2  = dht2.readHumidity();

  g_raw_temp1 = raw_temp1;
  g_raw_hum1  = raw_hum1;
  g_raw_temp2 = raw_temp2;
  g_raw_hum2  = raw_hum2;
  g_temp1     = applyCalibration(raw_temp1, TEMP1_OFFSET);
  g_hum1      = applyCalibration(raw_hum1,  HUM1_OFFSET);
  g_temp2     = applyCalibration(raw_temp2, TEMP2_OFFSET);
  g_hum2      = applyCalibration(raw_hum2,  HUM2_OFFSET);
  g_timestamp = getTimestamp();

  Serial.println("--------------------------------");
  Serial.printf("Waktu : %s\n", g_timestamp.c_str());
  Serial.printf("WiFi  : %s\n", wifiConnected ? "Connected" : "Disconnected");
  Serial.printf("[S1] Temp: %.2f→%.2f°C  RH: %.2f→%.2f%%\n",
                raw_temp1, g_temp1, raw_hum1, g_hum1);
  Serial.printf("[S2] Temp: %.2f→%.2f°C  RH: %.2f→%.2f%%\n",
                raw_temp2, g_temp2, raw_hum2, g_hum2);

  // Cek relay setiap interval
  if (nowMs - lastRelayCheck >= RELAY_CHECK_MS) {
      lastRelayCheck = nowMs;
      updateActuatorFromHumidity();
  }

  // Log pertama saat boot, lalu setiap 1 jam
  if (littleFsReady && !isnan(g_raw_temp1)) {
      if (!firstLogDone) {
          writeLog();
          lastLogTime  = nowMs;
          firstLogDone = true;
          Serial.println("[LittleFS] Log pertama saat boot tersimpan!");
      } else if (nowMs - lastLogTime >= LOG_INTERVAL_MS) {
          lastLogTime = nowMs;
          writeLog();
      }
  }

  Serial.println("--------------------------------\n");

  // Non-blocking delay
  unsigned long waitUntil = millis() + 5000;
  while (millis() < waitUntil) {
      actuatorService();
      if (wifiConnected) server.handleClient();
      delay(10);
  }
}