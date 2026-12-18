/*
  Penyiram Tanaman Otomatis + Notifikasi Siap Panen - ESP32 + ThingsBoard (MQTT)
  TEE4124 Smart Farming

  Sensor  : capacitive soil moisture sensor (kelembapan tanah), HC-SR04 (tinggi tanaman)
  Aktuator: pompa DC mini 2.5-6V (lewat relay), buzzer
  Indikator: LED hijau = online (padam = offline), LED merah = siap panen (berkedip = fault)

  Rule:
    1. Tanah kering (< ambang bawah)  -> pompa ON; tanah cukup basah (>= ambang atas) -> pompa OFF
    2. Tinggi tanaman >= 35 cm (terbaca 3x) -> "SIAP PANEN": penyiraman berhenti,
       buzzer + LED merah + notifikasi ThingsBoard
    3. Pengaman: batas waktu pompa, deteksi air tidak mengalir, validasi kedua sensor

  HC-SR04 dipasang di ujung tiang, MENGHADAP KE BAWAH, 52 cm di atas permukaan tanah pot:
    tinggi tanaman = 52 cm - jarak terbaca   (siap panen saat jarak <= 17 cm)

  Library: PubSubClient (Nick O'Leary), ArduinoJson (Benoit Blanchon, v7)
*/

#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <time.h>

#define FW_VERSION "5.0.0"

// =====================================================================
// 1. KONFIGURASI - ubah bagian ini
// =====================================================================
// Hardware asli: isi nama & password WiFi/hotspot (harus 2.4 GHz).
// Simulasi Wokwi: WIFI_SSID = "Wokwi-GUEST", WIFI_PASS = "".
const char* WIFI_SSID = "GANTI_NAMA_WIFI";
const char* WIFI_PASS = "GANTI_PASSWORD_WIFI";
const char* TB_HOST   = "mqtt.thingsboard.cloud"; // ThingsBoard Cloud. EU: mqtt.eu.thingsboard.cloud, CE: demo.thingsboard.io
const uint16_t TB_PORT = 1883;
const char* TB_TOKEN  = "GANTI_DENGAN_ACCESS_TOKEN";

// Pin
const int PIN_SOIL     = 34;  // AOUT capacitive soil moisture (ADC1)
const int PIN_TRIG     = 19;  // TRIG HC-SR04
const int PIN_ECHO     = 18;  // ECHO HC-SR04 (hardware nyata: lewat pembagi tegangan 5V -> 3.3V)
const int PIN_RELAY    = 26;  // IN relay pompa
const int PIN_BUZZER   = 23;  // buzzer (+)
const int PIN_LED_GRN  = 27;  // LED hijau: online (padam = offline)
const int PIN_LED_RED  = 25;  // LED merah: siap panen (berkedip = fault)

// Relay SRD-05VDC-SL-C (pin S / + / -) dan relay Wokwi: aktif HIGH -> true.
// Modul relay aktif LOW -> false: ON = pin LOW, OFF = pin dilepas (mengambang),
// karena HIGH 3.3V dari ESP32 tidak cukup untuk mematikan modul relay 5V jenis itu.
const bool RELAY_ACTIVE_HIGH = true;
// Buzzer pasif (Wokwi) butuh nada; buzzer aktif cukup HIGH/LOW.
const bool BUZZER_PASSIVE = true;
const int  BUZZER_FREQ    = 2000;

// Kalibrasi capacitive soil moisture (raw ADC 12-bit). Makin basah, nilai makin kecil.
int rawDry = 3500;   // sensor di udara
int rawWet = 1200;   // sensor dicelup air
const int RAW_MIN_VALID = 200;
const int RAW_MAX_VALID = 3950;

// Parameter (bisa diubah dari dashboard lewat shared attributes)
int lowThreshold   = 40;   // % : pompa ON di bawah nilai ini
int highThreshold  = 60;   // % : pompa OFF mulai nilai ini
int maxPumpSec     = 30;   // batas lama pompa menyala per siklus
int cooldownSec    = 120;  // jeda setelah batas waktu tercapai (air meresap)
int minRisePct     = 5;    // kenaikan minimal saat siram; kurang = air tidak mengalir
int mountHeightCm  = 52;   // tinggi HC-SR04 dari permukaan tanah pot
int targetHeightCm = 35;   // tinggi tanaman siap panen
int buzzerSec      = 30;   // lama buzzer berbunyi saat target tercapai

const unsigned long CONTROL_INTERVAL_MS   = 2000;
const unsigned long TELEMETRY_INTERVAL_MS = 5000;
const unsigned long MQTT_RETRY_MS         = 5000;
const unsigned long REMINDER_MS           = 600000; // pengingat bunyi tiap 10 menit sampai dimatikan
const int INVALID_LIMIT     = 3;  // pembacaan invalid berturut-turut sebelum sensor dianggap rusak
const int REACHED_CONFIRM   = 3;  // target harus terbaca 3x berturut-turut (anti noise)
const int HARVEST_CONFIRM   = 5;  // tinggi turun jauh 5x berturut-turut = tanaman dipanen/diganti
const int HARVEST_MARGIN_CM = 5;

// =====================================================================
// 2. STATUS SISTEM
// =====================================================================
enum SysState  { ST_IDLE, ST_WATERING, ST_COOLDOWN, ST_FAULT, ST_HARVEST };
enum SysMode   { MODE_AUTO, MODE_MANUAL_ON, MODE_MANUAL_OFF };
enum FaultCode { F_NONE, F_SENSOR, F_NO_FLOW };

const char* STATE_NAMES[] = { "IDLE", "WATERING", "COOLDOWN", "FAULT", "SIAP_PANEN" };
const char* MODE_NAMES[]  = { "AUTO", "ON", "OFF" };
const char* FAULT_NAMES[] = { "NONE", "SENSOR", "NO_FLOW" };

SysState  state = ST_IDLE;
SysMode   mode  = MODE_AUTO;   // setelah restart selalu AUTO
FaultCode fault = F_NONE;

// Kelembapan tanah
int  soilRaw = 0, moisture = 0, invalidCount = 0;
bool sensorValid = false;

// HC-SR04
float distanceCm = NAN, plantHeightCm = NAN;
int   usInvalid = 0, reachedCount = 0, harvestCount = 0;
bool  ultrasonicOk = true, heightReached = false;

// Buzzer
bool buzzerActive = false, buzzerAck = false;
unsigned long buzzerStartMs = 0, lastReminderMs = 0;

// Pompa
bool pumpOn = false;
unsigned long pumpStartMs = 0, cooldownStartMs = 0;
int  moistureAtStart = 0;
unsigned long wateringCount = 0;
bool resumeAfterCooldown = false;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
unsigned long lastControlMs = 0, lastTelemetryMs = 0, lastMqttTryMs = 0;
bool timeSynced = false;

// Buffer data saat offline
struct Sample {
  uint64_t ts;
  int16_t  moisture, raw, dist10, height10;   // cm x10, INT16_MIN = tidak valid
  uint8_t  pump, st, md, ft, reached;
};
const int BUF_SIZE = 120;      // 120 x 5 s = 10 menit offline
Sample buf[BUF_SIZE];
int bufHead = 0, bufCount = 0;

void publishEvent(const char* ev);

// =====================================================================
// 3. SENSOR KELEMBAPAN TANAH
// =====================================================================
int readSoilRawAvg() {
  long sum = 0;
  for (int i = 0; i < 5; i++) { sum += analogRead(PIN_SOIL); delay(2); }
  return (int)(sum / 5);
}

int rawToPercent(int raw) {
  long pct = map(raw, rawDry, rawWet, 0, 100);
  return (int)constrain(pct, 0, 100);
}

// =====================================================================
// 4. HC-SR04 - tinggi tanaman
// =====================================================================
float pingCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 30000UL);   // timeout 30 ms (~5 m)
  if (us == 0) return NAN;                               // tidak ada pantulan / kabel lepas
  float cm = us / 58.0f;
  if (cm < 2 || cm > 400) return NAN;                    // di luar jangkauan HC-SR04
  return cm;
}

// Median 5 pembacaan: membuang pantulan liar dari daun yang bergoyang
float readDistanceMedian() {
  float v[5];
  int n = 0;
  for (int i = 0; i < 5; i++) {
    float d = pingCm();
    if (!isnan(d)) v[n++] = d;
    delay(30);                                           // jeda antar ping agar gema hilang
  }
  if (n < 3) return NAN;
  for (int i = 1; i < n; i++) {                          // insertion sort kecil
    float k = v[i]; int j = i - 1;
    while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; }
    v[j + 1] = k;
  }
  return v[n / 2];
}

void startBuzzer() {
  buzzerActive = true;
  buzzerStartMs = millis();
  lastReminderMs = millis();
}

void stopBuzzerOutput() {
  if (BUZZER_PASSIVE) noTone(PIN_BUZZER);
  digitalWrite(PIN_BUZZER, LOW);
}

void newGrowCycle(const char* why) {
  heightReached = false;
  reachedCount = 0;
  harvestCount = 0;
  buzzerActive = false;
  buzzerAck = false;
  stopBuzzerOutput();
  if (state == ST_HARVEST) state = ST_IDLE;
  Serial.printf("[PANEN] siklus tanam baru (%s)\n", why);
  publishEvent("NEW_CYCLE");
}

void updateHeight() {
  float d = readDistanceMedian();
  // Jarak lebih jauh dari tinggi pemasangan + 10 cm berarti pantulan bukan dari tanah/tanaman
  bool ok = !isnan(d) && d <= mountHeightCm + 10;
  if (ok) {
    usInvalid = 0;
    distanceCm = d;
    plantHeightCm = mountHeightCm - d;
    if (plantHeightCm < 0) plantHeightCm = 0;
  } else if (usInvalid < 1000) {
    usInvalid++;
  }

  bool prevOk = ultrasonicOk;
  ultrasonicOk = usInvalid < INVALID_LIMIT;
  if (prevOk && !ultrasonicOk) {
    distanceCm = NAN; plantHeightCm = NAN;
    Serial.println("[WARN] HC-SR04 tidak terbaca - penyiraman tetap mengikuti kelembapan tanah");
    publishEvent("ULTRASONIC_FAIL");
  }
  if (!ultrasonicOk || !ok) return;

  if (!heightReached) {
    reachedCount = (plantHeightCm >= targetHeightCm) ? reachedCount + 1 : 0;
    if (reachedCount >= REACHED_CONFIRM) {
      heightReached = true;
      harvestCount = 0;
      Serial.printf("[PANEN] tinggi %.1f cm >= %d cm -> SIAP PANEN: stop siram, buzzer + LED merah\n",
                    plantHeightCm, targetHeightCm);
      publishEvent("READY_TO_HARVEST");
      startBuzzer();
      lastTelemetryMs = 0;                               // kirim status siap panen segera
    }
  } else {
    // Tinggi turun jauh di bawah target secara konsisten -> tanaman dipanen/diganti
    harvestCount = (plantHeightCm < targetHeightCm - HARVEST_MARGIN_CM) ? harvestCount + 1 : 0;
    if (harvestCount >= HARVEST_CONFIRM) newGrowCycle("tinggi turun, tanaman dipanen/diganti");
  }
}

void updateBuzzer() {
  unsigned long now = millis();
  bool on = false;
  if (buzzerActive) {
    if (now - buzzerStartMs >= (unsigned long)buzzerSec * 1000UL) {
      buzzerActive = false;                          // berhenti otomatis setelah buzzerSec
    } else {
      on = ((now - buzzerStartMs) / 500) % 2 == 0;   // pola bip 0.5 s ON / 0.5 s OFF
    }
  } else if (heightReached && !buzzerAck && now - lastReminderMs >= REMINDER_MS) {
    lastReminderMs = now;                            // pengingat singkat: 3 bip
    buzzerActive = true;
    buzzerStartMs = now - (unsigned long)buzzerSec * 1000UL + 3000UL;
  }
  static bool lastOn = false;
  if (on != lastOn) {
    if (on) { if (BUZZER_PASSIVE) tone(PIN_BUZZER, BUZZER_FREQ); else digitalWrite(PIN_BUZZER, HIGH); }
    else stopBuzzerOutput();
    lastOn = on;
  }
}

// =====================================================================
// 5. POMPA
// =====================================================================
void writeRelay(bool on) {
  if (RELAY_ACTIVE_HIGH) {
    pinMode(PIN_RELAY, OUTPUT);
    digitalWrite(PIN_RELAY, on ? HIGH : LOW);
  } else if (on) {
    digitalWrite(PIN_RELAY, LOW);
    pinMode(PIN_RELAY, OUTPUT);        // tarik IN ke GND -> relay ON
  } else {
    pinMode(PIN_RELAY, INPUT);         // lepas IN (mengambang) -> relay OFF
  }
}

void pumpStart() {
  if (pumpOn) return;
  pumpOn = true;
  resumeAfterCooldown = false;
  pumpStartMs = millis();
  moistureAtStart = moisture;
  state = ST_WATERING;
  wateringCount++;
  writeRelay(true);
  Serial.printf("[POMPA] ON  (kelembapan %d%%, mode %s)\n", moisture, MODE_NAMES[mode]);
  publishEvent("PUMP_ON");
}

void pumpStop(SysState next) {
  if (pumpOn) {
    Serial.printf("[POMPA] OFF setelah %lu s (kelembapan %d%%)\n", (millis() - pumpStartMs) / 1000, moisture);
    publishEvent("PUMP_OFF");
  }
  pumpOn = false;
  writeRelay(false);
  state = next;
}

void setFault(FaultCode f) {
  if (state == ST_FAULT && fault == f) return;
  fault = f;
  resumeAfterCooldown = false;
  pumpStop(ST_FAULT);
  Serial.printf("[FAULT] %s\n", FAULT_NAMES[f]);
  publishEvent(f == F_SENSOR ? "FAULT_SENSOR" : "FAULT_NO_FLOW");
}

void resetFault() {
  if (state != ST_FAULT) return;
  fault = F_NONE;
  invalidCount = 0;
  state = ST_IDLE;
  Serial.println("[FAULT] direset");
  publishEvent("FAULT_RESET");
}

// =====================================================================
// 6. LOGIKA KONTROL (urutan prioritas)
// =====================================================================
void controlStep() {
  updateHeight();

  soilRaw = readSoilRawAvg();
  sensorValid = (soilRaw >= RAW_MIN_VALID && soilRaw <= RAW_MAX_VALID);
  if (sensorValid) { invalidCount = 0; moisture = rawToPercent(soilRaw); }
  else if (invalidCount < 1000) invalidCount++;

  // Aturan 1: sensor kelembapan invalid 3x berturut-turut -> FAULT
  if (invalidCount >= INVALID_LIMIT) setFault(F_SENSOR);
  else if (state == ST_FAULT && fault == F_SENSOR && sensorValid) resetFault();
  if (state == ST_FAULT) { writeRelay(false); return; }

  unsigned long now = millis();

  // Aturan 2: batas waktu siram + cek aliran air
  if (state == ST_WATERING && now - pumpStartMs >= (unsigned long)maxPumpSec * 1000UL) {
    bool canJudgeFlow = moistureAtStart < highThreshold - minRisePct;
    if (canJudgeFlow && moisture - moistureAtStart < minRisePct) { setFault(F_NO_FLOW); return; }
    pumpStop(ST_COOLDOWN);
    cooldownStartMs = now;
    if (mode == MODE_MANUAL_ON) mode = MODE_AUTO;   // siram manual = satu siklus
    else resumeAfterCooldown = true;
    return;
  }

  if (state == ST_COOLDOWN) {
    if (now - cooldownStartMs < (unsigned long)cooldownSec * 1000UL) return;
    state = ST_IDLE;
  }

  // Aturan 3: siap panen -> penyiraman otomatis berhenti (manual ON tetap bisa)
  if (heightReached && mode != MODE_MANUAL_ON) {
    resumeAfterCooldown = false;
    if (pumpOn) Serial.println("[POMPA] dihentikan: tanaman siap panen");
    pumpStop(ST_HARVEST);
    return;
  }
  if (state == ST_HARVEST) state = ST_IDLE;

  // Aturan 4 & 5: manual, atau AUTO dengan hysteresis
  bool wantOn;
  if (mode == MODE_MANUAL_ON)         wantOn = true;
  else if (mode == MODE_MANUAL_OFF)   wantOn = false;
  else if (moisture < lowThreshold)   wantOn = true;
  else if (moisture >= highThreshold) wantOn = false;
  else                                wantOn = pumpOn || resumeAfterCooldown;

  if (moisture >= highThreshold || mode != MODE_AUTO) resumeAfterCooldown = false;

  if (wantOn && !pumpOn) pumpStart();
  else if (!wantOn && pumpOn) {
    pumpStop(heightReached ? ST_HARVEST : ST_IDLE);
    if (mode == MODE_MANUAL_ON) mode = MODE_AUTO;
  }
}

// =====================================================================
// 7. THINGSBOARD
// =====================================================================
uint64_t nowEpochMs() {
  if (!timeSynced) return 0;
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  return (uint64_t)tv.tv_sec * 1000ULL + tv.tv_usec / 1000;
}

int16_t pack10(float v) { return isnan(v) ? INT16_MIN : (int16_t)lroundf(v * 10); }
void putFloat(JsonObject v, const char* key, int16_t p) { if (p != INT16_MIN) v[key] = p / 10.0; }

Sample currentSample() {
  Sample s = { nowEpochMs(), (int16_t)moisture, (int16_t)soilRaw, pack10(distanceCm), pack10(plantHeightCm),
               (uint8_t)pumpOn, (uint8_t)state, (uint8_t)mode, (uint8_t)fault, (uint8_t)heightReached };
  return s;
}

void fillValues(JsonObject v, const Sample& s) {
  v["moisture"]      = s.moisture;
  v["soilRaw"]       = s.raw;
  v["pump"]          = s.pump ? 1 : 0;
  v["state"]         = STATE_NAMES[s.st];
  v["mode"]          = MODE_NAMES[s.md];
  v["fault"]         = FAULT_NAMES[s.ft];
  v["heightReached"] = (bool)s.reached;
  v["plantStatus"]   = s.reached ? "Siap panen" : "Masa tumbuh";
  putFloat(v, "distanceCm", s.dist10);
  putFloat(v, "plantHeightCm", s.height10);
}

bool publishJson(const char* topic, JsonDocument& doc) {
  char out[768];
  size_t n = serializeJson(doc, out, sizeof(out));
  return mqtt.publish(topic, (const uint8_t*)out, n, false);
}

void publishEvent(const char* ev) {
  if (!mqtt.connected()) return;
  JsonDocument doc;
  doc["event"] = ev;
  doc["wateringCount"] = wateringCount;
  publishJson("v1/devices/me/telemetry", doc);
}

void bufferPush(const Sample& s) {
  buf[(bufHead + bufCount) % BUF_SIZE] = s;
  if (bufCount < BUF_SIZE) bufCount++;
  else bufHead = (bufHead + 1) % BUF_SIZE;
}

void flushBuffer() {
  int sent = 0;
  while (bufCount > 0 && sent < 10 && mqtt.connected()) {
    JsonDocument doc;
    doc["ts"] = buf[bufHead].ts;
    JsonObject v = doc["values"].to<JsonObject>();
    fillValues(v, buf[bufHead]);
    v["buffered"] = true;
    if (!publishJson("v1/devices/me/telemetry", doc)) break;
    bufHead = (bufHead + 1) % BUF_SIZE;
    bufCount--;
    sent++;
  }
  if (sent) Serial.printf("[BUFFER] %d data tertunda terkirim, sisa %d\n", sent, bufCount);
}

void sendTelemetry() {
  Sample s = currentSample();
  if (mqtt.connected()) {
    JsonDocument doc;
    JsonObject v = doc.to<JsonObject>();
    fillValues(v, s);
    v["sensorValid"]    = sensorValid;
    v["ultrasonicOk"]   = ultrasonicOk;
    v["buzzer"]         = buzzerActive;
    v["targetHeightCm"] = targetHeightCm;
    v["wateringCount"]  = wateringCount;
    v["rssi"]           = WiFi.RSSI();
    publishJson("v1/devices/me/telemetry", doc);
  } else if (timeSynced) {
    bufferPush(s);
  }
}

void publishClientAttributes() {
  JsonDocument doc;
  doc["firmwareVersion"]      = FW_VERSION;
  doc["activeLowThreshold"]   = lowThreshold;
  doc["activeHighThreshold"]  = highThreshold;
  doc["activeMaxPumpSec"]     = maxPumpSec;
  doc["activeCooldownSec"]    = cooldownSec;
  doc["activeMinRisePct"]     = minRisePct;
  doc["activeMountHeightCm"]  = mountHeightCm;
  doc["activeTargetHeightCm"] = targetHeightCm;
  doc["activeBuzzerSec"]      = buzzerSec;
  publishJson("v1/devices/me/attributes", doc);
}

void applySharedAttributes(JsonObjectConst a) {
  int lo = lowThreshold, hi = highThreshold, mp = maxPumpSec, cd = cooldownSec, mr = minRisePct;
  int mh = mountHeightCm, th = targetHeightCm, bz = buzzerSec;
  if (!a["lowThreshold"].isNull())   lo = a["lowThreshold"].as<int>();
  if (!a["highThreshold"].isNull())  hi = a["highThreshold"].as<int>();
  if (!a["maxPumpSec"].isNull())     mp = a["maxPumpSec"].as<int>();
  if (!a["cooldownSec"].isNull())    cd = a["cooldownSec"].as<int>();
  if (!a["minRisePct"].isNull())     mr = a["minRisePct"].as<int>();
  if (!a["mountHeightCm"].isNull())  mh = a["mountHeightCm"].as<int>();
  if (!a["targetHeightCm"].isNull()) th = a["targetHeightCm"].as<int>();
  if (!a["buzzerSec"].isNull())      bz = a["buzzerSec"].as<int>();

  // Target harus di bawah posisi sensor, sisakan >= 5 cm (HC-SR04 tidak akurat < 2-3 cm)
  bool ok = lo >= 5 && hi <= 95 && lo < hi && mp >= 5 && mp <= 600 && cd >= 0 && cd <= 3600 &&
            mr >= 1 && mr <= 50 && mh >= 10 && mh <= 300 && th >= 1 && th <= mh - 5 &&
            bz >= 1 && bz <= 600;
  if (ok) {
    bool targetChanged = th != targetHeightCm;
    lowThreshold = lo; highThreshold = hi; maxPumpSec = mp; cooldownSec = cd; minRisePct = mr;
    mountHeightCm = mh; targetHeightCm = th; buzzerSec = bz;
    Serial.printf("[CONFIG] low=%d high=%d maxPump=%ds cooldown=%ds minRise=%d mount=%dcm target=%dcm buzzer=%ds\n",
                  lo, hi, mp, cd, mr, mh, th, bz);
    if (targetChanged && heightReached) newGrowCycle("target tinggi diubah");
  } else {
    Serial.println("[CONFIG] nilai ditolak (di luar batas), parameter lama dipakai");
  }
  publishClientAttributes();
}

void handleRpc(const char* reqId, JsonDocument& req) {
  const char* method = req["method"] | "";
  JsonDocument resp;
  if (strcmp(method, "setMode") == 0) {
    const char* m = req["params"].is<const char*>() ? req["params"].as<const char*>()
                                                    : (req["params"]["mode"] | "");
    if (strcmp(m, "AUTO") == 0)     mode = MODE_AUTO;
    else if (strcmp(m, "ON") == 0)  mode = MODE_MANUAL_ON;
    else if (strcmp(m, "OFF") == 0) mode = MODE_MANUAL_OFF;
    else resp["error"] = "mode harus AUTO, ON, atau OFF";
    Serial.printf("[RPC] setMode %s\n", MODE_NAMES[mode]);
    lastControlMs = 0;
  } else if (strcmp(method, "resetFault") == 0) {
    resetFault();
    lastControlMs = 0;
  } else if (strcmp(method, "muteBuzzer") == 0) {
    buzzerActive = false;
    buzzerAck = true;
    stopBuzzerOutput();
    Serial.println("[RPC] buzzer dimatikan");
    publishEvent("BUZZER_MUTED");
  } else if (strcmp(method, "newCycle") == 0) {
    newGrowCycle("dari dashboard");
    lastControlMs = 0;
  } else if (strcmp(method, "getStatus") != 0) {
    resp["error"] = "method tidak dikenal";
  }
  resp["mode"] = MODE_NAMES[mode];
  resp["state"] = STATE_NAMES[state];
  resp["fault"] = FAULT_NAMES[fault];
  resp["moisture"] = moisture;
  resp["heightReached"] = heightReached;
  char topic[64];
  snprintf(topic, sizeof(topic), "v1/devices/me/rpc/response/%s", reqId);
  publishJson(topic, resp);
  lastTelemetryMs = 0;
}

void onMqttMessage(char* topic, byte* payload, unsigned int len) {
  JsonDocument doc;
  if (deserializeJson(doc, payload, len)) { Serial.println("[MQTT] payload bukan JSON, diabaikan"); return; }
  const char* rpcPrefix = "v1/devices/me/rpc/request/";
  if (strncmp(topic, rpcPrefix, strlen(rpcPrefix)) == 0) handleRpc(topic + strlen(rpcPrefix), doc);
  else if (strncmp(topic, "v1/devices/me/attributes/response/", 34) == 0) applySharedAttributes(doc["shared"].as<JsonObjectConst>());
  else if (strcmp(topic, "v1/devices/me/attributes") == 0) applySharedAttributes(doc.as<JsonObjectConst>());
}

// ---------- WiFi: log status + coba ulang ----------
unsigned long wifiStartMs = 0, lastWifiLogMs = 0;
bool wifiWasConnected = false;

void wifiStart() {
  int channel = (strcmp(WIFI_SSID, "Wokwi-GUEST") == 0) ? 6 : 0;   // Wokwi-GUEST di channel 6
  Serial.printf("[WiFi] menghubungkan ke \"%s\" ...\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS, channel);
  wifiStartMs = millis();
}

void wifiMaintain() {
  bool up = WiFi.status() == WL_CONNECTED;
  if (up && !wifiWasConnected) {
    Serial.printf("[WiFi] terhubung, IP %s, RSSI %d dBm\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else if (!up && wifiWasConnected) {
    Serial.println("[WiFi] terputus, mencoba lagi (kontrol lokal tetap berjalan)");
    wifiStartMs = millis();
  }
  wifiWasConnected = up;
  if (up) return;
  unsigned long now = millis();
  if (now - lastWifiLogMs >= 10000) {
    lastWifiLogMs = now;
    Serial.printf("[WiFi] belum terhubung (status=%d), %lu s\n", (int)WiFi.status(), (now - wifiStartMs) / 1000);
  }
  if (now - wifiStartMs >= 30000) {
    Serial.println("[WiFi] mulai ulang koneksi");
    WiFi.disconnect();
    wifiStart();
  }
}

void mqttMaintain() {
  if (mqtt.connected()) { mqtt.loop(); return; }
  if (WiFi.status() != WL_CONNECTED) return;
  if (lastMqttTryMs != 0 && millis() - lastMqttTryMs < MQTT_RETRY_MS) return;
  lastMqttTryMs = millis();
  Serial.printf("[MQTT] menghubungkan ke %s ...\n", TB_HOST);
  String clientId = "penyiram-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  if (mqtt.connect(clientId.c_str(), TB_TOKEN, nullptr)) {
    Serial.println("[MQTT] terhubung ke ThingsBoard");
    mqtt.subscribe("v1/devices/me/rpc/request/+");
    mqtt.subscribe("v1/devices/me/attributes");
    mqtt.subscribe("v1/devices/me/attributes/response/+");
    mqtt.publish("v1/devices/me/attributes/request/1",
                 "{\"sharedKeys\":\"lowThreshold,highThreshold,maxPumpSec,cooldownSec,minRisePct,mountHeightCm,targetHeightCm,buzzerSec\"}");
    publishClientAttributes();
    lastTelemetryMs = 0;
  } else {
    Serial.printf("[MQTT] gagal, rc=%d (cek token/host). Kontrol lokal tetap berjalan.\n", mqtt.state());
  }
}

// =====================================================================
// 8. SETUP & LOOP
// =====================================================================
void setup() {
  writeRelay(false);              // pompa dipastikan OFF paling awal
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_LED_GRN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  digitalWrite(PIN_LED_RED, LOW);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  Serial.begin(115200);
  Serial.println("\nPenyiram Tanaman Otomatis + Notifikasi Siap Panen v" FW_VERSION);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SOIL, ADC_11db);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiStart();                    // tidak menunggu: kontrol langsung berjalan
  configTime(0, 0, "pool.ntp.org", "time.google.com");

  mqtt.setServer(TB_HOST, TB_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(1024);
  mqtt.setSocketTimeout(5);
}

void loop() {
  unsigned long now = millis();

  if (!timeSynced && time(nullptr) > 1700000000) { timeSynced = true; Serial.println("[NTP] waktu tersinkron"); }

  wifiMaintain();
  mqttMaintain();

  if (lastControlMs == 0 || now - lastControlMs >= CONTROL_INTERVAL_MS) {
    lastControlMs = now;
    controlStep();
  }

  if (lastTelemetryMs == 0 || now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = now;
    sendTelemetry();
    Serial.printf("tanah=%d%% raw=%d jarak=%.1fcm tinggi=%.1fcm/%dcm tercapai=%d pompa=%d state=%s mode=%s fault=%s online=%d\n",
                  moisture, soilRaw, distanceCm, plantHeightCm, targetHeightCm, heightReached, pumpOn,
                  STATE_NAMES[state], MODE_NAMES[mode], FAULT_NAMES[fault], mqtt.connected());
  }

  if (mqtt.connected() && bufCount > 0) flushBuffer();

  updateBuzzer();

  // LED: hijau = online (padam = offline); merah = siap panen, berkedip = fault
  bool blink = (now / 400) % 2;
  digitalWrite(PIN_LED_GRN, mqtt.connected() ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, (state == ST_FAULT) ? (blink ? HIGH : LOW) : (heightReached ? HIGH : LOW));
  delay(10);
}
