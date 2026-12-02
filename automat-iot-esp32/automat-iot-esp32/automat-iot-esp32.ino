// AUTOMAT DO GIER ESP32
// Węzeł brzegowy SLOT_ESP32_01: gra + telemetria MQTT + zdalne sterowanie
// WYKORZYSTANIE AI: poprawki błędów, mechanizmy badawcze i generator CTR_DRBG.
// Fragmenty opracowane z pomocą AI oznaczono komentarzem [AI]. Cały kod został
// sprawdzony i przetestowany na urządzeniu.
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <MD_Parola.h>
#include <MD_MAX72xx.h>
#include <SPI.h>
#include "driver/rtc_io.h"
#include <esp_random.h>
#include "mbedtls/ctr_drbg.h"

enum RngSource { RNG_HW, RNG_DRBG };
#include <algorithm>
#include "secrets.h"

// KONFIGURACJA BADAŃ (przełączniki eksperymentów)

#define FW_VERSION "2.0-research"

const bool     USE_FAST_RECONNECT = true;    // kanał + BSSID z pamięci RTC
const bool     USE_STATIC_IP      = true;    // pominięcie DHCP
const bool     WIFI_MODEM_SLEEP   = true;    // modem sleep w czuwaniu "GRAJ"
const bool     USE_LIION_CURVE    = true;    // nieliniowa krzywa % zamiast liniowej
const bool     AUTOTEST_SERIAL_DUMP = false; // każde losowanie autotestu na Serial 
const bool     RNG_USE_DRBG     = true;      // generator w grze: true = CTR_DRBG (mbedTLS), false = esp_random()
const bool     AUTOTEST_COMPARE = true;      // autotest uruchamia kolejno oba generatory w tych samych warunkach

const uint32_t WIFI_TIMEOUT_MS      = 10000;
const uint32_t FAST_FALLBACK_MS     = 3000;  // po tym czasie rezygnacja z szybkiego łączenia
const uint32_t WIFI_RETRY_PERIOD_MS = 10000; // ponowna próba Wi-Fi/MQTT w trybie offline
const uint32_t RETAINED_WAIT_MS     = 500;   // czas na odbiór komend retained
const uint16_t MQTT_KEEPALIVE_S     = 15;    // LWT po ok. 1,5 * keep-alive
const uint16_t MQTT_BUFFER_SIZE     = 1024;

IPAddress STATIC_IP(192, 168, 1, 46);
IPAddress GATEWAY  (192, 168, 1, 1);
IPAddress SUBNET   (255, 255, 255, 0);
IPAddress DNS_SRV  (192, 168, 1, 1);


// IDENTYFIKATOR I TEMATY MQTT

const char* DEVICE_ID = "SLOT_ESP32_01";

char topicTelemetry[64];   // automat/<ID>/telemetry
char topicStatus[64];      // automat/<ID>/status (LWT)
char topicCmdAll[64];      // automat/<ID>/cmd/#
char topicCmdBrightness[64];
char topicCmdLock[64];
char topicCmdAutotest[64];
char topicCmdRtt[64];
char topicAck[64];         // automat/<ID>/ack
char topicTest[64];        // automat/<ID>/test  (wyniki autotestu i RTT)
char topicPing[64];        // automat/<ID>/ping  (RTT przez Node-RED)
char topicEcho[64];        // automat/<ID>/echo  (odpowiedź RTT)

void buildTopics() {
  snprintf(topicTelemetry,     64, "automat/%s/telemetry", DEVICE_ID);
  snprintf(topicStatus,        64, "automat/%s/status", DEVICE_ID);
  snprintf(topicCmdAll,        64, "automat/%s/cmd/#", DEVICE_ID);
  snprintf(topicCmdBrightness, 64, "automat/%s/cmd/brightness", DEVICE_ID);
  snprintf(topicCmdLock,       64, "automat/%s/cmd/lock", DEVICE_ID);
  snprintf(topicCmdAutotest,   64, "automat/%s/cmd/autotest", DEVICE_ID);
  snprintf(topicCmdRtt,        64, "automat/%s/cmd/rtt", DEVICE_ID);
  snprintf(topicAck,           64, "automat/%s/ack", DEVICE_ID);
  snprintf(topicTest,          64, "automat/%s/test", DEVICE_ID);
  snprintf(topicPing,          64, "automat/%s/ping", DEVICE_ID);
  snprintf(topicEcho,          64, "automat/%s/echo", DEVICE_ID);
}


// PAMIĘĆ RTC (przetrwa Deep Sleep, kasowana przy odłączeniu zasilania)

RTC_DATA_ATTR bool     rtcLocked      = false;
RTC_DATA_ATTR uint8_t  rtcBrightness  = 2;
RTC_DATA_ATTR uint32_t rtcSeq         = 0;   // numer pakietu telemetrii (wykrywanie strat)
RTC_DATA_ATTR uint32_t rtcBootCount   = 0;
RTC_DATA_ATTR bool     rtcWifiValid   = false;
RTC_DATA_ATTR uint8_t  rtcWifiChannel = 0;
RTC_DATA_ATTR uint8_t  rtcBssid[6]    = {0};


// CZAS UŚPIENIA (RTC TIMER)

#define uS_TO_S_FACTOR 1000000ULL
#define HEARTBEAT_INTERVAL_S (6ULL * 3600ULL) 


// PINY I SPRZĘT

#define HARDWARE_TYPE MD_MAX72XX::FC16_HW
#define MAX_DEVICES 3

#define CLK_PIN    18
#define DATA_PIN   23
#define CS_PIN     5
#define BUTTON_PIN 4
// true  = styk przycisku zwiera GPIO4 do GND (pull-up, aktywny stan LOW)
// false = styk zwiera GPIO4 do 3,3 V (zewnętrzny pull-down, aktywny stan HIGH)
#define BUTTON_ACTIVE_LOW false
#define BTN_PRESSED  (BUTTON_ACTIVE_LOW ? LOW : HIGH)
#define BTN_RELEASED (BUTTON_ACTIVE_LOW ? HIGH : LOW)
#define BUZZER_PIN 25
#define LED_PIN    16   // podświetlenie przycisku Arcade
#define VBAT_PIN   34   // ADC1_CH6, dzielnik 2 x 10 kOhm (1:2)

const float VBAT_DIVIDER = 2.0;  
const float VBAT_CAL     = 1.0;
const bool  VBAT_DEBUG   = true;   // wypisuje rozrzut próbek ADC na Serial

#define IDLE_TIMEOUT 15000

MD_Parola myDisplay = MD_Parola(HARDWARE_TYPE, CS_PIN, MAX_DEVICES);
WiFiClient espClient;
PubSubClient mqttClient(espClient);


// ZMIENNE STANU

char tekstyBufor[16];
unsigned long lastActivityTime = 0;
unsigned long lastWifiAttempt  = 0;
bool isMachineLocked = false;
int  currentBrightness = 2;
bool inGame = false;   
int  lastButtonState = LOW;

const char* wakeCauseStr = "POWERON";
uint32_t tWifiMs = 0;       // czas zestawienia Wi-Fi [ms]
uint32_t tMqttMs = 0;       // czas zestawienia sesji MQTT [ms]
uint32_t tReadyMs = 0;      // czas od startu aplikacji do gotowości [ms]
bool     wifiFastUsed = false;
bool     firstTelemetryInSession = true;

// komendy odłożone do wykonania w loop()
uint32_t pendingAutotest = 0;
uint16_t pendingRttCount = 0;
bool     pendingRttViaNodeRed = false;

// stan testu RTT
char     rttToken[24];
volatile bool rttGot = false;
uint32_t rttEndUs = 0;


// POMOCNICZE

void showText(const char* txt) {
  strncpy(tekstyBufor, txt, sizeof(tekstyBufor) - 1);
  tekstyBufor[sizeof(tekstyBufor) - 1] = '\0';
  myDisplay.displayText(tekstyBufor, PA_CENTER, 0, 0, PA_PRINT, PA_PRINT);
  myDisplay.displayAnimate();
}

void showIdleScreen() {
  digitalWrite(LED_PIN, isMachineLocked ? LOW : HIGH);
  showText(isMachineLocked ? "BLOK" : "GRAJ");
}

void beep(uint16_t ms) {
  digitalWrite(BUZZER_PIN, HIGH); delay(ms); digitalWrite(BUZZER_PIN, LOW);
}

// [AI] Sekcja generatorów (CTR_DRBG, losowanie z odrzucaniem).
// ==========================================
// GENERATORY LICZB LOSOWYCH
// RNG_HW   - sprzętowy generator ESP32 (esp_random()); liczby prawdziwie losowe,
//            gdy aktywny jest tor RF (Wi-Fi).
// RNG_DRBG - deterministyczny generator kryptograficzny CTR_DRBG (AES-256, NIST SP 800-90A)
//            z biblioteki mbedTLS, inicjowany (i okresowo odświeżany) entropią sprzętową.
//            Wprowadzony po wykryciu w autotestach odchylenia rozkładu na bębnie 2.
// ==========================================

mbedtls_ctr_drbg_context drbg;
bool     drbgReady = false;
bool     drbgFailed = false;
uint32_t drbgBuf[16];
uint8_t  drbgIdx = 16;

// Źródło entropii dla CTR_DRBG: sprzętowy generator ESP32
static int hwEntropy(void* ctx, unsigned char* buf, size_t len) {
  (void)ctx;
  esp_fill_random(buf, len);
  return 0;
}

bool initDrbg() {
  if (drbgReady) return true;
  if (drbgFailed) return false;
  const char* pers = "SLOT_ESP32_RNG";  // ciąg personalizacji (wyróżnia instancję generatora)
  mbedtls_ctr_drbg_init(&drbg);
  int rc = mbedtls_ctr_drbg_seed(&drbg, hwEntropy, nullptr,
                                 (const unsigned char*)pers, strlen(pers));
  if (rc != 0) {
    Serial.printf("[RNG] Błąd inicjalizacji CTR_DRBG (%d) - używam esp_random()\n", rc);
    drbgFailed = true;
    return false;
  }
  drbgReady = true;
  Serial.println("[RNG] CTR_DRBG zainicjowany entropią sprzętową.");
  return true;
}

uint32_t rawRandom(RngSource src) {
  if (src == RNG_DRBG && initDrbg()) {
    if (drbgIdx >= 16) {  // bufor 64 bajtów - mniej wywołań AES
      if (mbedtls_ctr_drbg_random(&drbg, (unsigned char*)drbgBuf, sizeof(drbgBuf)) != 0) {
        return esp_random();
      }
      drbgIdx = 0;
    }
    return drbgBuf[drbgIdx++];
  }
  return esp_random();
}

const char* rngName(RngSource src) {
  return (src == RNG_DRBG && drbgReady) ? "drbg" : "hw";
}

// Losowanie symbolu 1..7 z odrzucaniem (brak obciążenia modulo)
int drawSymbol(RngSource src) {
  const uint32_t limit = UINT32_MAX - (UINT32_MAX % 7);
  uint32_t r;
  do { r = rawRandom(src); } while (r >= limit);
  return 1 + (int)(r % 7);
}

int drawSymbol() {
  return drawSymbol(RNG_USE_DRBG ? RNG_DRBG : RNG_HW);
}

// [AI] Kasowanie wiadomości retained (pusty payload z flagą retain)
void clearRetained(const char* topic) {
  mqttClient.publish(topic, (const uint8_t*)"", 0, true);
}

// [AI] Potwierdzenia komend.
void publishAck(const char* cmd, int value) {
  if (!mqttClient.connected()) return;
  char buf[128];
  snprintf(buf, sizeof(buf),
           "{\"device_id\":\"%s\",\"cmd\":\"%s\",\"value\":%d,\"uptime_ms\":%lu}",
           DEVICE_ID, cmd, value, millis());
  mqttClient.publish(topicAck, buf);
}

// ODBIÓR KOMEND (MQTT CALLBACK)

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  // Echo RTT obsługujemy najpierw i bez logowania, żeby nie zawyżać pomiaru
  if (strcmp(topic, topicEcho) == 0) {
    if (length == strlen(rttToken) && memcmp(payload, rttToken, length) == 0) {
      rttEndUs = micros();
      rttGot = true;
    }
    return;
  }

  char msg[64];
  unsigned int n = length < sizeof(msg) - 1 ? length : sizeof(msg) - 1;
  memcpy(msg, payload, n);
  msg[n] = '\0';

  Serial.printf("[CMD] Odebrano [%s]: %s\n", topic, msg);

  if (length == 0) return; // skasowana wiadomość retained - ignorujemy

  if (strcmp(topic, topicCmdBrightness) == 0) {
    currentBrightness = constrain(atoi(msg), 0, 15);
    rtcBrightness = currentBrightness;
    myDisplay.setIntensity(currentBrightness);
    // [AI] Poprawka błędu wygaszania ekranu przy zmianie jasności.
    // Bezpośredni zapis rejestru jasności we wszystkich układach MAX7219
    myDisplay.getGraphicObject()->control(MD_MAX72XX::INTENSITY, currentBrightness);
    // Odświeżenie ekranu przez ponowne ustawienie tekstu. Samo displayAnimate() przechodziło do fazy wyjścia efektu PA_PRINT i czyściło matrycę.
    if (!inGame) showIdleScreen();
    Serial.printf("[CMD] Nowa jasność matrycy: %d\n", currentBrightness);
    publishAck("brightness", currentBrightness);
  }
  else if (strcmp(topic, topicCmdLock) == 0) {
    isMachineLocked = (strcmp(msg, "1") == 0 || strcmp(msg, "true") == 0);
    rtcLocked = isMachineLocked;
    Serial.println(isMachineLocked ? "[CMD] Automat ZABLOKOWANY zdalnie."
                                   : "[CMD] Automat ODBLOKOWANY.");
    if (!inGame) showIdleScreen();  // ekran po grze i tak uwzględni nowy stan
    publishAck("lock", isMachineLocked ? 1 : 0);
  }
  else if (strcmp(topic, topicCmdAutotest) == 0) {
    // payload: liczba losowań, np. "10000"
    pendingAutotest = (uint32_t)strtoul(msg, nullptr, 10);
    clearRetained(topicCmdAutotest); // zabezpieczenie przed ponownym uruchomieniem po wybudzeniu
  }
  else if (strcmp(topic, topicCmdRtt) == 0) {
    // payload: "N" (echo przez broker) lub "N,nodered" (echo przez Node-RED)
    pendingRttCount = (uint16_t)constrain(atoi(msg), 1, 50);
    pendingRttViaNodeRed = (strstr(msg, "nodered") != nullptr);
    clearRetained(topicCmdRtt);
  }

  lastActivityTime = millis();
}


// WI-FI

// [AI] Szybkie łączenie (kanał + BSSID z pamięci RTC), stały IP, pomiar czasów łączenia.
bool connectWiFi(uint32_t timeoutMs) {
  if (WiFi.status() == WL_CONNECTED) return true;

  Serial.printf("[WIFI] Łączenie z siecią: %s\n", WIFI_SSID);
  uint32_t t0 = millis();
  lastWifiAttempt = t0;

  WiFi.persistent(false);     // bez zapisu konfiguracji do flash przy każdym starcie
  WiFi.mode(WIFI_STA);
  if (USE_STATIC_IP) WiFi.config(STATIC_IP, GATEWAY, SUBNET, DNS_SRV);

  bool fast = USE_FAST_RECONNECT && rtcWifiValid;
  if (fast) WiFi.begin(WIFI_SSID, WIFI_PASS, rtcWifiChannel, rtcBssid);
  else      WiFi.begin(WIFI_SSID, WIFI_PASS);

  while (WiFi.status() != WL_CONNECTED && millis() - t0 < timeoutMs) {
    delay(10);
    if (fast && millis() - t0 > FAST_FALLBACK_MS) {
      Serial.println("[WIFI] Szybkie łączenie nieudane - pełne skanowanie.");
      rtcWifiValid = false;
      fast = false;
      WiFi.disconnect();
      delay(50);
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WIFI] Błąd połączenia (timeout) - praca w trybie lokalnym.");
    return false;
  }

  tWifiMs = millis() - t0;
  wifiFastUsed = fast;
  rtcWifiChannel = WiFi.channel();
  memcpy(rtcBssid, WiFi.BSSID(), 6);
  rtcWifiValid = true;
  WiFi.setSleep(WIFI_MODEM_SLEEP);

  Serial.printf("[WIFI] Połączono w %lu ms (%s), IP: %s, RSSI: %d dBm, kanał: %d\n",
                (unsigned long)tWifiMs, fast ? "szybko" : "pełne", WiFi.localIP().toString().c_str(),
                WiFi.RSSI(), rtcWifiChannel);
  return true;
}


// MQTT

// [AI] Obsługa ruchu MQTT przez zadany czas (odbiór komend retained, SUBACK, PINGRESP)
void pumpMqtt(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    mqttClient.loop();
    delay(5);
  }
}

bool connectMQTT(bool subscribeCommands) {
  if (WiFi.status() != WL_CONNECTED) return false;
  if (mqttClient.connected()) return true;

  Serial.printf("[MQTT] Łączenie z brokerem %s...", MQTT_SERVER);
  uint32_t t0 = millis();

  // LWT: temat status, QoS 1, retain, treść "OFFLINE"
  if (!mqttClient.connect(DEVICE_ID, MQTT_USER, MQTT_PASS, topicStatus, 1, true, "OFFLINE")) {
    Serial.printf(" BŁĄD, rc=%d\n", mqttClient.state());
    return false;
  }

  tMqttMs = millis() - t0;
  Serial.printf(" POŁĄCZONO w %lu ms\n", (unsigned long)tMqttMs);
  mqttClient.publish(topicStatus, "ONLINE", true);

  if (subscribeCommands) {
    mqttClient.subscribe(topicCmdAll, 1);
    // Odbiór zachowanych komend (blokada, jasność) zanim gracz może zagrać
    pumpMqtt(RETAINED_WAIT_MS);
  }
  return true;
}

// [AI] Próba odzyskania łączności w trakcie pracy (bez blokowania przy każdej grze)
void ensureConnectivity() {
  if (WiFi.status() == WL_CONNECTED && mqttClient.connected()) return;
  if (millis() - lastWifiAttempt < WIFI_RETRY_PERIOD_MS) return;
  lastWifiAttempt = millis();
  if (WiFi.status() != WL_CONNECTED && !connectWiFi(3000)) return;
  connectMQTT(true);
}

void sendTelemetry(int w1, int w2, int w3, const char* status, float vBat, int pct) {
  ensureConnectivity();
  rtcSeq++;  // numer nadawany każdej próbie - luki w bazie = utracone pakiety

  if (!mqttClient.connected()) {
    Serial.printf("[MQTT] Brak połączenia - pominięto pakiet seq=%lu\n", (unsigned long)rtcSeq);
    return;
  }

  JsonDocument doc;
  doc["device_id"]   = DEVICE_ID;
  doc["w1"]          = w1;
  doc["w2"]          = w2;
  doc["w3"]          = w3;
  doc["status"]      = status;
  doc["v_batt"]      = round(vBat * 100.0) / 100.0;
  doc["battery_pct"] = pct;
  doc["rssi"]        = WiFi.RSSI();
  doc["seq"]         = rtcSeq;
  doc["boot"]        = rtcBootCount;
  doc["wake"]        = wakeCauseStr;
  doc["first"]       = firstTelemetryInSession ? 1 : 0;  // 1 = pierwszy pakiet po wybudzeniu
  doc["t_wifi_ms"]   = tWifiMs;
  doc["t_mqtt_ms"]   = tMqttMs;
  doc["t_ready_ms"]  = tReadyMs;
  doc["wifi_fast"]   = wifiFastUsed ? 1 : 0;
  doc["uptime_ms"]   = millis();
  doc["fw"]          = FW_VERSION;

  char jsonBuffer[512];
  serializeJson(doc, jsonBuffer);
  Serial.printf("[MQTT] Telemetria: %s\n", jsonBuffer);

  if (mqttClient.publish(topicTelemetry, jsonBuffer)) {
    Serial.println("[MQTT] Wysłano.");
    firstTelemetryInSession = false;
    mqttClient.loop();
  } else {
    Serial.println("[MQTT] Błąd publikacji.");
  }
}


// POMIAR NAPIĘCIA AKUMULATORA

// [AI] Pomiar z kalibracją eFuse i średnią ucinaną z 64 próbek.
float readBatteryVoltage() {
  // 64 próbki, odrzucenie 16 najniższych i 16 najwyższych (średnia ucinana).
  // Odporna na pojedyncze zakłócenia od impulsów prądu Wi-Fi i multipleksowania matryc.
  const int samples = 64;
  const int trim = 16;
  uint16_t mv[samples];
  analogReadMilliVolts(VBAT_PIN); // pierwszy odczyt odrzucony
  for (int i = 0; i < samples; i++) {
    mv[i] = analogReadMilliVolts(VBAT_PIN);
    delayMicroseconds(300);
  }
  std::sort(mv, mv + samples);
  uint32_t sumMv = 0;
  for (int i = trim; i < samples - trim; i++) sumMv += mv[i];
  float vPin = (sumMv / (float)(samples - 2 * trim)) / 1000.0;
  float vBat = vPin * VBAT_DIVIDER * VBAT_CAL;

  if (VBAT_DEBUG) {
    uint32_t all = 0;
    for (int i = 0; i < samples; i++) all += mv[i];
    Serial.printf("[ADC] pin: min %u | mediana %u | max %u | srednia %lu | ucinana %.0f mV -> aku %.3f V\n",
                  mv[0], mv[samples / 2], mv[samples - 1], (unsigned long)(all / samples),
                  vPin * 1000.0, vBat);
  }
  return vBat;
}

// [AI] Przybliżona charakterystyka napięcia spoczynkowego ogniwa Li-ion [V -> %]
const float LIION_V[]   = {3.30, 3.60, 3.70, 3.75, 3.80, 3.85, 3.90, 4.00, 4.10, 4.20};
const int   LIION_PCT[] = {   0,    5,   12,   22,   35,   50,   62,   80,   92,  100};
const int   LIION_N     = sizeof(LIION_V) / sizeof(LIION_V[0]);

int calculateBatteryPercentage(float v) {
  if (!USE_LIION_CURVE) {
    if (v >= 4.20) return 100;
    if (v <= 3.30) return 0;
    return (int)((v - 3.30) / (4.20 - 3.30) * 100.0);
  }
  if (v <= LIION_V[0]) return 0;
  if (v >= LIION_V[LIION_N - 1]) return 100;
  for (int i = 1; i < LIION_N; i++) {
    if (v < LIION_V[i]) {
      float f = (v - LIION_V[i - 1]) / (LIION_V[i] - LIION_V[i - 1]);
      return (int)(LIION_PCT[i - 1] + f * (LIION_PCT[i] - LIION_PCT[i - 1]));
    }
  }
  return 100;
}

// [AI] Autotest generatora

// TRYB AUTOTESTU GENERATORA LOSOWEGO

void runAutotest(uint32_t n, RngSource src) {
  if (src == RNG_DRBG) initDrbg();
  Serial.printf("\n[TEST] Autotest RNG (%s): %lu losowań\n", rngName(src), (unsigned long)n);
  inGame = true;
  showText("TEST");

  uint32_t counts[3][7] = {{0}};
  uint32_t wins = 0;
  uint32_t t0 = millis();

  if (AUTOTEST_SERIAL_DUMP) Serial.println("AUTOTEST_BEGIN;i;w1;w2;w3");
  for (uint32_t i = 0; i < n; i++) {
    int w1 = drawSymbol(src), w2 = drawSymbol(src), w3 = drawSymbol(src);
    counts[0][w1 - 1]++; counts[1][w2 - 1]++; counts[2][w3 - 1]++;
    if (w1 == w2 && w2 == w3) wins++;
    if (AUTOTEST_SERIAL_DUMP) Serial.printf("D;%lu;%d;%d;%d\n", (unsigned long)i, w1, w2, w3);
    if (i % 200 == 0) mqttClient.loop();  // podtrzymanie sesji MQTT
  }
  if (AUTOTEST_SERIAL_DUMP) Serial.println("AUTOTEST_END");

  JsonDocument doc;
  doc["device_id"] = DEVICE_ID;
  doc["test"]      = "rng";
  doc["gen"]       = rngName(src);
  doc["n"]         = n;
  doc["wins"]      = wins;
  doc["win_rate"]  = n ? (double)wins / n : 0.0;
  doc["expected"]  = 1.0 / 49.0;
  doc["dur_ms"]    = millis() - t0;
  JsonArray drums = doc["counts"].to<JsonArray>();
  for (int d = 0; d < 3; d++) {
    JsonArray a = drums.add<JsonArray>();
    for (int s = 0; s < 7; s++) a.add(counts[d][s]);
  }
  char buf[768];
  serializeJson(doc, buf);
  Serial.printf("[TEST] Wynik: %s\n", buf);
  if (mqttClient.connected()) mqttClient.publish(topicTest, buf);

  inGame = false;
  showIdleScreen();
  lastActivityTime = millis();
}

// [AI] Test RTT

// TEST OPÓŹNIENIA RTT (Round-Trip Time)

void runRttTest(uint16_t n, bool viaNodeRed) {
  if (!mqttClient.connected()) return;
  Serial.printf("\n[TEST] RTT: %u prób, ścieżka: %s\n", n, viaNodeRed ? "Node-RED" : "broker");
  inGame = true;
  showText("RTT");

  mqttClient.subscribe(topicEcho, 0);
  pumpMqtt(200);  // czas na SUBACK

  const char* pubTopic = viaNodeRed ? topicPing : topicEcho;
  uint32_t samples[50];
  uint16_t ok = 0, lost = 0;

  for (uint16_t i = 0; i < n; i++) {
    snprintf(rttToken, sizeof(rttToken), "%lu-%u", (unsigned long)rtcBootCount, i);
    rttGot = false;
    uint32_t t0 = micros();
    mqttClient.publish(pubTopic, rttToken);
    while (!rttGot && micros() - t0 < 2000000UL) mqttClient.loop();
    if (rttGot) samples[ok++] = rttEndUs - t0;
    else lost++;
    delay(100);
  }
  rttToken[0] = '\0';
  mqttClient.unsubscribe(topicEcho);

  uint32_t mn = UINT32_MAX, mx = 0; double sum = 0, sum2 = 0;
  for (uint16_t i = 0; i < ok; i++) {
    mn = min(mn, samples[i]); mx = max(mx, samples[i]);
    sum += samples[i]; sum2 += (double)samples[i] * samples[i];
  }
  double avg = ok ? sum / ok : 0;
  double var = ok > 1 ? (sum2 - ok * avg * avg) / (ok - 1) : 0;
  double sd  = var > 0 ? sqrt(var) : 0;

  JsonDocument doc;
  doc["device_id"] = DEVICE_ID;
  doc["test"]      = viaNodeRed ? "rtt_nodered" : "rtt_broker";
  doc["n"]         = n;
  doc["ok"]        = ok;
  doc["lost"]      = lost;
  doc["rssi"]      = WiFi.RSSI();
  doc["min_us"]    = ok ? mn : 0;
  doc["avg_us"]    = (uint32_t)avg;
  doc["max_us"]    = mx;
  doc["sd_us"]     = (uint32_t)sd;
  JsonArray arr = doc["samples_us"].to<JsonArray>();
  for (uint16_t i = 0; i < ok; i++) arr.add(samples[i]);
  char buf[1024];
  serializeJson(doc, buf);
  Serial.printf("[TEST] Wynik RTT: %s\n", buf);
  mqttClient.publish(topicTest, buf);

  inGame = false;
  showIdleScreen();
  lastActivityTime = millis();
}


// DEEP SLEEP

void goDeepSleep(bool silent = false) {
  Serial.println("\n[SYSTEM] Przechodzenie w tryb Deep Sleep...");

  // [AI] Druga sesja z testamentem "DEEP SLEEP" - poprawka błędu OFFLINE zamiast DEEP SLEEP.
  // Ogłoszenie uśpienia odporne na utratę pakietu DISCONNECT.

  if (mqttClient.connected()) {
    pumpMqtt(300);
    mqttClient.disconnect();
    delay(100);
  }
  if (WiFi.status() == WL_CONNECTED &&
      mqttClient.connect(DEVICE_ID, MQTT_USER, MQTT_PASS, topicStatus, 1, true, "DEEP SLEEP")) {
    mqttClient.publish(topicStatus, "DEEP SLEEP", true);
    pumpMqtt(200);
    mqttClient.disconnect();
    delay(300);               // czas na wysłanie DISCONNECT z bufora lwIP
  }

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  digitalWrite(LED_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);
  myDisplay.displayClear();
  myDisplay.displayShutdown(true);

  if (!silent) { beep(50); delay(50); beep(50); }

  // EXT0 utrzymuje zasilanie domeny RTC, więc rezystory RTC działają w uśpieniu
  if (BUTTON_ACTIVE_LOW) {
    rtc_gpio_pullup_en((gpio_num_t)BUTTON_PIN);
    rtc_gpio_pulldown_dis((gpio_num_t)BUTTON_PIN);
  }
  esp_sleep_enable_ext0_wakeup((gpio_num_t)BUTTON_PIN, BUTTON_ACTIVE_LOW ? 0 : 1);
  esp_sleep_enable_timer_wakeup(HEARTBEAT_INTERVAL_S * uS_TO_S_FACTOR);
  Serial.flush();
  esp_deep_sleep_start();
}


// SETUP

void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_PIN, BUTTON_ACTIVE_LOW ? INPUT_PULLUP : INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  analogReadResolution(12);
  analogSetPinAttenuation(VBAT_PIN, ADC_11db);

  buildTopics();
  rtcBootCount++;

  // [AI] Stan blokady/jasności z pamięci RTC + oczekiwanie na komendy retained.
  // Stan sprzed uśpienia (po zaniku zasilania: wartości domyślne do czasu odbioru retained)

  isMachineLocked   = rtcLocked;
  currentBrightness = rtcBrightness;

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setKeepAlive(MQTT_KEEPALIVE_S);
  mqttClient.setBufferSize(MQTT_BUFFER_SIZE);

  esp_sleep_wakeup_cause_t wakeup = esp_sleep_get_wakeup_cause();

  // ---------- SCENARIUSZ A: ciche wybudzenie czasowe (HEARTBEAT) ----------

  if (wakeup == ESP_SLEEP_WAKEUP_TIMER) {
    wakeCauseStr = "TIMER";
    Serial.println("\n[RTC TIMER] Cykliczne wybudzenie serwisowe...");

    digitalWrite(LED_PIN, LOW);
    myDisplay.begin();
    myDisplay.displayShutdown(true);

    // Pomiar przed włączeniem Wi-Fi = napięcie przy minimalnym obciążeniu
    float vBat = readBatteryVoltage();
    int percent = calculateBatteryPercentage(vBat);

    if (connectWiFi(WIFI_TIMEOUT_MS)) connectMQTT(false);
    tReadyMs = millis();
    sendTelemetry(0, 0, 0, "HEARTBEAT", vBat, percent);
    goDeepSleep(true);
  }

  // ---------- SCENARIUSZ B: przycisk lub włączenie zasilania ----------
  
  wakeCauseStr = (wakeup == ESP_SLEEP_WAKEUP_EXT0) ? "BUTTON" : "POWERON";

  Serial.println("\n==========================================");
  Serial.println("   AUTOMAT DO GIER ESP32 - START SYSTEMU   ");
  Serial.printf ("   FW %s | boot #%lu | wake: %s\n", FW_VERSION,
                 (unsigned long)rtcBootCount, wakeCauseStr);
  Serial.println("==========================================");

  myDisplay.begin();
  myDisplay.setIntensity(currentBrightness);
  myDisplay.displayClear();
  showIdleScreen();

  float vBat = readBatteryVoltage();
  int percent = calculateBatteryPercentage(vBat);
  Serial.printf("[TELEMETRIA] Napięcie aku: %.2f V (%d%%)\n", vBat, percent);

  mqttClient.setCallback(mqttCallback);
  if (connectWiFi(WIFI_TIMEOUT_MS)) connectMQTT(true);
  tReadyMs = millis();
  Serial.printf("[SYSTEM] Gotowy po %lu ms od startu aplikacji\n", (unsigned long)tReadyMs);

  showIdleScreen();  // stan mógł się zmienić po odbiorze komend retained

  // [AI] Start gry na zboczu przycisku.
  // Naciśnięcie, które wybudziło układ, nie uruchamia gry (start na zboczu)

  lastButtonState = digitalRead(BUTTON_PIN);
  lastActivityTime = millis();
}


// ROZGRYWKA

void playGame() {
  inGame = true;
  Serial.println("\n[GRA] Naciśnięto przycisk START! Losowanie...");

  // 1. Animacja losowania
  for (int i = 0; i < 15; i++) {
    snprintf(tekstyBufor, sizeof(tekstyBufor), "%d %d %d",
             drawSymbol(), drawSymbol(), drawSymbol());
    myDisplay.displayText(tekstyBufor, PA_CENTER, 0, 0, PA_PRINT, PA_PRINT);
    myDisplay.displayAnimate();
    beep(20);
    delay(60);
  }

  // 2. Wynik
  int w1 = drawSymbol(), w2 = drawSymbol(), w3 = drawSymbol();
  snprintf(tekstyBufor, sizeof(tekstyBufor), "%d %d %d", w1, w2, w3);
  myDisplay.displayText(tekstyBufor, PA_CENTER, 0, 0, PA_PRINT, PA_PRINT);
  myDisplay.displayAnimate();

  // 3. Telemetria (pomiar pod obciążeniem: Wi-Fi + matryce)
  float vBat = readBatteryVoltage();
  int percent = calculateBatteryPercentage(vBat);
  bool isWin = (w1 == w2 && w2 == w3);
  const char* statusStr = isWin ? "WIN" : "LOSE";
  Serial.printf("[GRA] Wynik: %s | %s | Aku: %.2f V (%d%%)\n",
                tekstyBufor, statusStr, vBat, percent);

  sendTelemetry(w1, w2, w3, statusStr, vBat, percent);

  // 4. Sygnalizacja wyniku
  if (isWin) {
    Serial.println("[GRA] WYGRANA!");
    delay(500);
    showText("WIN!");
    for (int j = 0; j < 3; j++) { beep(100); delay(50); }
    beep(400);
    delay(2000);
  } else {
    beep(300);
    delay(1500);
  }

  inGame = false;
  showIdleScreen();
  lastActivityTime = millis();
}


// PĘTLA GŁÓWNA

void loop() {
  if (mqttClient.connected()) mqttClient.loop();
  else ensureConnectivity();

  // Komendy testowe odłożone z callbacku
  if (pendingAutotest) {
    uint32_t n = pendingAutotest; pendingAutotest = 0;
    if (AUTOTEST_COMPARE) {           // oba generatory jeden po drugim, te same warunki
      runAutotest(n, RNG_HW);
      runAutotest(n, RNG_DRBG);
    } else {
      runAutotest(n, RNG_USE_DRBG ? RNG_DRBG : RNG_HW);
    }
  }
  if (pendingRttCount) { uint16_t n = pendingRttCount; pendingRttCount = 0;
                         runRttTest(n, pendingRttViaNodeRed); }

  // Wykrywanie zbocza narastającego przycisku (z prostym debounce)
  int btn = digitalRead(BUTTON_PIN);
  if (btn == BTN_PRESSED && lastButtonState == BTN_RELEASED) {
    delay(20);
    if (digitalRead(BUTTON_PIN) == BTN_PRESSED) {
      if (isMachineLocked) {
        Serial.println("\n[GRA] Próba uruchomienia zablokowanego automatu!");
        beep(80);
        lastActivityTime = millis();
      } else {
        playGame();
      }
    }
  }
  lastButtonState = digitalRead(BUTTON_PIN);

  if (millis() - lastActivityTime > IDLE_TIMEOUT) {
    goDeepSleep(false);
  }
}