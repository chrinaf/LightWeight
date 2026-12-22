/*
 * ============================================================================
 *  Griffkraft-/Zugkraft-Trainer — ESP32 Firmware
 * ============================================================================
 *OLED – SDA	(DIN) => 8
 *OLED – SCL (CLK) => 9
 *HX711 – DOUT / DT	=>	0
 *HX711 – SCK	=>	1
 *Drehencoder – A / CLK	=>	4
 *Drehencoder – B / DT	=>	5
 *Drehencoder – Taster / SW	=>	6
 *WS2812 NeoPixel – DIN	=>	7
 *Piezo-Buzzer	=>	21 


 * Hardware:
 *    - SSD1327 128x128 OLED Display (I2C, Pins 9=SCL, 8=SDA)
 *    - HX711 Wägezellen-Verstärker (misst die gezogene/gehaltene Kraft)
 *    - Drehencoder mit Taster (Menünavigation)
 *    - 4x WS2812 NeoPixel LEDs (visuelles Feedback)
 *    - Passiver Piezo-Buzzer
 *    - WiFi (NTP-Zeitsynchronisation für Leaderboard-Zeitstempel)
 *
 *  Kurzüberblick:
 *    Das Gerät führt ein isometrisches Halte-Training durch: Der Nutzer zieht
 *    ein Zielgewicht auf der Wägezelle und hält es für eine konfigurierte
 *    Dauer, über mehrere Sätze mit Pausen dazwischen. Ein separater
 *    "Leistungstest"-Modus zeichnet einen 12,8s-Maximalkraftzug auf und
 *    speichert einen Leaderboard-Eintrag.
 *
 *  Timing-Modell (siehe Kommentare bei updateTrainingLogic()):
 *    Alle Countdowns basieren auf der Differenz aufeinanderfolgender
 *    millis()-Aufrufe ("Delta-Zeit"), NICHT auf gezählten Loop-Durchläufen
 *    oder delay(). Dadurch bleiben sie exakt, auch wenn einzelne
 *    Loop-Durchläufe mal länger dauern (z.B. während das Display neu
 *    gezeichnet wird oder Flash geschrieben wird).
 *
 *  Änderungen in dieser Überarbeitung sind mit "[FIX]" bzw. "[OPTIMIZATION]"
 *  markiert, damit sie sich leicht wiederfinden lassen (z.B. per Suche).
 * ============================================================================
 */

#include <Arduino.h>
#include <cstring>
#include <U8g2lib.h>
#include <Wire.h>
#include <AiEsp32RotaryEncoder.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <cmath>
#ifndef WIFI_SSID
#define WIFI_SSID "FRITZ!Box 6670 LW"
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD "29237965469014890733"
#endif
#include <time.h>
#include "HX711.h"

// --- PREFERENCES (NON-VOLATILE STORAGE) ---
// Used to store settings and leaderboard data permanently in the ESP32's flash memory
Preferences preferences;

// --- BUZZER SETUP ---
// Pin definition for the piezo buzzer
#define BUZZER_PIN 21

// Parameters for the 4-beep "workout finished" jingle (see playFinishBeeps()).
// [OPTIMIZATION] Pulled out as named constants instead of magic numbers so the
// jingle can be tuned in one place.
#define FINISH_BEEP_COUNT   4
#define FINISH_BEEP_FREQ_HZ 1500
#define FINISH_BEEP_ON_MS   100
#define FINISH_BEEP_GAP_MS  180

// --- NEOPIXEL SETUP ---
// Configuration for the addressable RGB LED strip
#define LED_PIN 7
#define NUM_LEDS 4
Adafruit_NeoPixel pixels(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);
// Cache array to track current LED colors. Prevents sending redundant data to LEDs.
uint32_t lastPixelState[4] = {0,0,0,0};

// --- HX711 LOAD CELL SETUP ---
// Pin definitions and object for the weight sensor amplifier
#define LOADCELL_DOUT_PIN 0
#define LOADCELL_SCK_PIN  1

// How often we *attempt* to pull a new raw sample from the HX711.
#define LOADCELL_READ_INTERVAL_MS 50   // ~20 Hz polling

// [FIX] Smoothing for the weight reading.
// The original code used scale.get_units(1) — a single raw, unaveraged
// sample — directly as currentWeight, which is then compared against the
// target weight to decide whether the user is "holding" it. Raw HX711
// readings are electrically noisy, so this comparison could flicker
// true/false even while someone holds a genuinely steady weight. Since the
// training countdown only ticks down while the weight is considered "held"
// (see updateTrainingLogic()), that flicker made sets take noticeably
// longer in real time than the configured duration — this is almost
// certainly the "countdown doesn't match real time" issue.
//
// Fix: smooth currentWeight over time with a simple exponential moving
// average (EMA) instead of increasing scale.get_units(n) samples-per-read.
// Increasing samples-per-read was considered but rejected: many HX711
// boards only produce a new conversion every 100 ms (10 Hz), so asking for
// 2+ samples per call can make get_units() BLOCK for up to ~100 ms waiting
// on the second conversion — that would stall the whole main loop
// regularly and hurt UI responsiveness. The EMA approach smooths noise
// without ever blocking longer than a single HX711 conversion.
#define LOADCELL_SMOOTHING_ALPHA 0.35f // 0..1: lower = smoother but slower to react

// [FIX] Small hysteresis so sensor noise near the target doesn't pause the
// hold-timer. 0.95 = weight counts as "held" from 95% of the target upward.
// Tune this to taste: 1.0 restores the old strict behavior, lower values
// are more forgiving.
#define WEIGHT_HOLD_TOLERANCE 0.95f

HX711 scale;
float currentWeight = 0.0;          // Smoothed weight, in the currently selected unit (kg or lbs)
bool weightFilterInitialized = false; // True once the EMA filter has seen its first sample
unsigned long lastWeightRead = 0;   // Timestamp of the last sensor read
long loadcellOffset = 0;            // Stores the tare offset value of the scale
bool isCalibrated = false;          // [FIX] see setup(): replaces the old "offset == 0" first-boot check

// --- ROTARY ENCODER SETUP ---
// Pin definitions for the dial (A/B pins for rotation, Button pin for clicks)
#define ROTARY_ENCODER_A_PIN 4
#define ROTARY_ENCODER_B_PIN 5
#define ROTARY_ENCODER_BUTTON_PIN 6
#define ROTARY_ENCODER_STEPS 4

AiEsp32RotaryEncoder rotaryEncoder = AiEsp32RotaryEncoder(
  ROTARY_ENCODER_B_PIN, ROTARY_ENCODER_A_PIN, ROTARY_ENCODER_BUTTON_PIN, -1, ROTARY_ENCODER_STEPS
);

// --- DISPLAY SETUP ---
// Initialization of the 128x128 OLED display using I2C (Hardware Pins 9=SCL, 8=SDA)
U8G2_SSD1327_WS_128X128_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, 9, 8);

// --- WIFI CREDENTIALS ---
// [OPTIMIZATION] Named instead of a hardcoded literal inside manageWiFi().
// NOTE: "Wokwi-GUEST" is the free open network provided by the Wokwi
// simulator. Replace these with your real WiFi credentials before flashing
// this to physical hardware.


// --- LANGUAGES & TEXT ARRAYS ---
int valLanguage = 0; // 0 = German, 1 = English

// TOP MENU (Main entry points)
const char* TOP_MENU_DE[] = {"Training starten", "Waage", "Leistungstest", "Kalibrierung", "Einstellungen"};
const char* TOP_MENU_EN[] = {"Start Training", "Scale", "Performance test", "Calibration", "Settings"};
const int NUM_TOP_ITEMS = 5;

// SETTINGS MENU (Main Menu)
const char* MAIN_MENU_DE[] = {"Gewicht", "Dauer", "Pause", "Saetze", "Gew. +", "Zeit +", "Buzzer", "Lautstaerke", "LED", "LED-Schema", "WLAN", "BLE", "Sprache", "Einheiten", "Zurueck"};
const char* MAIN_MENU_EN[] = {"Weight", "Duration", "Pause", "Sets", "Weight +", "Time +", "Buzzer", "Volume", "LED", "LED scheme", "WiFi", "BLE", "Language", "Units", "Back"};
const int NUM_MAIN_ITEMS = 15;

// SUBMENUS
const char* SUB_INC_DE[] = {"Gewicht", "Dauer", "Zurueck"};
const char* SUB_INC_EN[] = {"Weight", "Duration", "Back"};

const char* SUB_PERF_DE[] = {"Test starten", "Ergebnis (Kurve)", "Leaderboard", "Zurueck"};
const char* SUB_PERF_EN[] = {"Start Test", "Result (Curve)", "Leaderboard", "Back"};

const char* SUB_CONN_DE[] = {"WLAN Status", "WLAN", "Bluetooth", "Zurueck"};
const char* SUB_CONN_EN[] = {"WiFi Status", "WiFi", "Bluetooth", "Back"};

const char* SUB_BUZ_DE[] = {"Buzzer", "Lautstaerke", "Zurueck"};
const char* SUB_BUZ_EN[] = {"Buzzer", "Volume", "Back"};

const char* SUB_LED_DE[] = {"LED", "Farbschema", "Zurueck"};
const char* SUB_LED_EN[] = {"LED", "Color scheme", "Back"};

const char* ON_OFF_DE[] = {"Aus", "An"};
const char* ON_OFF_EN[] = {"Off", "On"};
const char* LANG_OPT[] = {"Deutsch", "English"};
const char* UNIT_OPT[] = {"kg", "lbs"};
const char* LED_SCHEME_DE[] = {"Standard", "Farbenblind"};
const char* LED_SCHEME_EN[] = {"Standard", "Colorblind"};

// [OPTIMIZATION] Named item counts for every submenu instead of scattering
// the magic numbers 3 / 4 across transitionToMenu()/drawListMenu() calls.
// Keep these in sync with the arrays above if you ever add/remove entries.
const int NUM_SUB_INC_ITEMS  = 3;
const int NUM_SUB_PERF_ITEMS = 4;
const int NUM_SUB_CONN_ITEMS = 4;
const int NUM_SUB_BUZ_ITEMS  = 3;
const int NUM_SUB_LED_ITEMS  = 3;

// --- SETTINGS VARIABLES ---
// These variables hold the active configuration set by the user.
// NOTE: these initial values are only what the variables hold *before*
// setup() runs. loadSettings() always overwrites them at boot — see the
// fallback values there, which [FIX] have been aligned with these so the
// two don't silently disagree about what the "default" actually is.
int valWeight = 3;
int valDuration = 5;
int valPause = 5;
int valSets = 5;
int valIncWeight = 0;
int valIncDuration = 0;
int valBuzzerState = 1;
int valBuzzerVol = 3;
int valLEDState = 1;
int valLEDScheme = 0;
int valWlanState = 0;
int valBTState = 0;
int valUnit = 0;

// --- PERFORMANCE TEST DATA ---
float perfCurve[128];       // Array to store load cell readings for the graph (max 128 points)
int perfCurveCount = 0;     // Current number of recorded points
float perfMaxWeight = 0;    // Highest weight pulled during the test
int perfPhase = 0;          // State of the test: 0=Off, 1=Countdown, 2=Recording
unsigned long perfTimer = 0;      // Timer for the 3-second countdown
unsigned long lastPerfSample = 0; // Timestamp of the last recorded graph sample
// NOTE: at 10 Hz sampling, 128 points = 12.8s of recording time max. The
// test auto-stops once the array is full (see updatePerformanceTestLogic()).
// If you ever want longer recordings, both this array size and the 10 Hz
// rate need to be revisited together (RAM is the limiting factor).

// --- LEADERBOARD STRUCTURE ---
#define MAX_LEADERBOARD 15
struct LbEntry {
  float maxWeight;          // The maximum pulled weight
  time_t timestamp;         // Unix timestamp representing date and time
} leaderboard[MAX_LEADERBOARD];

// --- TRAINING STATES & LOGIC ---
enum TrainingPhase { TR_WORK, TR_PAUSE, TR_FINISHED };
TrainingPhase currentTrainingPhase = TR_WORK;
int currentSet = 1;

long timeRemainingMs = 0;         // Absolute countdown timer in milliseconds (prevents drift)
unsigned long lastLogicTime = 0;  // Timestamp of the last logic update

// [FIX] A global flag that forces the display to redraw immediately.
// This is used to perfectly synchronize the visual countdown with the 
// buzzer beeps, eliminating any perceived lag.
bool forceDisplayUpdate = false;
bool previousDisplayValid = false; 

// --- STATE MACHINE (UI STATES) ---
// Defines every possible screen/menu in the application
enum AppState {
  ST_TOP_MENU, ST_MAIN_MENU, ST_TRAINING, ST_SCALE_READ,
  ST_EDIT_WEIGHT, ST_EDIT_DURATION, ST_EDIT_PAUSE, ST_EDIT_SETS,
  ST_SUB_INCREASE, ST_EDIT_INC_WEIGHT, ST_EDIT_INC_DUR,
  ST_SUB_PERF, ST_PERF_START, ST_PERF_RESULTS, ST_PERF_LEADERBOARD,
  ST_SUB_CONN, ST_CONN_STATUS,
  ST_SUB_BUZZER, ST_EDIT_BUZ_VOL,
  ST_SUB_LED, ST_EDIT_LED_SCHEME,
  ST_EDIT_LANGUAGE, ST_CAL
};

AppState currentState = ST_TOP_MENU; // Start application in the Top Menu

// Variables to keep track of menu scrolling and selection
int currentIndex = 0;
int topIndex = 0;
int mainMenuIndex = 0;
int subMenuIndex = 0;
bool timeSynced = false;
bool ntpRequested = false; // Flag to check if NTP time was successfully fetched

// Interrupt Service Routine for the rotary encoder (called on every turn)
void IRAM_ATTR readEncoderISR() { rotaryEncoder.readEncoder_ISR(); }

// --- BUZZER FUNCTIONS ---
// Emits a tone if the buzzer is enabled in settings.
// NOTE: on the ESP32 Arduino core, tone(pin, freq, duration) is
// non-blocking — it returns immediately and stops itself in the background
// after `durationMs`. That's important: it means calling this from inside
// updateTrainingLogic() never stalls the countdown.
void playBeep(int frequency, int durationMs) {
  if (valBuzzerState == 1) tone(BUZZER_PIN, frequency, durationMs);
}

// Plays a sequence of beeps to indicate the end of a workout or test.
// Unlike playBeep(), this one IS intentionally blocking (delay() between
// beeps so they're audibly separated) — that's fine here since it only
// runs once, after a workout/test has already finished, so no active
// countdown is running while it plays.
void playFinishBeeps() {
  if (valBuzzerState == 1) {
    for (int i = 0; i < FINISH_BEEP_COUNT; i++) {
      tone(BUZZER_PIN, FINISH_BEEP_FREQ_HZ, FINISH_BEEP_ON_MS);
      delay(FINISH_BEEP_GAP_MS);
    }
  }
}

// --- MEMORY FUNCTIONS ---
// [FIX] Split the old single saveSettings() into two granular functions.
// Previously, changing a single setting (e.g. buzzer volume) also rewrote
// the entire leaderboard blob on every save, even though it hadn't
// changed — extra flash wear and extra blocking time for no reason.
// Now each caller only writes what actually changed.

// Writes the small, frequently-changed configuration values to flash.
// Called whenever the user confirms a change in the settings menu.
// Plan v1: seven little-endian int16 values in the same order as BLE config.
struct Plan {
  int16_t weight, hold, rest, sets, dw, dt, unit;
};
static_assert(sizeof(Plan) == 14, "Unexpected plan layout");
Plan currentPlan() {
  return {int16_t(valWeight),int16_t(valDuration),int16_t(valPause),
          int16_t(valSets),int16_t(valIncWeight),int16_t(valIncDuration),int16_t(valUnit)};
}
bool validPlan(const Plan& p) {
  if (p.unit < 0 || p.unit > 1 || p.weight < 1+p.unit || p.weight > 220 ||
      p.hold < 1 || p.hold > 300 || p.rest < 1 || p.rest > 300 ||
      p.sets < 1 || p.sets > 20 || abs(int(p.dw)) > 22 || abs(int(p.dt)) > 10) return false;
  const int last = p.weight + (p.sets-1)*p.dw;
  const int limit = p.unit ? 330 : 150;
  return p.weight <= limit && last <= limit && last >= 1+p.unit &&
         p.hold + (p.sets-1)*p.dt >= 1;
}
void applyPlan(const Plan& p) {
  if (valUnit != p.unit) {
    currentWeight = 0;
    weightFilterInitialized = false;
  }
  valWeight=p.weight; valDuration=p.hold; valPause=p.rest; valSets=p.sets;
  valIncWeight=p.dw; valIncDuration=p.dt; valUnit=p.unit;
}
// Change detector for concurrent edits, not authentication.
uint32_t planTag(const Plan& p) {
  uint32_t tag=5381;
  auto bytes=reinterpret_cast<const uint8_t*>(&p);
  for (size_t i=0;i<sizeof(p);++i) tag=tag*33u+bytes[i];
  return tag;
}

void saveConfig() {
  preferences.begin("app_cfg", false); // Open namespace "app_cfg" in Read/Write mode
  const Plan plan=currentPlan();
  preferences.putBytes("planV1",&plan,sizeof(plan));
  preferences.putInt("weight", valWeight);
  preferences.putInt("duration", valDuration);
  preferences.putInt("pause", valPause);
  preferences.putInt("sets", valSets);
  preferences.putInt("incWeight", valIncWeight);
  preferences.putInt("incDuration", valIncDuration);
  preferences.putInt("buzState", valBuzzerState);
  preferences.putInt("buzVol", valBuzzerVol);
  preferences.putInt("ledState", valLEDState);
  preferences.putInt("ledScheme", valLEDScheme);
  preferences.putInt("wlanState", valWlanState);
  preferences.putInt("btState", valBTState);
  preferences.putInt("lang", valLanguage);
  preferences.putInt("unit", valUnit);
  preferences.end();
}

// Writes only the leaderboard array to flash. Called after a new high score.
void saveLeaderboard() {
  preferences.begin("app_cfg", false);
  preferences.putBytes("leaderboard", leaderboard, sizeof(leaderboard));
  preferences.end();
}

// Loads settings from storage on startup. If not found, uses default values.
// [FIX] These fallback values now match the global variable initializers
// above, so the "effective default" on a brand-new device is no longer
// silently different from what the top of the file suggests.
void loadSettings() {
  preferences.begin("app_cfg", true); // Read-only mode
  valWeight = preferences.getInt("weight", 3);
  valDuration = preferences.getInt("duration", 5);
  valPause = preferences.getInt("pause", 5);
  valSets = preferences.getInt("sets", 5);
  valIncWeight = preferences.getInt("incWeight", 0);
  valIncDuration = preferences.getInt("incDuration", 0);
  valBuzzerState = preferences.getInt("buzState", 1);
  valBuzzerVol = preferences.getInt("buzVol", 3);
  valLEDState = preferences.getInt("ledState", 1);
  valLEDScheme = preferences.getInt("ledScheme", 0);
  valWlanState = preferences.getInt("wlanState", 0);
  valBTState = preferences.getInt("btState", 0);
  valLanguage = preferences.getInt("lang", 0);
  valUnit = preferences.getInt("unit", 0);
  Plan stored;
  if (preferences.getBytesLength("planV1")==sizeof(stored) &&
      preferences.getBytes("planV1",&stored,sizeof(stored))==sizeof(stored)) applyPlan(stored);
  loadcellOffset = preferences.getLong("lcOffset", 0); // Load calibration offset
  // [FIX] Dedicated flag instead of inferring "never calibrated" from
  // offset == 0 (a device whose real offset happens to be exactly 0 would
  // otherwise re-tare itself on every single boot).
  isCalibrated = preferences.getBool("calibrated", false);

  // Load leaderboard. If size mismatches or doesn't exist, fill with 0
  if (preferences.getBytesLength("leaderboard") == sizeof(leaderboard)) {
    preferences.getBytes("leaderboard", leaderboard, sizeof(leaderboard));
  } else {
    for(int i=0; i<MAX_LEADERBOARD; i++) leaderboard[i].maxWeight = 0;
  }
  preferences.end();
}

// --- NETWORK FUNCTIONS ---
// [FIX WIFI] Explicit radio lifecycle and non-blocking retry state machine.
enum WifiPhase { WIFI_DISABLED, WIFI_CONNECTING, WIFI_RETRY_WAIT, WIFI_ONLINE };
WifiPhase wifiPhase = WIFI_DISABLED;
unsigned long wifiPhaseSince = 0;
const unsigned long WIFI_CONNECT_TIMEOUT = 15000;
const unsigned long WIFI_RETRY_DELAY = 5000;

void startWiFiAttempt() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false); // Retry is managed here, not by two competing mechanisms.
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  wifiPhase = WIFI_CONNECTING;
  wifiPhaseSince = millis();
  ntpRequested = false;
  forceDisplayUpdate = true;
  Serial.println("[WiFi] Connecting...");
}

void manageWiFi() {
  if (valWlanState) {
    if (wifiPhase == WIFI_DISABLED) startWiFiAttempt();
  } else {
    WiFi.setAutoReconnect(false);
    WiFi.disconnect(true, false); // Do not erase stored AP configuration.
    WiFi.mode(WIFI_OFF);
    wifiPhase = WIFI_DISABLED;
    ntpRequested = false;
    forceDisplayUpdate = true;
    Serial.println("[WiFi] OFF");
  }
}

void updateWiFi() {
  if (!valWlanState) return;
  unsigned long now = millis();
  if (WiFi.status() == WL_CONNECTED) {
    if (wifiPhase != WIFI_ONLINE) {
      wifiPhase = WIFI_ONLINE;
      ntpRequested = false;
      forceDisplayUpdate = true;
      Serial.print("[WiFi] Connected, IP: ");
      Serial.println(WiFi.localIP());
    }
    if (!ntpRequested) {
      configTzTime("CET-1CEST,M3.5.0,M10.5.0/3", "pool.ntp.org", "time.google.com");
      ntpRequested = true;
      Serial.println("[WiFi] NTP requested");
    }
    return;
  }
  if (wifiPhase == WIFI_ONLINE ||
      (wifiPhase == WIFI_CONNECTING && now - wifiPhaseSince >= WIFI_CONNECT_TIMEOUT)) {
    Serial.printf("[WiFi] Disconnected/timeout, status=%d; retry in 5s\n", (int)WiFi.status());
    WiFi.disconnect(false, false);
    wifiPhase = WIFI_RETRY_WAIT;
    wifiPhaseSince = millis();
    ntpRequested = false;
    forceDisplayUpdate = true;
  } else if (wifiPhase == WIFI_DISABLED ||
             (wifiPhase == WIFI_RETRY_WAIT && now - wifiPhaseSince >= WIFI_RETRY_DELAY)) {
    startWiFiAttempt();
  }
}

// BLE v1: read/notify telemetry, 20-byte little-endian packet.
BLEServer* bleServer = nullptr;
BLECharacteristic* bleLive = nullptr;
BLECharacteristic* bleConfig = nullptr;
bool bleRunning = false;
unsigned long lastBleUpdate = 0;
namespace Sync {
struct Request { uint8_t bytes[20]; };
QueueHandle_t inbox = nullptr;
BLECharacteristic* reply = nullptr;
Plan proposed;
uint32_t since, base;
uint8_t token;
bool showing=false, accept=false;
enum Result : uint8_t { WAITING=1, SAVED, REJECTED, BUSY, INVALID, STALE, STORAGE, EXPIRED };
class Receiver : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    auto packet=c->getValue();
    if (packet.length()!=20 || !inbox) return;
    Request r;
    memcpy(r.bytes,packet.c_str(),20);
    xQueueSend(inbox,&r,0);
  }
};
void setupService(BLEService* service) {
  inbox=xQueueCreate(1,sizeof(Request));
  if (!inbox) return;
  reply=service->createCharacteristic("7e570005-5a10-4a80-9000-000000000001",BLECharacteristic::PROPERTY_READ);
  auto cmd=service->createCharacteristic("7e570004-5a10-4a80-9000-000000000001",BLECharacteristic::PROPERTY_WRITE);
  static Receiver receiver;
  cmd->setCallbacks(&receiver);
  uint8_t empty[3]={1,0,0};
  reply->setValue(empty,3);
}
void respond(Result result) {
  uint8_t ack[3]={1,token,uint8_t(result)};
  reply->setValue(ack,3);
}
} // namespace Sync

void manageBLE() {
  if (valBTState && !bleRunning) {
    if (!bleServer) {
      BLEDevice::init("GripTrainer");
      bleServer = BLEDevice::createServer();
      auto* service = bleServer->createService("7e570001-5a10-4a80-9000-000000000001");
      bleLive = service->createCharacteristic("7e570002-5a10-4a80-9000-000000000001", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
      bleLive->addDescriptor(new BLE2902());
      bleConfig = service->createCharacteristic("7e570003-5a10-4a80-9000-000000000001", BLECharacteristic::PROPERTY_READ);
      Sync::setupService(service);
      service->start();
      BLEDevice::getAdvertising()->addServiceUUID(service->getUUID());
    }
    BLEDevice::startAdvertising();
    bleRunning = true;
  } else if (!valBTState && bleRunning) {
    BLEDevice::getAdvertising()->stop();
    // Disconnect existing client; controller remains initialized for re-enable.
    if (bleServer->getConnectedCount()) bleServer->disconnect(bleServer->getConnId());
    bleRunning = false;
  }
}
void updateBLE() {
  static bool wasConnected = false;
  if (!bleRunning) { wasConnected = false; return; }
  bool connected = bleServer->getConnectedCount() > 0;
  if (wasConnected && !connected) BLEDevice::startAdvertising();
  wasConnected = connected;
  if (millis() - lastBleUpdate < 100) return;
  lastBleUpdate = millis();
  // ESP32-C3 is little-endian; fixed layout, no padding.
  uint8_t packet[20] = {};
  packet[0] = 1; packet[1] = (uint8_t)currentState;
  packet[2] = (uint8_t)currentTrainingPhase; packet[3] = (uint8_t)currentSet;
  float kg = valUnit ? currentWeight / 2.20462f : currentWeight;
  uint32_t ms = millis(), remaining = timeRemainingMs > 0 ? timeRemainingMs : 0;
  memcpy(packet+4, &kg, 4); memcpy(packet+8, &ms, 4); memcpy(packet+12, &remaining, 4);
  packet[16] = valSets; packet[17] = perfPhase; packet[18] = weightFilterInitialized; packet[19] = valUnit;
  bleLive->setValue(packet, sizeof(packet));
  if (connected) bleLive->notify();
  int16_t cfg[] = { (int16_t)valWeight, (int16_t)valDuration, (int16_t)valPause, (int16_t)valSets, (int16_t)valIncWeight, (int16_t)valIncDuration, (int16_t)valUnit, (int16_t)valBuzzerState, (int16_t)valLEDState, (int16_t)valLanguage };
  bleConfig->setValue((uint8_t*)cfg, sizeof(cfg));
}

// --- UI NAVIGATION HELPERS ---
// Prepares the rotary encoder limits when entering an edit screen
// Keep the hardware counter away from menu boundaries. Wrap in software.
bool editingValue = false;
bool wrapSelection = true;
int selectionMin = 0, selectionMax = 0;
long lastEncoderRaw = 0;

void transitionToEdit(AppState newState, int currentValue, int minVal, int maxVal) {
  currentState = newState;
  editingValue = true;
  wrapSelection = (newState == ST_EDIT_LANGUAGE || newState == ST_EDIT_LED_SCHEME);
  selectionMin = minVal;
  selectionMax = maxVal;
  currentIndex = constrain(currentValue, minVal, maxVal);
  lastEncoderRaw = rotaryEncoder.readEncoder();
  forceDisplayUpdate = true;
}

void transitionToMenu(AppState newState, int savedIndex, int numItems) {
  currentState = newState;
  editingValue = false;
  wrapSelection = true;
  selectionMin = 0;
  selectionMax = numItems - 1;
  if (newState == ST_PERF_LEADERBOARD) selectionMax = MAX_LEADERBOARD - 4;
  currentIndex = constrain(savedIndex, selectionMin, selectionMax);
  lastEncoderRaw = rotaryEncoder.readEncoder();
  topIndex = 0;
  forceDisplayUpdate = true;
}

// --- LOGIC HELPERS ---
// Calculates the target weight for a given set, adding the configured increment
int getTargetWeightForSet(int setNum) {
  int w = valWeight + (setNum - 1) * valIncWeight;
  int minW = (valUnit == 0) ? 1 : 2;
  return (w < minW) ? minW : w; // Protect against dropping below 1kg/2lbs
}

// Calculates the target hold duration for a given set
int getTargetDurationForSet(int setNum) {
  int d = valDuration + (setNum - 1) * valIncDuration;
  return (d < 1) ? 1 : d; // Protect against dropping below 1 second
}

// [FIX] Single source of truth for "is the user currently holding the
// target weight?". Used by BOTH the countdown logic (updateTrainingLogic)
// and the on-screen "HOLD WEIGHT!" message (drawTrainingScreen) so they
// can never disagree with each other — previously the timer logic and the
// displayed message used different thresholds, which on its own could
// make the screen look wrong even when the timer was correct.
// A small tolerance (WEIGHT_HOLD_TOLERANCE) absorbs residual sensor noise.
bool isHoldingTarget(float weight, int targetW) {
  return weight >= (targetW * WEIGHT_HOLD_TOLERANCE);
}

// Inserts a new high score into the leaderboard array, sorting it descending
void addLeaderboardEntry(float newMax) {
  if (newMax <= 0) return;
  for (int i = 0; i < MAX_LEADERBOARD; i++) {
    if (newMax > leaderboard[i].maxWeight) {
      // Shift lower entries down
      for (int j = MAX_LEADERBOARD - 1; j > i; j--) leaderboard[j] = leaderboard[j-1];
      leaderboard[i].maxWeight = newMax;
      time_t now; time(&now);
      // Fallback: If NTP hasn't synced (time is small), use device uptime in seconds
      leaderboard[i].timestamp = (now >= 1704067200) ? now : 0;
      saveLeaderboard(); // [FIX] was saveSettings() — no need to rewrite config too
      break;
    }
  }
}

// Initializes the training variables and starts the workout
void startTraining() {
  currentState = ST_TRAINING;
  currentSet = 1;
  currentTrainingPhase = TR_WORK;
  timeRemainingMs = getTargetDurationForSet(currentSet) * 1000L; // Convert seconds to MS
  lastLogicTime = millis(); // Countdown baseline — see updateTrainingLogic()
}

// Initializes the variables for the maximum force pull test
void startPerformanceTest() {
  currentState = ST_PERF_START;
  perfPhase = 1; // 1 = Countdown active
  perfTimer = millis();
  perfCurveCount = 0;
  perfMaxWeight = 0;
  for(int i=0; i<128; i++) perfCurve[i] = 0; // Clear previous graph data
}

namespace Cal { void restore(); void enter(); }

// --- ARDUINO SETUP ---
void setup() {
  Serial.begin(115200);
  
  u8g2.setI2CAddress(0x3D * 2);
  u8g2.begin();
  u8g2.setBusClock(400000); // CRITICAL BOOST: Increases I2C speed to 400kHz for fast display updates
  u8g2.enableUTF8Print();   // Enables special characters (Umlaute)
  u8g2.setFont(u8g2_font_6x12_te);

  // Initialize encoder
  rotaryEncoder.begin();
  rotaryEncoder.setup(readEncoderISR);
  rotaryEncoder.disableAcceleration();
  rotaryEncoder.setBoundaries(-1000000, 1000000, false);
  rotaryEncoder.setEncoderValue(0);
  pinMode(4, INPUT_PULLUP);
  pinMode(5, INPUT_PULLUP);
  pinMode(6, INPUT_PULLUP); 

  pinMode(BUZZER_PIN, OUTPUT);

  // Initialize NeoPixels and ensure they are turned off
  pixels.begin(); pixels.clear(); pixels.show();

  // Load preferences and start WiFi if enabled
  loadSettings();
  manageWiFi();
  manageBLE();
  setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);
  tzset();

  // Initialize HX711 Load Cell
  scale.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);
  Cal::restore();
  transitionToMenu(ST_TOP_MENU, 0, NUM_TOP_ITEMS);
}

// --- INPUT HANDLING ---
// Process button clicks depending on the current UI state
void handleButtonClick() {
  if (currentState == ST_TOP_MENU) {
    if (!isCalibrated && currentIndex <= 2) {
      Cal::enter();
      return;
    }
    switch (currentIndex) {
      case 0: startTraining(); break;
      case 1: currentState = ST_SCALE_READ; break;
      case 2: transitionToMenu(ST_SUB_PERF, 0, NUM_SUB_PERF_ITEMS); break;
      case 3:
        Cal::enter();
        break;
      case 4: transitionToMenu(ST_MAIN_MENU, 0, NUM_MAIN_ITEMS); break;
    }
  }
  else if (currentState == ST_MAIN_MENU) {
    // Save current index so we can return exactly here later
    mainMenuIndex = currentIndex;
    switch (currentIndex) {
      case 0: transitionToEdit(ST_EDIT_WEIGHT, valWeight, (valUnit == 0 ? 1 : 2), 220); break;
      case 1: transitionToEdit(ST_EDIT_DURATION, valDuration, 1, 300); break;
      case 2: transitionToEdit(ST_EDIT_PAUSE, valPause, 1, 300); break;
      case 3: transitionToEdit(ST_EDIT_SETS, valSets, 1, 20); break;
      case 4: transitionToEdit(ST_EDIT_INC_WEIGHT, valIncWeight, -22, 22); break;
      case 5: transitionToEdit(ST_EDIT_INC_DUR, valIncDuration, -10, 10); break;
      case 6: valBuzzerState = !valBuzzerState; if (!valBuzzerState) noTone(BUZZER_PIN); saveConfig(); break;
      case 7: transitionToEdit(ST_EDIT_BUZ_VOL, valBuzzerVol, 1, 5); break;
      case 8: valLEDState = !valLEDState; saveConfig(); break;
      case 9: transitionToEdit(ST_EDIT_LED_SCHEME, valLEDScheme, 0, 1); break;
      case 10: valWlanState = !valWlanState; manageWiFi(); saveConfig(); break;
      case 11: valBTState = !valBTState; manageBLE(); saveConfig(); break;
      case 12: transitionToEdit(ST_EDIT_LANGUAGE, valLanguage, 0, 1); break;
      case 13: {
        float factor = valUnit ? 1.0f/2.20462f : 2.20462f;
        valWeight = max(1, (int)lroundf(valWeight * factor));
        valIncWeight = (int)lroundf(valIncWeight * factor);
        valUnit = 1 - valUnit; weightFilterInitialized = false; saveConfig(); break;
      }
      case 14: transitionToMenu(ST_TOP_MENU, 4, NUM_TOP_ITEMS); break;
    }
  }
  // Allow exiting live scale or training by clicking the button
  else if (currentState == ST_SCALE_READ) {
    transitionToMenu(ST_TOP_MENU, 1, NUM_TOP_ITEMS);
  }
  else if (currentState == ST_TRAINING) {
    transitionToMenu(ST_TOP_MENU, 0, NUM_TOP_ITEMS);
  }
  // Submenu routing
  else if (currentState == ST_SUB_PERF) {
    subMenuIndex = currentIndex;
    if (currentIndex == 0) startPerformanceTest();
    else if (currentIndex == 1) currentState = ST_PERF_RESULTS;
    else if (currentIndex == 2) transitionToMenu(ST_PERF_LEADERBOARD, 0, MAX_LEADERBOARD);
    else transitionToMenu(ST_TOP_MENU, 2, NUM_TOP_ITEMS);
  }
  else if (currentState == ST_PERF_START) {
    // If user clicks during recording (Phase 2), abort and save score early
    if (perfPhase == 2) {
      addLeaderboardEntry(perfMaxWeight);
      transitionToMenu(ST_SUB_PERF, subMenuIndex, NUM_SUB_PERF_ITEMS);
    }
  }
  else if (currentState == ST_PERF_RESULTS || currentState == ST_PERF_LEADERBOARD) {
    transitionToMenu(ST_SUB_PERF, subMenuIndex, NUM_SUB_PERF_ITEMS);
  }
  else if (currentState == ST_SUB_CONN) {
    subMenuIndex = currentIndex;
    if (currentIndex == 0) currentState = ST_CONN_STATUS;
    else if (currentIndex == 1) { valWlanState = !valWlanState; manageWiFi(); saveConfig(); }
    else if (currentIndex == 2) { valBTState = !valBTState; saveConfig(); }
    else transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
  }
  else if (currentState == ST_CONN_STATUS) {
    transitionToMenu(ST_SUB_CONN, subMenuIndex, NUM_SUB_CONN_ITEMS);
  }
  else if (currentState == ST_SUB_INCREASE) {
    subMenuIndex = currentIndex;
    if (currentIndex == 0) transitionToEdit(ST_EDIT_INC_WEIGHT, valIncWeight, -22, 22);
    else if (currentIndex == 1) transitionToEdit(ST_EDIT_INC_DUR, valIncDuration, -10, 10);
    else transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
  }
  else if (currentState == ST_SUB_BUZZER) {
    subMenuIndex = currentIndex;
    if (currentIndex == 0) { valBuzzerState = !valBuzzerState; if (!valBuzzerState) noTone(BUZZER_PIN); saveConfig(); }
    else if (currentIndex == 1) transitionToEdit(ST_EDIT_BUZ_VOL, valBuzzerVol, 1, 5);
    else transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
  }
  else if (currentState == ST_SUB_LED) {
    subMenuIndex = currentIndex;
    if (currentIndex == 0) { valLEDState = !valLEDState; saveConfig(); }
    else if (currentIndex == 1) transitionToEdit(ST_EDIT_LED_SCHEME, valLEDScheme, 0, 1);
    else transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
  }
  else {
    // --- VALUE EDITING SAVER ---
    // User confirmed a new value. Assign the selected index to the correct variable.
    if (currentState == ST_EDIT_WEIGHT) valWeight = currentIndex;
    if (currentState == ST_EDIT_DURATION) valDuration = currentIndex;
    if (currentState == ST_EDIT_PAUSE) valPause = currentIndex;
    if (currentState == ST_EDIT_SETS) valSets = currentIndex;
    if (currentState == ST_EDIT_LANGUAGE) valLanguage = currentIndex;

    if (currentState == ST_EDIT_INC_WEIGHT) valIncWeight = currentIndex;
    if (currentState == ST_EDIT_INC_DUR) valIncDuration = currentIndex;
    if (currentState == ST_EDIT_BUZ_VOL) valBuzzerVol = currentIndex;
    if (currentState == ST_EDIT_LED_SCHEME) valLEDScheme = currentIndex;

    saveConfig(); // [FIX] was saveSettings() — only the config changed, not the leaderboard

    int scroll = topIndex;
    transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
    topIndex = scroll;
  }
}

// Continuously called in loop() to read the load cell
void updateLoadCell() {
  if (millis() - lastWeightRead > LOADCELL_READ_INTERVAL_MS) { // Limit reads to roughly 20Hz
    lastWeightRead = millis();
    if (scale.is_ready()) {
      // Deliberately still a single raw sample per call (see the
      // LOADCELL_SMOOTHING_ALPHA comment near the top of the file for why
      // we don't just bump this up to get_units(2) or more).
      float rawKg = scale.get_units(1);
      if (rawKg < 0) rawKg = 0.0;       // Ignore negative drift
      float rawInCurrentUnit = (valUnit == 1) ? (rawKg * 2.20462f) : rawKg;

      // [FIX] Exponential moving average smooths out single-sample noise
      // spikes so isHoldingTarget() doesn't flicker on/off during a
      // genuinely steady hold — see the detailed explanation above
      // LOADCELL_SMOOTHING_ALPHA.
      if (!weightFilterInitialized) {
        currentWeight = rawInCurrentUnit; // snap to the first real reading, no fade-in lag
        weightFilterInitialized = true;
      } else {
        currentWeight = (LOADCELL_SMOOTHING_ALPHA * rawInCurrentUnit)
                       + ((1.0f - LOADCELL_SMOOTHING_ALPHA) * currentWeight);
      }
    }
  }
}

// Manages the logic for active workout sets (countdown, pause, set increment)
//
// TIMING NOTE (this is the core of the countdown mechanism):
// We never use delay() or count loop iterations to measure time. Instead,
// every call computes `delta` = real milliseconds elapsed since the last
// call, and subtracts exactly that many milliseconds from timeRemainingMs.
// Because this function runs on every single loop() iteration (not gated
// behind the 100ms display refresh), and because `delta` is always the
// *actual* wall-clock time that passed — no matter how long the previous
// iteration took (display redraw, flash write, WiFi housekeeping, etc.) —
// the countdown cannot drift from real time due to processing overhead.
// If a set is measured against a stopwatch and doesn't match, the far more
// likely cause is the WORK-phase behavior below: the timer only counts
// down while the weight is considered "held" (see isHoldingTarget()), so
// noisy/borderline readings that dip under the target pause the clock.
void updateTrainingLogic() {
  unsigned long now = millis();
  unsigned long delta = now - lastLogicTime; // Calculate time passed since last cycle
  lastLogicTime = now;

  int targetW = getTargetWeightForSet(currentSet);

  if (currentTrainingPhase == TR_WORK) {
    if (isHoldingTarget(currentWeight, targetW)) {
      
      long oldSec = (timeRemainingMs + 999) / 1000;
      timeRemainingMs -= delta;
      long newSec = (timeRemainingMs + 999) / 1000;

      // [FIX] Sync the display immediately when a visual second transitions.
      if (oldSec != newSec) {
          forceDisplayUpdate = true;
      }

      if (timeRemainingMs <= 0) {
        if (currentSet >= valSets) {
          // Workout finished!
          currentTrainingPhase = TR_FINISHED;
          playFinishBeeps();
        } else {
          // Set finished -> Transition into pause phase
          playBeep(1000, 150);
          currentTrainingPhase = TR_PAUSE;
          timeRemainingMs = valPause * 1000L;
        }
        forceDisplayUpdate = true; // [FIX] Sync display instantly on phase switch
      }
    }
    // If currentWeight drops below targetW, timeRemainingMs simply stops decreasing.
    // It doesn't reset! This is crucial for fairness during micro-stutters.
  }
  else if (currentTrainingPhase == TR_PAUSE) {
    long oldSec = (timeRemainingMs + 999) / 1000;
    timeRemainingMs -= delta; // Pause always counts down automatically
    long newSec = (timeRemainingMs + 999) / 1000;

    // Detect second transitions to play the 3-2-1 warning beeps.
    if (oldSec != newSec) {
      forceDisplayUpdate = true; // [FIX] Force screen redraw exactly when second ticks
      
      // [OPTIMIZATION] Added the "3" beep for symmetry with 2 and 1 — purely
      // cosmetic, remove this line if you preferred the original 2-1-only cadence.
      if (newSec == 3) playBeep(800, 100);
      else if (newSec == 2) playBeep(800, 100);
      else if (newSec == 1) playBeep(800, 100);
    }

    if (timeRemainingMs <= 0) {
      // Pause over -> Start next set
      currentSet++;
      currentTrainingPhase = TR_WORK;
      timeRemainingMs = getTargetDurationForSet(currentSet) * 1000L;
      playBeep(1200, 350); // Higher, longer pitch for "GO!"
      forceDisplayUpdate = true; // [FIX] Sync display instantly on phase switch
    }
  }
}

// Manages the logic for the max force pull test
void updatePerformanceTestLogic() {
  if (perfPhase == 1) {
    // Phase 1: 3-second visual and auditory countdown.
    int cd = 3 - ((millis() - perfTimer) / 1000);
    if (cd <= 0) {
      perfPhase = 2; // Transition to recording phase
      playBeep(1200, 300);
      lastPerfSample = millis();
      forceDisplayUpdate = true; // Sync display instantly
    }
  }
  else if (perfPhase == 2) {
    // Phase 2: Record weight array at 10Hz (every 100ms)
    if (millis() - lastPerfSample >= 100 && perfCurveCount < 128) {
      lastPerfSample = millis();
      perfCurve[perfCurveCount] = currentWeight;
      if (currentWeight > perfMaxWeight) perfMaxWeight = currentWeight; // Track peak
      perfCurveCount++;

      // Stop automatically when memory array (128 elements = ~12.8 sec) is full
      if (perfCurveCount >= 128) {
        addLeaderboardEntry(perfMaxWeight);
        playFinishBeeps();
        transitionToMenu(ST_SUB_PERF, subMenuIndex, NUM_SUB_PERF_ITEMS);
      }
    }
  }
}

// Calculates and pushes data to the NeoPixel strip
void updateLEDs() {
  if (valLEDState == 0) { // Global LED killswitch
    bool changed = false;
    for (int i = 0; i < NUM_LEDS; i++) { changed |= lastPixelState[i] != 0; lastPixelState[i] = 0; }
    if (changed) { pixels.clear(); pixels.show(); }
    return;
  }

  bool ledsChanged = false; // Flag to skip .show() if colors haven't changed (saves CPU)

  if (currentState == ST_TRAINING && currentTrainingPhase == TR_WORK) {
    float targetW = (float)getTargetWeightForSet(currentSet);
    if (targetW <= 0) targetW = 1.0f; // Prevent division by zero
    float ratio = currentWeight / targetW;
    uint8_t r = 0, g = 0, b = 0;
    int ledsToLight = 0;
    bool shouldBlink = false;

    // Calculate progression
    if (ratio < 1.0f) {
      ledsToLight = (int)(ratio * 4.0f); // Map ratio to 0-3 LEDs
      if (ledsToLight > 3) ledsToLight = 3;
      if (valLEDScheme == 0) { r = 255; g = 0; b = 0; }           // Standard: Red
      else { r = 230; g = 159; b = 0; }                           // Colorblind: Brown/Orange
    }
    else if (ratio <= 1.10f) {
      ledsToLight = 4; // Target hit (up to +10%)
      if (valLEDScheme == 0) { r = 0; g = 255; b = 0; }           // Standard: Green
      else { r = 0; g = 158; b = 115; }                           // Colorblind: Green
    }
    else {
      ledsToLight = 4; // Target exceeded by >10%
      shouldBlink = true;
      if (valLEDScheme == 0) { r = 0; g = 0; b = 255; }           // Standard: Blue
      else { r = 204; g = 121; b = 167; }                         // Colorblind: Purple
    }

    // Apply colors to cache array
    for(int i=0; i<4; i++) {
      uint32_t targetColor = pixels.Color(0,0,0);
      if (i < ledsToLight) {
        // Toggle color off and on every 250ms if shouldBlink is true
        if (!shouldBlink || (millis() % 500 < 250)) targetColor = pixels.Color(r, g, b);
      }
      if (lastPixelState[i] != targetColor) {
        lastPixelState[i] = targetColor;
        pixels.setPixelColor(i, targetColor);
        ledsChanged = true;
      }
    }
  }
  else if (currentState == ST_PERF_START && perfPhase == 2) {
    // LED behavior for Performance Test: Visual feedback based on current pull relative to peak pull
    int ledsToLight = (perfMaxWeight > 0) ? (int)((currentWeight / perfMaxWeight) * 4.0) : 1;
    if(ledsToLight > 4) ledsToLight = 4;

    for(int i=0; i<4; i++) {
      uint32_t targetColor = (i < ledsToLight) ? pixels.Color(200, 0, 200) : pixels.Color(0,0,0);
      if (lastPixelState[i] != targetColor) {
        lastPixelState[i] = targetColor;
        pixels.setPixelColor(i, targetColor);
        ledsChanged = true;
      }
    }
  } else {
    // Turn all LEDs off outside of active tracking modes
    for(int i=0; i<4; i++) {
      if(lastPixelState[i] != 0) {
        lastPixelState[i] = 0;
        pixels.setPixelColor(i, 0);
        ledsChanged = true;
      }
    }
  }

  if (ledsChanged) pixels.show(); // Only push data over wire if absolutely necessary
}

// --- DISPLAY RENDERERS ---
const char* weightUnit() { return UNIT_OPT[valUnit]; }
const char* onOff(int value) { return value ? "on" : "off"; }
String quantity(int value, const char* unit) { return String(value) + " " + unit; }
void centered(const String& text, int y) {
  int x = (128 - (int)u8g2.getUTF8Width(text.c_str())) / 2;
  u8g2.drawUTF8(x < 0 ? 0 : x, y, text.c_str());
}
void heading(const char* text) {
  u8g2.setFont(u8g2_font_6x12_te);
  centered(text, 12); u8g2.drawHLine(0, 16, 128);
}
void footer(const char* text) {
  u8g2.setFont(u8g2_font_6x12_te);
  u8g2.drawHLine(0, 111, 128); centered(text, 124);
}
void drawTrainingScreen() {
  int targetW = getTargetWeightForSet(currentSet);
  int secs = (timeRemainingMs + 999) / 1000;
  if (secs < 0) secs = 0;
  heading(valLanguage == 0 ? "TRAINING" : "WORKOUT");
  centered(String(valLanguage == 0 ? "Satz " : "Set ") + currentSet + " / " + valSets, 30);
  centered(String(valLanguage == 0 ? "Soll: " : "Target: ") + quantity(targetW, weightUnit()), 44);
  u8g2.setFont(u8g2_font_9x15_te);
  centered(String(currentWeight, 1) + " " + weightUnit(), 63);
  u8g2.setFont(u8g2_font_6x12_te);
  if (currentTrainingPhase == TR_FINISHED) {
    centered(valLanguage == 0 ? "Training beendet!" : "Workout complete!", 85);
    centered(valLanguage == 0 ? "Gut gemacht!" : "Great job!", 103);
  } else {
    centered(currentTrainingPhase == TR_PAUSE ? (valLanguage == 0 ? "Pause" : "Rest") :
      (isHoldingTarget(currentWeight, targetW) ? (valLanguage == 0 ? "Halten" : "Hold") : (valLanguage == 0 ? "GEWICHT HALTEN!" : "HOLD WEIGHT!")), 79);
    u8g2.setFont(u8g2_font_9x15_te); centered(quantity(secs, "s"), 101);
  }
  footer(valLanguage == 0 ? "Klick = Beenden" : "Click = Exit");
}
String editValue();
String menuValue(int i) {
  if (editingValue && i == mainMenuIndex) return editValue();
  if (currentState != ST_MAIN_MENU && !editingValue) return "";
  switch(i) {
    case 0: return quantity(valWeight, weightUnit());
    case 1: return quantity(valDuration,"s");
    case 2: return quantity(valPause,"s");
    case 3: return String(valSets);
    case 4: return quantity(valIncWeight,weightUnit());
    case 5: return quantity(valIncDuration,"s");
    case 6: return onOff(valBuzzerState);
    case 7: return String(valBuzzerVol)+"/5";
    case 8: return onOff(valLEDState);
    case 9: return valLEDScheme ? "CB" : "Std.";
    case 10: return !valWlanState ? "off" : WiFi.status()!=WL_CONNECTED ? (wifiPhase == WIFI_RETRY_WAIT ? "retry" : "...") : timeSynced ? "NTP" : "on";
    case 11: return !valBTState ? "off" : bleServer && bleServer->getConnectedCount() ? "OK" : "on";
    case 12: return LANG_OPT[valLanguage];
    case 13: return weightUnit();
    default: return "";
  }
}

void drawListMenu(const char** menuItems, int numItems) {
  const int VISIBLE_ROWS = 7;
  const char* title = "MENU";
  switch(currentState) {
    case ST_MAIN_MENU: title = valLanguage == 0 ? "Einstellungen" : "Settings"; break;
    case ST_SUB_INCREASE: title = valLanguage == 0 ? "Erhoehung" : "Increase"; break;
    case ST_SUB_BUZZER: title = "Buzzer"; break;
    case ST_SUB_LED: title = "LED"; break;
    case ST_SUB_CONN: title = "WLAN / BT"; break;
    case ST_SUB_PERF: title = valLanguage == 0 ? "Leistungstest" : "Performance test"; break;
    default: break;
  }
  heading(editingValue ? (valLanguage == 0 ? "Einstellungen" : "Settings") : title);
  int selected = editingValue ? mainMenuIndex : currentIndex;
  if (selected < topIndex) topIndex = selected;
  else if (selected >= topIndex + VISIBLE_ROWS) topIndex = selected - VISIBLE_ROWS + 1;
  for (int i = 0; i < VISIBLE_ROWS && topIndex+i < numItems; i++) {
    int idx = topIndex+i, y = 18+i*15;
    String value = menuValue(idx), label = menuItems[idx];
    int vx = 125 - u8g2.getUTF8Width(value.c_str());
    while (label.length() && u8g2.getUTF8Width(label.c_str()) > (value.length() ? vx-7 : 121)) label.remove(label.length()-1);
    if(idx == selected && !editingValue) { u8g2.drawBox(0,y,128,15); u8g2.setDrawColor(0); }
    u8g2.drawUTF8(3,y+11,label.c_str());
    if(idx == selected && editingValue) { u8g2.drawBox(vx-2,y,128-vx+2,15); u8g2.setDrawColor(0); }
    if(value.length()) u8g2.drawUTF8(vx,y+11,value.c_str());
    u8g2.setDrawColor(1);
  }
}
String editValue() {
  switch(currentState) {
    case ST_EDIT_WEIGHT: case ST_EDIT_INC_WEIGHT: return quantity(currentIndex, weightUnit());
    case ST_EDIT_DURATION: case ST_EDIT_PAUSE: case ST_EDIT_INC_DUR: return quantity(currentIndex,"s");
    case ST_EDIT_SETS: return quantity(currentIndex,valLanguage == 0 ? "Wdh." : "reps");
    case ST_EDIT_LANGUAGE: return LANG_OPT[currentIndex];
    case ST_EDIT_LED_SCHEME: return currentIndex ? "CB" : "Std.";
    case ST_EDIT_BUZ_VOL: return String(currentIndex) + "/5";
    default: return String(currentIndex);
  }
}

// --- MAIN ARDUINO LOOP ---
// U8g2 full buffer: 16 x 16 tiles, 8 bytes per tile.
uint8_t previousDisplay[2048];
void flushDisplayChanges() {
  uint8_t* buffer = u8g2.getBufferPtr();
  if (!previousDisplayValid) {
    u8g2.sendBuffer();
    previousDisplayValid = true;
  } else {
    // Full-width tile bands preserve SSD1327 addressing and reduce I2C traffic.
    for (int row = 0; row < 16;) {
      if (memcmp(buffer + row * 128, previousDisplay + row * 128, 128) == 0) { row++; continue; }
      int first = row++;
      while (row < 16 && memcmp(buffer + row * 128, previousDisplay + row * 128, 128) != 0) row++;
      u8g2.updateDisplayArea(0, first, 16, row - first);
    }
  }
  memcpy(previousDisplay, buffer, sizeof(previousDisplay));
}
unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_INTERVAL = 100; // 10 FPS screen refresh to save CPU overhead

// Calibration is local to the device. Append its state to preserve BLE v1 IDs.
namespace Cal {
enum Step { MENU, UNLOAD, ZERO, MASS, APPLY, LOADED, REMOVE, CHECK, REVIEW, DONE, FAILED, RAW_TEST, REPORT };
Step step = MENU;
bool tareOnly = false, cancel = false;
int choice = 0, tenths = 100;
constexpr int samples = 24;
struct Record {
  int32_t offset;
  float factor; // signed ADC counts per kg
};
Record active = {0, 106990.0f}, candidate;
const char* error = "";
uint32_t started;
int count;
int64_t sum;
long smallest, largest, noise, span;
long rawValues[samples];
bool showRange = false;
constexpr uint32_t settleMs = 1500;
constexpr long maxSpread = 10000; // raw counts, empirical guard
const char* sampleName = "";
float residual;

const char* tr(const char* de, const char* en) { return valLanguage ? en : de; }
void use(Record r) {
  active = r;
  loadcellOffset = r.offset;
  scale.set_offset(r.offset);
  scale.set_scale(r.factor);
  currentWeight = 0;
  weightFilterInitialized = false;
  isCalibrated = true;
}

void restore() {
  // The legacy calibrated flag only indicated a saved zero point.
  if (preferences.begin("app_cfg", true)) {
    Record r = {};
    bool ok = preferences.getBytesLength("lcCalV1") == sizeof(r) &&
              preferences.getBytes("lcCalV1", &r, sizeof(r)) == sizeof(r);
    preferences.end();
    if (ok && std::isfinite(r.factor) && r.factor != 0 &&
        r.offset > -8388608 && r.offset < 8388607) {
      use(r);
      return;
    }
  }
  if (isCalibrated) use({(int32_t)loadcellOffset, active.factor});
}

void go(Step next) {
  step = next;
  cancel = false;
  forceDisplayUpdate = true;
}
void enter() {
  currentState = ST_CAL;
  choice = 0;
  showRange = false;
  lastEncoderRaw = rotaryEncoder.readEncoder();
  weightFilterInitialized = false;
  currentWeight = 0;
  go(MENU);
}
void leave() {
  weightFilterInitialized = false;
  transitionToMenu(ST_TOP_MENU, 3, NUM_TOP_ITEMS);
}
void fail(const char* message) {
  error = message;
  go(FAILED);
}
void save() {
  // One NVS key keeps offset and factor together. No writes during measurement.
  if (preferences.begin("app_cfg", false)) {
    bool ok = preferences.putBytes("lcCalV1", &candidate, sizeof(candidate)) == sizeof(candidate);
    preferences.end();
    if (ok) {
      use(candidate);
      go(DONE);
      return;
    }
  }
  fail(tr("Speicherfehler", "Storage error"));
}
bool measuring() { return step == ZERO || step == LOADED || step == CHECK || step == RAW_TEST; }
void beginSample(Step next) {
  started = millis();
  showRange = false;
  sampleName = next == ZERO ? "Zero" : next == LOADED ? "Load" :
               next == CHECK ? "Check" : "Raw";
  count = -1; // discard the first conversion after the settling period
  sum = 0;
  smallest = 8388607;
  largest = -8388608;
  go(next);
}

void measure() {
  if (uint32_t(millis() - started) >= 8000) {
    fail("HX711 timeout");
    return;
  }
  if (!scale.is_ready()) return;
  long raw = scale.read();
  // Keep draining the ADC while vibrations from the click settle.
  if (uint32_t(millis() - started) < settleMs) return;
  if (count < 0) { ++count; return; }
  if (step != RAW_TEST && (raw <= -8388608 || raw >= 8388607)) {
    Serial.printf("[HX711] %s saturated %ld\n", sampleName, raw);
    fail(tr("HX711 am Anschlag", "HX711 saturated"));
    return;
  }
  if (raw < smallest) smallest = raw;
  if (raw > largest) largest = raw;
  rawValues[count] = raw;
  sum += raw;
  forceDisplayUpdate = true;
  if (++count < samples) return;
  long mean = lround(double(sum) / samples);
  long range = largest - smallest;
  showRange = true;
  Serial.printf("[HX711] %s N=%d min=%ld max=%ld mean=%ld range=%ld\n",
                sampleName, samples, smallest, largest, mean, range);
  for (int i = 0; i < samples; i += 6) {
    Serial.printf("[raw] %ld %ld %ld %ld %ld %ld\n", rawValues[i],
                  rawValues[i+1], rawValues[i+2], rawValues[i+3],
                  rawValues[i+4], rawValues[i+5]);
  }
  if (step == RAW_TEST) { go(REPORT); return; }
  if (range == 0 && (mean == 0 || mean == -1)) {
    fail(tr("HX711 pruefen", "Check HX711"));
    return;
  }

  // Heuristic stability checks, not a sensor accuracy specification.
  if (range > maxSpread) {
    fail(tr("Signal unruhig", "Unstable signal"));
    return;
  }
  if (step == ZERO) {
    candidate = active;
    candidate.offset = mean;
    noise = range;
    go(tareOnly ? REVIEW : MASS);
  } else if (step == LOADED) {
    span = mean - candidate.offset;
    if (labs(span) < 200 || labs(span) < 50L * (noise + range)) {
      fail(tr("Signal zu schwach", "Weak/noisy signal"));
      return;
    }
    candidate.factor = float(span * 10.0 / tenths);
    go(REMOVE);
  } else {
    residual = (mean - candidate.offset) / candidate.factor;
    if (range * 50L > labs(span) || labs(mean - candidate.offset) * 50L > labs(span)) {
      fail(tr("Nullpunkt pruefen", "Check zero return"));
      return;
    }
    go(REVIEW);
  }
}

void input(long delta, bool click) {
  if (delta) {
    if (step == MENU) choice = (choice + delta % 4 + 4) % 4;
    else if (step == MASS) tenths = constrain(tenths - delta, 1L, 1500L);
    else if (!measuring() && step != FAILED && step != DONE) cancel = !cancel;
    forceDisplayUpdate = true;
  }
  if (!click) return;
  if (measuring() || cancel || step == REPORT || step == DONE || step == FAILED) { leave(); return; }
  switch (step) {
    case MENU:
      if (choice == 3) { leave(); return; }
      if (choice == 2) { tareOnly = false; beginSample(RAW_TEST); return; }
      tareOnly = choice == 1;
      go(UNLOAD);
      break;
    case UNLOAD: beginSample(ZERO); break;
    case MASS: go(APPLY); break;
    case APPLY: beginSample(LOADED); break;
    case REMOVE: beginSample(CHECK); break;
    case REVIEW: save(); break;
    default: break;
  }
}

String massText() {
  return String(tenths / 10) + (valLanguage ? "." : ",") + String(tenths % 10) + " kg";
}
void draw() {
  u8g2.clearBuffer();
  heading(step != MENU && tareOnly ? tr("TARA", "TARE") : tr("KALIBRIERUNG", "CALIBRATION"));
  const char* abortLabel = tr("Klick: Abbruch", "Click: Cancel");
  if (step == MENU) {
    const char* items[] = {tr("Kalibrieren", "Calibrate"), tr("Nur Tara", "Tare only"), tr("Rohwerttest", "Raw test"), tr("Zurueck", "Back")};
    for (int i=0; i<4; ++i) {
      if (i == choice) { u8g2.drawBox(0, 21+i*22, 128, 20); u8g2.setDrawColor(0); }
      centered(items[i], 35+i*22);
      u8g2.setDrawColor(1);
    }
    footer(tr("Klick: Auswahl", "Click: Select"));
  } else if (measuring()) {
    centered(step == RAW_TEST ? tr("Rohwerttest", "Raw test") : step == ZERO ? tr("Nullpunkt", "Zero") : step == LOADED ?
             tr("Unter Last", "Loaded") : tr("Nullkontrolle", "Check zero"), 39);
    centered(tr("Ruhig halten", "Hold still"), 61);
    u8g2.drawFrame(9, 78, 110, 12);
    if (count > 0) u8g2.drawBox(11,80,106*count/samples,8);
    footer(abortLabel);
  } else if (step == MASS) {
    centered(tr("Referenzgewicht", "Reference mass"), 37);
    u8g2.setFont(u8g2_font_9x15_te);
    centered(massText(), 65);
    u8g2.setFont(u8g2_font_6x12_te);
    centered(tr("Schritt 0,1 kg", "Step 0.1 kg"), 93);
    footer(tr("Klick: Weiter", "Click: Next"));
  } else if (step == REPORT || (step == FAILED && showRange)) {
    centered(step == FAILED ? error : tr("Rohwerte", "Raw counts"), 31);
    centered(String("Min ") + smallest, 48);
    centered(String("Max ") + largest, 64);
    centered(String(tr("Spanne ", "Range ")) + (largest - smallest), 80);
    centered(step == FAILED ? String(tr("Unveraendert", "No changes")) :
             String(tr("Mittel ", "Mean ")) + long(sum/samples), 98);
    footer(tr("Klick: Menue", "Click: Menu"));
  } else if (step == FAILED || step == DONE) {
    centered(step == DONE ? tr("Gespeichert", "Saved") : error, 50);
    centered(step == DONE ? tr("Waage pruefen", "Verify scale") : tr("Unveraendert", "No changes"), 78);
    footer(tr("Klick: Menue", "Click: Menu"));
  } else {
    if (step == REVIEW) {
      centered(String("Offset ") + candidate.offset, 37);
      centered(String("ADC/kg ") + String(candidate.factor, 2), 57);
      if (!tareOnly) centered(String("Rest ") + String(residual, 3) + " kg", 77);
    } else {
      centered(step == APPLY ? massText() : tr("Ganz entlasten", "Remove load"), 43);
      centered(step == APPLY ? tr("Last anbringen", "Apply load") :
               step == REMOVE ? tr("Nullkontrolle", "Check zero") : tr("Nullpunkt", "Zero"), 69);
    }
    centered(tr("Dreh: Abbruch/Wahl", "Turn: cancel/select"), 99);
    footer(cancel ? abortLabel : step == REVIEW ? tr("Klick: Speichern", "Click: Save") :
           tr("Klick: Messen", "Click: Measure"));
  }
  flushDisplayChanges();
}
void tick() {
  long raw = rotaryEncoder.readEncoder();
  long delta = raw - lastEncoderRaw;
  lastEncoderRaw = raw;
  input(delta, rotaryEncoder.isEncoderButtonClicked());
  if (currentState != ST_CAL) return;
  if (measuring()) measure();
  if (forceDisplayUpdate) { forceDisplayUpdate = false; draw(); }
}
} // namespace Cal

namespace Sync {
void preview() {
  u8g2.clearBuffer();
  heading(valLanguage ? "APP / NEW PLAN" : "APP / NEUER PLAN");
  const char* unit=proposed.unit ? " lbs" : " kg";
  centered(String(proposed.weight)+unit+"   x "+proposed.sets,34);
  centered(String(valLanguage?"Hold ":"Halten ")+proposed.hold+" s",50);
  centered(String("Pause ")+proposed.rest+" s",66);
  centered(String(valLanguage?"Step ":"Je Satz ")+proposed.dw+unit,82);
  centered(String(valLanguage?"Step ":"Je Satz ")+proposed.dt+" s",98);
  footer(accept ? (valLanguage?"Click: Save":"Klick: Speichern") :
                  (valLanguage?"Click: Reject":"Klick: Ablehnen"));
  flushDisplayChanges();
}
void finish(Result result) {
  respond(result);
  showing=false;
  lastEncoderRaw=rotaryEncoder.readEncoder();
  forceDisplayUpdate=true;
}
bool tick() {
  if (!inbox) return false;
  Request r;
  const bool received = xQueueReceive(inbox,&r,0)==pdTRUE;
  const bool linked = bleRunning && bleServer && bleServer->getConnectedCount()==1;
  if (!showing) {
    if (!received || !linked) return false;
    token=r.bytes[1];
    if (currentState!=ST_TOP_MENU && currentState!=ST_MAIN_MENU) {
      respond(BUSY); return false;
    }
    memcpy(&base,r.bytes+2,4);
    memcpy(&proposed,r.bytes+6,sizeof(proposed));
    if (r.bytes[0]!=1 || !validPlan(proposed)) { respond(INVALID); return false; }
    if (base!=planTag(currentPlan())) { respond(STALE); return false; }
    showing=true;
    accept=false;
    since=millis();
    lastEncoderRaw=rotaryEncoder.readEncoder();
    respond(WAITING);
    preview();
    return true;
  }
  if (!linked || uint32_t(millis()-since)>=30000) { finish(EXPIRED); return true; }
  long raw=rotaryEncoder.readEncoder();
  if (raw!=lastEncoderRaw) {
    lastEncoderRaw=raw;
    accept=!accept;
    preview();
  }
  if (!rotaryEncoder.isEncoderButtonClicked()) return true;
  if (!accept) { finish(REJECTED); return true; }
  if (base!=planTag(currentPlan())) { finish(STALE); return true; }
  if (!preferences.begin("app_cfg",false)) { finish(STORAGE); return true; }
  bool ok=preferences.putBytes("planV1",&proposed,sizeof(proposed))==sizeof(proposed);
  preferences.end();
  if (!ok) { finish(STORAGE); return true; }
  applyPlan(proposed);
  lastBleUpdate=millis()-100;
  updateBLE(); // publish new config before the success acknowledgement
  finish(SAVED);
  return true;
}
} // namespace Sync

void loop() {
  // 1. Process real-time sensor data constantly
  if (currentState != ST_CAL && isCalibrated) updateLoadCell();

  updateWiFi();
  // Keep the valid system clock even when the radio is disabled.
  bool validTime = time(nullptr) >= 1704067200;
  if (validTime != timeSynced) {
    timeSynced = validTime;
    forceDisplayUpdate = true;
    if (timeSynced) Serial.println("[WiFi] System time valid");
  }
  updateBLE();
  if (Sync::tick()) { delay(1); return; }
  if (currentState == ST_CAL) {
    Cal::tick();
    delay(1);
    return;
  }

  // 3. Process UI Inputs
  long raw = rotaryEncoder.readEncoder();
  long delta = raw - lastEncoderRaw;
  lastEncoderRaw = raw;
  if (delta != 0) {
    // Ignore rotation on screens that do not use a selection.
    if (currentState != ST_TRAINING && currentState != ST_SCALE_READ &&
        currentState != ST_PERF_START && currentState != ST_PERF_RESULTS &&
        currentState != ST_CONN_STATUS) {
      long next = currentIndex + (editingValue ? -delta : delta);
      if (wrapSelection) {
        long count = selectionMax - selectionMin + 1;
        next = selectionMin + ((next - selectionMin) % count + count) % count;
      } else {
        next = constrain(next, (long)selectionMin, (long)selectionMax);
      }
      if (next != currentIndex) {
        currentIndex = next;
        forceDisplayUpdate = true;
      }
    }
  }
  if (rotaryEncoder.isEncoderButtonClicked()) {
    handleButtonClick();
    forceDisplayUpdate = true;
    // Cal::tick owns the screen from now on. Do not consume its first redraw
    // in the regular renderer or process the entry click a second time.
    if (currentState == ST_CAL) {
      Cal::draw();
      forceDisplayUpdate = false;
      delay(1);
      return;
    }
  }

  // 4. Update core logic based on current screen.
  // Deliberately NOT gated behind the display-refresh interval below —
  // see the long comment above updateTrainingLogic() for why that matters
  // for countdown accuracy.
  if (currentState == ST_TRAINING) updateTrainingLogic();
  if (currentState == ST_PERF_START) updatePerformanceTestLogic();

  // 5. Update UI (Display & LEDs) at restricted interval (10 FPS) OR
  // if forced by a synchronized logic event (e.g. buzzer played)
  // Static menus only redraw on input. Live screens keep their timed refresh.
  bool liveScreen = currentState == ST_TRAINING || currentState == ST_SCALE_READ ||
                    currentState == ST_PERF_START || currentState == ST_CONN_STATUS ||
                    currentState == ST_SUB_CONN || currentState == ST_MAIN_MENU;
  if ((liveScreen && millis() - lastDisplayUpdate >= DISPLAY_INTERVAL) || forceDisplayUpdate) {
    lastDisplayUpdate = millis();
    forceDisplayUpdate = false; // Reset the manual trigger

    updateLEDs();
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x12_te);

    // Select the correct render path depending on application state
    switch (currentState) {
      // Standard List Menus
      case ST_TOP_MENU: drawListMenu(valLanguage == 0 ? TOP_MENU_DE : TOP_MENU_EN, NUM_TOP_ITEMS); break;
      case ST_MAIN_MENU: drawListMenu(valLanguage == 0 ? MAIN_MENU_DE : MAIN_MENU_EN, NUM_MAIN_ITEMS); break;
      case ST_SUB_INCREASE: drawListMenu(valLanguage == 0 ? SUB_INC_DE : SUB_INC_EN, NUM_SUB_INC_ITEMS); break;
      case ST_SUB_BUZZER: drawListMenu(valLanguage == 0 ? SUB_BUZ_DE : SUB_BUZ_EN, NUM_SUB_BUZ_ITEMS); break;
      case ST_SUB_LED: drawListMenu(valLanguage == 0 ? SUB_LED_DE : SUB_LED_EN, NUM_SUB_LED_ITEMS); break;
      case ST_SUB_PERF: drawListMenu(valLanguage == 0 ? SUB_PERF_DE : SUB_PERF_EN, NUM_SUB_PERF_ITEMS); break;
      case ST_SUB_CONN: drawListMenu(valLanguage == 0 ? SUB_CONN_DE : SUB_CONN_EN, NUM_SUB_CONN_ITEMS); break;

      // Active Workout Screen
      case ST_TRAINING: drawTrainingScreen(); break;

      // Live Scale Display
      case ST_SCALE_READ:
        heading(valLanguage == 0 ? "WAAGE" : "SCALE");
        u8g2.setFont(u8g2_font_9x15_te);
        centered(String(currentWeight, 1) + " " + weightUnit(), 70);
        footer(valLanguage == 0 ? "Klick = Zurueck" : "Click = Back");
        break;

      // WiFi/BT Connection Status Screen
      // [FIX] This screen previously ignored valLanguage entirely and always
      // showed German text, unlike every other screen in the app.
      case ST_CONN_STATUS:
        u8g2.setCursor(0, 15); u8g2.print(valLanguage == 0 ? "WLAN Status:" : "WiFi Status:");
        u8g2.setCursor(0, 30);
        if (WiFi.status() == WL_CONNECTED) {
          u8g2.print(valLanguage == 0 ? "Verbunden!" : "Connected!");
          u8g2.setCursor(0, 45); u8g2.print(WiFi.localIP().toString().c_str());
        } else {
          if (valWlanState == 1) u8g2.print(valLanguage == 0 ? "Verbinde..." : "Connecting...");
          else u8g2.print(valLanguage == 0 ? "WLAN ist AUS" : "WiFi is OFF");
        }
        footer(valLanguage == 0 ? "Klick = Zurueck" : "Click = Back");
        break;

      // Performance Test Action Screen (Countdown & Tracking)
      case ST_PERF_START:
        if (perfPhase == 1) { // Render Countdown
          int cd = 3 - ((millis() - perfTimer) / 1000);
          u8g2.setFont(u8g2_font_9x15_te);
          // [FIX] Both language branches previously printed the identical
          // English text ("START IN: ") — the ternary had no effect.
          centered("START IN", 40); centered(quantity(cd, "s"), 76);
          u8g2.setFont(u8g2_font_6x12_te);
        } else { // Render live pull stats
          // [FIX] The whole live-tracking screen previously ignored
          // valLanguage too — now consistent with the rest of the app.
          u8g2.setCursor(0, 15); u8g2.print(valLanguage == 0 ? "ZIEHEN!" : "PULL!");
          centered(valLanguage == 0 ? "Aktuell" : "Current", 34);
           u8g2.setFont(u8g2_font_9x15_te); centered(String(currentWeight, 1) + " " + weightUnit(), 56);
           u8g2.setFont(u8g2_font_6x12_te);
          centered(String("Max: ") + String(perfMaxWeight, 1) + " " + weightUnit(), 84);
          footer(valLanguage == 0 ? "Klick = Stopp" : "Click = Stop");
        }
        break;

      // Performance Test Graph Screen
      case ST_PERF_RESULTS:
        u8g2.setCursor(0, 10); u8g2.print("Max: "); u8g2.print(perfMaxWeight, 1); u8g2.print(valUnit == 0 ? " kg" : " lbs");
        if (perfMaxWeight > 0) {
          // Iterate over recorded points and draw lines between them to form a graph
          for(int i = 1; i < perfCurveCount; i++) {
            // Map values: Max Y height is 90px (drawn bottom-up)
            int y1 = 108 - (int)((perfCurve[i-1] / perfMaxWeight) * 90.0);
            int y2 = 108 - (int)((perfCurve[i] / perfMaxWeight) * 90.0);
            u8g2.drawLine(i-1, y1, i, y2); // X-axis spans 0 to 127 pixels (1 point per pixel)
          }
        }
        break;

      // Scrolling Leaderboard Screen
      case ST_PERF_LEADERBOARD:
        {
          u8g2.setCursor(0, 12); u8g2.print("LEADERBOARD");

          // Render four entries per page
          for(int i = 0; i < 4; i++) {
            int p = currentIndex + i;
            if(p >= MAX_LEADERBOARD || leaderboard[p].maxWeight <= 0) break; // End of list

            int yBase = 29 + (i * 25);

            // Render Rank & Weight
            u8g2.setCursor(0, yBase);
            u8g2.print(p+1); u8g2.print(". ");
            u8g2.print(leaderboard[p].maxWeight, 1); u8g2.print(valUnit == 0 ? " kg" : " lbs");

            // Render Date & Time under the weight
            u8g2.setCursor(18, yBase + 11);
            if (leaderboard[p].timestamp >= 1704067200) { // Plausible NTP time check
              struct tm * timeinfo = localtime(&leaderboard[p].timestamp);
              char tBuf[24];
              strftime(tBuf, sizeof(tBuf), "%d.%m.%y %H:%M", timeinfo);
              u8g2.print(tBuf);
            } else {
              u8g2.print("--.--.-- --:--"); // Fallback if no network time was acquired
            }
          }
        }
        break;

      default:
        drawListMenu(valLanguage == 0 ? MAIN_MENU_DE : MAIN_MENU_EN, NUM_MAIN_ITEMS);
        break;
    }
    // Push only changed display areas.
    flushDisplayChanges();
  }

  // Yield to FreeRTOS without adding a 10 ms input polling delay.
  delay(1);
}
//test comment