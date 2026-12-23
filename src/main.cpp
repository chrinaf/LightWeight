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
 *    - Aktiver 5V-Buzzer (externer Treiber)
 *    - BLE-Zeitsynchronisation für Leaderboard-Zeitstempel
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
#include <esp_ota_ops.h>
#ifndef LW_VERSION
#define LW_VERSION "0.10.0"
#endif
#include <mbedtls/sha256.h>
#include <cstring>
#include <U8g2lib.h>
#include <Wire.h>
#include <soc/soc.h>
#include <soc/gpio_reg.h>
#include <driver/ledc.h>
#include <esp_timer.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include <sys/time.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <NimBLEDevice.h>
#include <cmath>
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

// Count complete four-edge Gray cycles. A reversal cancels partial motion.
namespace Dial {
volatile long position=0;
volatile int prev=0, edges=0;
int IRAM_ATTR phase() {
  uint32_t pins=REG_READ(GPIO_IN_REG);
  int a=(pins >> ROTARY_ENCODER_A_PIN)&1;
  int b=(pins >> ROTARY_ENCODER_B_PIN)&1;
  return (b<<1) | (a^b); // 00, 10, 11, 01
}
void IRAM_ATTR edge() {
  int now=phase(), delta=(now-prev+4)%4;
  prev=now;
  if (delta==2) edges=0;
  else if (delta==1) ++edges;
  else if (delta==3) --edges;
  if (edges>=4) { ++position; edges=0; }
  if (edges<=-4) { --position; edges=0; }
}
void begin() {
  pinMode(ROTARY_ENCODER_A_PIN,INPUT_PULLUP);
  pinMode(ROTARY_ENCODER_B_PIN,INPUT_PULLUP);
  pinMode(ROTARY_ENCODER_BUTTON_PIN,INPUT_PULLUP);
  prev=phase();
  attachInterrupt(ROTARY_ENCODER_A_PIN,edge,CHANGE);
  attachInterrupt(ROTARY_ENCODER_B_PIN,edge,CHANGE);
}
long readEncoder() { return position; }
bool isEncoderButtonClicked() {
  static bool raw=false,stable=false;
  static uint32_t since=0;
  bool down=digitalRead(ROTARY_ENCODER_BUTTON_PIN)==LOW;
  if(raw!=down) { raw=down; since=millis(); }
  if(stable==raw || uint32_t(millis()-since)<24) return false;
  stable=raw;
  return stable;
}
}

// --- DISPLAY SETUP ---
// Initialization of the 128x128 OLED display using I2C (Hardware Pins 9=SCL, 8=SDA)
U8G2_SSD1327_WS_128X128_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, 9, 8);


// --- LANGUAGES & TEXT ARRAYS ---
int valLanguage = 0; // 0 = German, 1 = English

// TOP MENU (Main entry points)
const char* TOP_MENU_DE[] = {"Training starten", "Waage", "Leistungstest", "Kalibrierung", "Einstellungen"};
const char* TOP_MENU_EN[] = {"Start Training", "Scale", "Performance test", "Calibration", "Settings"};
const int NUM_TOP_ITEMS = 5;

// SETTINGS MENU (Main Menu)
const char* MAIN_MENU_DE[] = {"Gewicht", "Dauer", "Pause", "Saetze", "Gew. +", "Zeit +", "Buzzer", "Lautstaerke", "LED", "LED-Schema", "Uhrzeit", "BLE", "Sprache", "Einheiten", "Timer", "Toleranz", "Zurueck"};
const char* MAIN_MENU_EN[] = {"Weight", "Duration", "Pause", "Sets", "Weight +", "Time +", "Buzzer", "Volume", "LED", "LED scheme", "Clock", "BLE", "Language", "Units", "Timer", "Tolerance", "Back"};
const int NUM_MAIN_ITEMS = 17;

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

int valBTState = 0;
int valUnit = 0;
int valFreeRun=0, valTolerance=10;
uint32_t lastFresh=0, warningSince=0;
bool planWarning=false;
bool sensorFresh() { return weightFilterInitialized && uint32_t(millis()-lastFresh)<750; }
int64_t pendingUs[15]={};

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
struct SavedCurve { uint16_t count; uint16_t samples[128]; };
SavedCurve curves[MAX_LEADERBOARD] = {};
struct ScoreArchive { LbEntry entries[MAX_LEADERBOARD]; SavedCurve curves[MAX_LEADERBOARD]; };
static ScoreArchive archive;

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
  ST_EDIT_LANGUAGE, ST_CAL, ST_EDIT_TIMING, ST_EDIT_TOL
};

AppState currentState = ST_TOP_MENU; // Start application in the Top Menu

// Variables to keep track of menu scrolling and selection
int currentIndex = 0;
int topIndex = 0;
int mainMenuIndex = 0;
int subMenuIndex = 0;
bool timeSynced = false;
 // Flag to check if NTP time was successfully fetched

// Dedicated LEDC channel for the active buzzer. Volume is a duty-cycle preset.
namespace Sound {
bool ready=false, playing=false;
uint32_t began, lengthMs, nextChime;
int chimes=0;
void begin() {
  ledc_timer_config_t timer={};
  timer.speed_mode=LEDC_LOW_SPEED_MODE;
  timer.duty_resolution=LEDC_TIMER_10_BIT;
  timer.timer_num=LEDC_TIMER_0;
  timer.freq_hz=2000;
  timer.clk_cfg=LEDC_AUTO_CLK;
  ledc_channel_config_t out={};
  out.gpio_num=BUZZER_PIN;
  out.speed_mode=LEDC_LOW_SPEED_MODE;
  out.channel=LEDC_CHANNEL_0;
  out.timer_sel=LEDC_TIMER_0;
  ready=ledc_timer_config(&timer)==ESP_OK && ledc_channel_config(&out)==ESP_OK;
#if ARDUINO_USB_CDC_ON_BOOT
  if(!ready) Serial.println("[PWM] init failed");
#endif
}
void duty(int value) {
  if(!ready) return;
  ledc_set_duty(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0,value);
  ledc_update_duty(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0);
}
void mute() { duty(0); playing=false; chimes=0; }
void emit(int hz,int ms,int volume) {
  if (!ready || !valBuzzerState) return;
  const int levels[]={205,410,614,819,1023};
  (void)hz;
  ledc_set_freq(LEDC_LOW_SPEED_MODE,LEDC_TIMER_0,100);
  duty(levels[constrain(volume,1,5)-1]);
  playing=true; began=millis(); lengthMs=ms;
}
void tick() {
  if (!valBuzzerState) { if(playing||chimes) mute(); return; }
  if (playing && uint32_t(millis()-began)>=lengthMs) { duty(0); playing=false; }
  if (chimes && int32_t(millis()-nextChime)>=0) {
    --chimes; emit(FINISH_BEEP_FREQ_HZ,FINISH_BEEP_ON_MS,valBuzzerVol);
    nextChime=millis()+FINISH_BEEP_GAP_MS;
  }
}
}
void playBeep(int hz,int ms) { Sound::chimes=0; Sound::emit(hz,ms,valBuzzerVol); }
void playFinishBeeps() {
  Sound::chimes=valBuzzerState?FINISH_BEEP_COUNT:0;
  Sound::nextChime=millis();
}

// --- MEMORY FUNCTIONS ---
// [FIX] Split the old single saveSettings() into two granular functions.
// Previously, changing a single setting (e.g. buzzer volume) also rewrote
// the entire leaderboard blob on every save, even though it hadn't
// changed — extra flash wear and extra blocking time for no reason.
// Now each caller only writes what actually changed.

// Writes the small, frequently-changed configuration values to flash.
// Called whenever the user confirms a change in the settings menu.
// Fixed 14-byte payload shared with Dart. ESP32-C3 uses little endian.
struct __attribute__((packed)) Plan {
  int16_t weight, hold, rest;
  uint8_t sets;
  int8_t dw, dt;
  uint8_t flags, tolerance, volume, language, reserved;
};
static_assert(sizeof(Plan)==14,"Plan layout");
enum Options { LBS=1, FREE_RUN=2, ACCESSIBLE=4, LIGHTS=8, SOUND=16, NETWORK=32 };
Plan currentPlan() {
  return {int16_t(valWeight),int16_t(valDuration),int16_t(valPause),uint8_t(valSets),
    int8_t(valIncWeight),int8_t(valIncDuration),
    uint8_t(valUnit | valFreeRun*2 | valLEDScheme*4 | valLEDState*8 | valBuzzerState*16),
    uint8_t(valTolerance),uint8_t(valBuzzerVol),uint8_t(valLanguage),0};
}
bool validPlan(const Plan& p) {
  bool lb=p.flags & LBS;
  int minimum=lb?2:1, maximum=lb?330:150;
  int last=p.weight+(int(p.sets)-1)*p.dw;
  return p.weight>=minimum && p.weight<=maximum && last>=minimum && last<=maximum &&
    p.hold>=1 && p.hold<=300 && p.rest>=1 && p.rest<=300 && p.sets>=1 && p.sets<=20 &&
    abs(int(p.dw))<=(lb?66:30) && abs(int(p.dt))<=30 && p.hold+(p.sets-1)*p.dt>=1 &&
    p.flags<32 && p.tolerance>=2 && p.tolerance<=20 && p.volume>=1 && p.volume<=5 &&
    p.language<2 && p.reserved==0;
}
void applyPlan(const Plan& p) {
  if (valUnit!=(p.flags & LBS)) { currentWeight=0; weightFilterInitialized=false; }
  valWeight=p.weight; valDuration=p.hold; valPause=p.rest; valSets=p.sets;
  valIncWeight=p.dw; valIncDuration=p.dt; valUnit=p.flags & LBS;
  valFreeRun=bool(p.flags & FREE_RUN); valLEDScheme=bool(p.flags & ACCESSIBLE);
  valLEDState=bool(p.flags & LIGHTS); valBuzzerState=bool(p.flags & SOUND);
   valBuzzerVol=p.volume;
  valLanguage=p.language; valTolerance=p.tolerance;
}
uint32_t planTag(const Plan& p) {
  uint32_t tag=5381;
  auto bytes=reinterpret_cast<const uint8_t*>(&p);
  for (size_t i=0;i<sizeof(p);++i) tag=tag*33u+bytes[i];
  return tag;
}
bool countsTime(bool freeRun, bool fresh, float weight, int goal, int tol) {
  return freeRun || (fresh && weight >= goal*(100-tol)/100.0f);
}
int zoneFor(float weight, int goal, int tol) {
  if (weight < goal*(100-tol)/100.0f) return 0;
  return weight > goal*(100+tol)/100.0f ? 2 : 1;
}

void warnPlan() {
  planWarning=true; warningSince=millis(); forceDisplayUpdate=true;
}
bool saveConfig() {
  const Plan p=currentPlan();
  if (!preferences.begin("app_cfg", false)) return false;
  bool ok=preferences.putBytes("planV2",&p,sizeof(p))==sizeof(p);
  if(ok && preferences.getInt("btState",0)!=valBTState) ok=preferences.putInt("btState",valBTState)==sizeof(int);
  preferences.end();
  return ok;
}
// Writes only the leaderboard array to flash. Called after a new high score.
void saveLeaderboard() {
  preferences.begin("app_cfg", false);
  memcpy(archive.entries, leaderboard, sizeof(leaderboard));
  memcpy(archive.curves, curves, sizeof(curves));
  if (preferences.putBytes("scoresV7", &archive, sizeof(archive)) != sizeof(archive)) {
    Serial.println("Leaderboard storage failed");
  }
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

  valBTState = preferences.getInt("btState", 0);
  valLanguage = preferences.getInt("lang", 0);
  valUnit = preferences.getInt("unit", 0);
  Plan stored;
  if (preferences.getBytesLength("planV2")==sizeof(stored) &&
      preferences.getBytes("planV2",&stored,sizeof(stored))==sizeof(stored) &&
      (stored.flags &= ~NETWORK, validPlan(stored))) {
    applyPlan(stored);
  } else {
    int16_t legacy[7];
    if (preferences.getBytesLength("planV1")==sizeof(legacy) &&
        preferences.getBytes("planV1",legacy,sizeof(legacy))==sizeof(legacy)) {
      valWeight=legacy[0]; valDuration=legacy[1]; valPause=legacy[2]; valSets=legacy[3];
      valIncWeight=legacy[4]; valIncDuration=legacy[5]; valUnit=legacy[6];
    }
    valBuzzerVol=constrain(valBuzzerVol,1,5);
    valLanguage=valLanguage==1; valLEDScheme=valLEDScheme==1;
    if (!validPlan(currentPlan())) {
      valWeight=3; valDuration=valPause=valSets=5; valIncWeight=valIncDuration=valUnit=0;
      warnPlan();
    }
  }
  loadcellOffset = preferences.getLong("lcOffset", 0); // Load calibration offset
  // [FIX] Dedicated flag instead of inferring "never calibrated" from
  // offset == 0 (a device whose real offset happens to be exactly 0 would
  // otherwise re-tare itself on every single boot).
  isCalibrated = preferences.getBool("calibrated", false);

  // Load leaderboard. If size mismatches or doesn't exist, fill with 0
  if (preferences.getBytesLength("scoresV7") == sizeof(archive) && preferences.getBytes("scoresV7", &archive, sizeof(archive)) == sizeof(archive)) {
    memcpy(leaderboard, archive.entries, sizeof(leaderboard));
    memcpy(curves, archive.curves, sizeof(curves));
    for (auto &c : curves) if (c.count > 128) c.count = 0;
  } else if (preferences.getBytesLength("leaderboard") == sizeof(leaderboard)) {
    preferences.getBytes("leaderboard", leaderboard, sizeof(leaderboard));
  } else {
    for(int i=0; i<MAX_LEADERBOARD; i++) leaderboard[i].maxWeight = 0;
  }
  preferences.end();
}

// --- NETWORK FUNCTIONS ---
// BLE v1: read/notify telemetry, 20-byte little-endian packet.
NimBLEServer* bleServer = nullptr;
NimBLECharacteristic* bleLive = nullptr;
NimBLECharacteristic* bleConfig = nullptr;
NimBLECharacteristic* settingsV2=nullptr;
NimBLECharacteristic* scores=nullptr;
NimBLECharacteristic* curveChars[MAX_LEADERBOARD]={};
bool scoresDirty=true;
bool bleRunning = false;
unsigned long lastBleUpdate = 0;
namespace Sync {
struct Request { uint8_t bytes[20]; };
QueueHandle_t inbox = nullptr;
NimBLECharacteristic* reply = nullptr;
Plan proposed;
uint32_t since, base;
uint8_t token;
bool showing=false, accept=false;
enum Result : uint8_t { WAITING=1, SAVED, REJECTED, BUSY, INVALID, STALE, STORAGE, EXPIRED };
class Receiver : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c) override {
    auto packet=c->getValue();
    if (packet.length()!=20 || !inbox) return;
    Request r;
    memcpy(r.bytes,packet.c_str(),20);
    xQueueSend(inbox,&r,0);
  }
};
void setupService(NimBLEService* service) {
  inbox=xQueueCreate(1,sizeof(Request));
  if (!inbox) return;
  reply=service->createCharacteristic("7e570005-5a10-4a80-9000-000000000001",NIMBLE_PROPERTY::READ);
  auto cmd=service->createCharacteristic("7e570004-5a10-4a80-9000-000000000001",NIMBLE_PROPERTY::WRITE);
  static Receiver receiver;
  cmd->setCallbacks(&receiver);
  uint8_t empty[3]={2,0,0};
  reply->setValue(empty,3);
}
void respond(Result result) {
  uint8_t ack[3]={2,token,uint8_t(result)};
  reply->setValue(ack,3);
}
} // namespace Sync

namespace Ota { void setupService(NimBLEService*); bool tick(); }
void manageBLE() {
  if (valBTState && !bleRunning) {
    if (!bleServer) {
      NimBLEDevice::init("GripTrainer");
      NimBLEDevice::setMTU(247);
      bleServer = NimBLEDevice::createServer();
      auto* service = bleServer->createService("7e570001-5a10-4a80-9000-000000000001");
      bleLive = service->createCharacteristic("7e570002-5a10-4a80-9000-000000000001", NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);

      bleConfig = service->createCharacteristic("7e570003-5a10-4a80-9000-000000000001", NIMBLE_PROPERTY::READ);
      settingsV2=service->createCharacteristic("7e570006-5a10-4a80-9000-000000000001",NIMBLE_PROPERTY::READ);
      scores=service->createCharacteristic("7e570007-5a10-4a80-9000-000000000001",NIMBLE_PROPERTY::READ);
      for (int i=0;i<MAX_LEADERBOARD;i++) {
        char uuid[37]; snprintf(uuid,sizeof(uuid),"7e5700%02x-5a10-4a80-9000-000000000001",16+i);
        curveChars[i]=service->createCharacteristic(uuid,NIMBLE_PROPERTY::READ);
      }
      Sync::setupService(service);
      Ota::setupService(service);
      service->start();
      NimBLEDevice::getAdvertising()->addServiceUUID(service->getUUID());
      NimBLEDevice::getAdvertising()->setScanResponse(true);
    }
    NimBLEDevice::startAdvertising();
    bleRunning = true;
  } else if (!valBTState && bleRunning) {
    NimBLEDevice::getAdvertising()->stop();
    // Disconnect existing client; controller remains initialized for re-enable.
    if (bleServer->getConnectedCount()) bleServer->disconnect(bleServer->getPeerDevices().front());
    bleRunning = false;
  }
}
void updateBLE() {
  static bool wasConnected = false;
  if (!bleRunning) { wasConnected = false; return; }
  bool connected = bleServer->getConnectedCount() > 0;
  if (wasConnected && !connected) NimBLEDevice::startAdvertising();
  wasConnected = connected;
  static uint32_t sentFresh=0;
  static bool sentSample=false;
  const bool fast=currentState==ST_SCALE_READ || currentState==ST_PERF_START;
  const uint32_t since=uint32_t(millis()-lastBleUpdate);
  if (since < (fast ? 50u : 100u)) return;
  const bool fresh=sensorFresh() && (!fast || !sentSample || sentFresh!=lastFresh);
  if (fast && !fresh && since<250) return;
  if (fresh) { sentFresh=lastFresh; sentSample=true; }
  lastBleUpdate = millis();
  // ESP32-C3 is little-endian; fixed layout, no padding.
  uint8_t packet[20] = {};
  packet[0] = 1; packet[1] = (uint8_t)currentState;
  packet[2] = (uint8_t)currentTrainingPhase; packet[3] = (uint8_t)currentSet;
  float kg = valUnit ? currentWeight / 2.20462f : currentWeight;
  uint32_t ms = millis(), remaining = timeRemainingMs > 0 ? timeRemainingMs : 0;
  memcpy(packet+4, &kg, 4); memcpy(packet+8, &ms, 4); memcpy(packet+12, &remaining, 4);
  packet[16] = valSets; packet[17] = perfPhase; packet[18] = fresh; packet[19] = valUnit;
  bleLive->setValue(packet, sizeof(packet));
  if (connected) bleLive->notify();
  int16_t cfg[] = { (int16_t)valWeight, (int16_t)valDuration, (int16_t)valPause, (int16_t)valSets, (int16_t)valIncWeight, (int16_t)valIncDuration, (int16_t)valUnit, (int16_t)valBuzzerState, (int16_t)valLEDState, (int16_t)valLanguage };
  bleConfig->setValue((uint8_t*)cfg, sizeof(cfg));
  Plan p=currentPlan();
  uint8_t bytes[20]={2,0};
  uint32_t tag=planTag(p);
  memcpy(bytes+2,&tag,4); memcpy(bytes+6,&p,14);
  settingsV2->setValue(bytes,20);
  if(scoresDirty) {
    uint8_t list[121]={1};
    for(int i=0;i<15;i++) {
      uint32_t stamp=leaderboard[i].timestamp>=1704067200 ? uint32_t(leaderboard[i].timestamp) : 0;
      memcpy(list+1+8*i,&leaderboard[i].maxWeight,4);
      memcpy(list+5+8*i,&stamp,4);
    }
    for(int i=0;i<MAX_LEADERBOARD;i++) {
      uint8_t data[266]={};
      memcpy(data,list+1+8*i,8);
      memcpy(data+8,&curves[i].count,2);
      memcpy(data+10,curves[i].samples,2*curves[i].count);
      curveChars[i]->setValue(data,10+2*curves[i].count);
    }
    scores->setValue(list,sizeof(list)); scoresDirty=false;
  }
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
  wrapSelection = (newState == ST_EDIT_TIMING || newState == ST_EDIT_LANGUAGE || newState == ST_EDIT_LED_SCHEME);
  selectionMin = minVal;
  selectionMax = maxVal;
  currentIndex = constrain(currentValue, minVal, maxVal);
  lastEncoderRaw = Dial::readEncoder();
  forceDisplayUpdate = true;
}

void transitionToMenu(AppState newState, int savedIndex, int numItems) {
  currentState = newState;
  editingValue = false;
  wrapSelection = true;
  selectionMin = 0;
  selectionMax = numItems - 1;
  if (newState == ST_PERF_LEADERBOARD) {
    int used=0;
    while(used<MAX_LEADERBOARD && leaderboard[used].maxWeight>0) ++used;
    selectionMax=used>4?used-4:0;
  }
  currentIndex = constrain(savedIndex, selectionMin, selectionMax);
  lastEncoderRaw = Dial::readEncoder();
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

bool isHoldingTarget(float weight,int target) {
  return countsTime(valFreeRun,sensorFresh(),weight,target,valTolerance);
}
void resolveTimes() {
  bool changed=false;
  const time_t stamp=time(nullptr);
  if(stamp<1704067200) return;
  for(int i=0;i<MAX_LEADERBOARD;i++) if(pendingUs[i]) {
    leaderboard[i].timestamp=stamp-(esp_timer_get_time()-pendingUs[i])/1000000;
    pendingUs[i]=0; changed=true;
  }
  if(changed) { saveLeaderboard(); scoresDirty=true; forceDisplayUpdate=true; }
}
// Inserts a new high score into the leaderboard array, sorting it descending
void addLeaderboardEntry(float newMax) {
  if (newMax <= 0) return;
  if(valUnit) newMax/=2.20462f; // v0.5 stores kg
  for (int i = 0; i < MAX_LEADERBOARD; i++) {
    if (newMax > leaderboard[i].maxWeight) {
      // Shift lower entries down
      for (int j = MAX_LEADERBOARD - 1; j > i; j--) { leaderboard[j]=leaderboard[j-1]; curves[j]=curves[j-1]; pendingUs[j]=pendingUs[j-1]; }
      leaderboard[i].maxWeight = newMax;
      curves[i]={};
      curves[i].count=constrain(perfCurveCount,0,128);
      for(int k=0;k<curves[i].count;k++) {
        float kg=perfCurve[k]/(valUnit?2.20462f:1.0f);
        curves[i].samples[k]=uint16_t(lroundf(constrain(kg,0.0f,655.35f)*100));
      }
      time_t now; time(&now);
      pendingUs[i]=now>=1704067200 ? 0 : esp_timer_get_time();
      scoresDirty=true;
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
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.begin(115200);
#endif
  
  u8g2.setI2CAddress(0x3D * 2);
  u8g2.begin();
  u8g2.setBusClock(400000); // CRITICAL BOOST: Increases I2C speed to 400kHz for fast display updates
  u8g2.enableUTF8Print();   // Enables special characters (Umlaute)
  u8g2.setFont(u8g2_font_6x12_te);

  Dial::begin();
  Sound::begin();
  // Initialize NeoPixels and ensure they are turned off
  pixels.begin(); pixels.clear(); pixels.show();

  // Load preferences and start WiFi if enabled
  loadSettings();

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
    Plan previous=currentPlan();
    int oldBT=valBTState;
    auto storeChange=[&]() {
      if(saveConfig()) return true;
      applyPlan(previous); valBTState=oldBT; warnPlan(); return false;
    };
    switch (currentIndex) {
      case 0: transitionToEdit(ST_EDIT_WEIGHT, valWeight, (valUnit == 0 ? 1 : 2), valUnit ? 330 : 150); break;
      case 1: transitionToEdit(ST_EDIT_DURATION, valDuration, 1, 300); break;
      case 2: transitionToEdit(ST_EDIT_PAUSE, valPause, 1, 300); break;
      case 3: transitionToEdit(ST_EDIT_SETS, valSets, 1, 20); break;
      case 4: transitionToEdit(ST_EDIT_INC_WEIGHT, valIncWeight, valUnit ? -66 : -30, valUnit ? 66 : 30); break;
      case 5: transitionToEdit(ST_EDIT_INC_DUR, valIncDuration, -30, 30); break;
      case 6: valBuzzerState = !valBuzzerState; if(storeChange()) { if (!valBuzzerState) Sound::mute(); else playBeep(2000,220); } break;
      case 7: transitionToEdit(ST_EDIT_BUZ_VOL, valBuzzerVol, 1, 5); break;
      case 8: valLEDState = !valLEDState; storeChange(); break;
      case 9: valLEDScheme=1-valLEDScheme; storeChange(); break;
      case 10: currentState=ST_CONN_STATUS; break;
      case 11: valBTState = !valBTState; if(storeChange()) manageBLE(); break;
      case 12: valLanguage=1-valLanguage; storeChange(); break;
      case 13: {
        Plan p=currentPlan();
        float factor=valUnit?1.0f/2.20462f:2.20462f;
        p.weight=lroundf(valWeight*factor); p.dw=lroundf(valIncWeight*factor); p.flags^=LBS;
        if(!validPlan(p)) warnPlan();
        else { applyPlan(p); storeChange(); }
        break;
      }
      case 14: valFreeRun=1-valFreeRun; storeChange(); break;
      case 15: transitionToEdit(ST_EDIT_TOL,valTolerance,2,20); break;
      case 16: transitionToMenu(ST_TOP_MENU,4,NUM_TOP_ITEMS); break;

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
  else if (currentState == ST_CONN_STATUS) {
    transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
  }
  else if (currentState == ST_PERF_RESULTS || currentState == ST_PERF_LEADERBOARD) {
    transitionToMenu(ST_SUB_PERF, subMenuIndex, NUM_SUB_PERF_ITEMS);
  }

  else {
    Plan before=currentPlan();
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

    if (currentState==ST_EDIT_TIMING) valFreeRun=currentIndex;
    if (currentState==ST_EDIT_TOL) valTolerance=currentIndex;
    if (!validPlan(currentPlan()) || !saveConfig()) { applyPlan(before); warnPlan(); }
    else if (currentState==ST_EDIT_BUZ_VOL) playBeep(2000,200);

    int scroll = topIndex;
    transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
    topIndex = scroll;
  }
}

// Continuously called in loop() to read the load cell
void updateLoadCell() {
  const bool fast=currentState==ST_SCALE_READ || currentState==ST_PERF_START;
  if (millis() - lastWeightRead >= (fast ? 4u : LOADCELL_READ_INTERVAL_MS+1u)) {
    lastWeightRead = millis();
    if (scale.is_ready()) {
      // Deliberately still a single raw sample per call (see the
      // LOADCELL_SMOOTHING_ALPHA comment near the top of the file for why
      // we don't just bump this up to get_units(2) or more).
      float rawKg = scale.get_units(1);
      if(!std::isfinite(rawKg)) { weightFilterInitialized=false; return; }
      const uint32_t dt=uint32_t(millis()-lastFresh);
      lastFresh=millis();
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
        // Preserve the filter time constant across 10 and 80 SPS sensors.
        const float alpha=fast ? 1.0f-powf(1.0f-LOADCELL_SMOOTHING_ALPHA,dt/100.0f)
                              : LOADCELL_SMOOTHING_ALPHA;
        currentWeight += alpha*(rawInCurrentUnit-currentWeight);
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
      timeRemainingMs -= long(delta);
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
    // In target mode, falling below the lower bound pauses this set.
    // It doesn't reset! This is crucial for fairness during micro-stutters.
  }
  else if (currentTrainingPhase == TR_PAUSE) {
    long oldSec = (timeRemainingMs + 999) / 1000;
    timeRemainingMs -= long(delta); // Pause always counts down automatically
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
      perfCurve[perfCurveCount] = sensorFresh()?currentWeight:0;
      if (sensorFresh() && currentWeight > perfMaxWeight) perfMaxWeight = currentWeight; // Track peak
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
    int zone=zoneFor(currentWeight,int(targetW),valTolerance);
    const uint8_t palette[2][3][3]={
      {{255,0,0},{0,255,0},{0,0,255}},
      {{86,180,233},{240,240,240},{230,159,0}}};
    const uint8_t* rgb=palette[valLEDScheme?1:0][zone];
    uint8_t r=rgb[0]/4,g=rgb[1]/4,b=rgb[2]/4;
    int ledsToLight=!sensorFresh()?0:zone==0?1+int(3*currentWeight/targetW):4;
    bool shouldBlink=zone==2;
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
      (!sensorFresh() ? "HX711 ?" : zoneFor(currentWeight,targetW,valTolerance)==0 ?
       (valLanguage?"Pull more":"Mehr Kraft") : zoneFor(currentWeight,targetW,valTolerance)==2 ?
       (valLanguage?"Reduce force":"Weniger Kraft") : (valLanguage?"Hold":"Halten")),79);
    u8g2.setFont(u8g2_font_9x15_te); centered(quantity(secs, "s"), 101);
  }
  footer(valLanguage == 0 ? "Klick = Beenden" : "Click = Exit");
}
String editValue();
String clockText(const char* format) {
  if (!timeSynced) return "BLE?";
  time_t now=time(nullptr); struct tm local; char buf[24];
  if (!localtime_r(&now,&local) || !strftime(buf,sizeof(buf),format,&local)) return "BLE?";
  return String(buf);
}
String menuValue(int i) {
  if (editingValue && i == mainMenuIndex) return editValue();
  if (currentState != ST_MAIN_MENU && !editingValue) return "";
  switch(i) {
    case 0: return quantity(valWeight, weightUnit());
    case 1: return quantity(valDuration,"s");
    case 2: return quantity(valPause,"s");
    case 3: return quantity(valSets,valLanguage?"reps":"Wdh.");
    case 4: return quantity(valIncWeight,weightUnit());
    case 5: return quantity(valIncDuration,"s");
    case 6: return onOff(valBuzzerState);
    case 7: return String(valBuzzerVol)+"/5";
    case 8: return onOff(valLEDState);
    case 9: return valLEDScheme ? "CB" : "Std.";
    case 10: return clockText("%H:%M");
    case 11: return !valBTState ? "off" : bleServer && bleServer->getConnectedCount() ? "OK" : "on";
    case 12: return LANG_OPT[valLanguage];
    case 13: return weightUnit();
    case 14: return valFreeRun?(valLanguage?"Free":"Frei"):(valLanguage?"Target":"Ziel");
    case 15: return String(valTolerance)+" %";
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
  if(planWarning && uint32_t(millis()-warningSince)>2000) planWarning=false;
  if(planWarning) title=valLanguage?"Check plan/storage":"Plan/Speicher pruef.";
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
    case ST_EDIT_TIMING: return currentIndex?(valLanguage?"Free":"Frei"):(valLanguage?"Target":"Ziel");
    case ST_EDIT_TOL: return String(currentIndex)+" %";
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
enum Step { MENU, UNLOAD, ZERO, MASS, APPLY, LOADED, REMOVE, CHECK, REVIEW, DONE, FAILED };
Step step = MENU;
bool tareOnly = false, cancel = false;
int choice = 0, tenths = 124;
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

bool showRange = false;
constexpr uint32_t settleMs = 1500;
constexpr long maxSpread = 10000; // raw counts, empirical guard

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
  isCalibrated=false; // Legacy zero alone is insufficient for force measurements.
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
  lastEncoderRaw = Dial::readEncoder();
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
bool measuring() { return step == ZERO || step == LOADED || step == CHECK; }
void beginSample(Step next) {
  started = millis();
  showRange = false;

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
  if ((raw <= -8388608 || raw >= 8388607)) {
    fail(tr("HX711 am Anschlag", "HX711 saturated"));
    return;
  }
  if (raw < smallest) smallest = raw;
  if (raw > largest) largest = raw;

  sum += raw;
  forceDisplayUpdate = true;
  if (++count < samples) return;
  long mean = lround(double(sum) / samples);
  long range = largest - smallest;
  showRange = true;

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
    if (step == MENU) choice = (choice + delta % 3 + 3) % 3;
    else if (step == MASS) tenths = constrain(tenths - delta, 1L, 1500L);
    else if (!measuring() && step != FAILED && step != DONE) cancel = !cancel;
    forceDisplayUpdate = true;
  }
  if (!click) return;
  if (measuring() || cancel || step == DONE || step == FAILED) { leave(); return; }
  switch (step) {
    case MENU:
      if (choice == 2) { leave(); return; }
      if (choice==1 && !isCalibrated) { fail(tr("Erst kalibrieren","Calibrate first")); return; }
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
    const char* items[] = {tr("Kalibrieren", "Calibrate"), tr("Nur Tara", "Tare only"), tr("Zurueck", "Back")};
    for (int i=0; i<3; ++i) {
      if (i == choice) { u8g2.drawBox(0, 21+i*22, 128, 20); u8g2.setDrawColor(0); }
      centered(items[i], 35+i*22);
      u8g2.setDrawColor(1);
    }
    footer(tr("Klick: Auswahl", "Click: Select"));
  } else if (measuring()) {
    centered(step == ZERO ? tr("Nullpunkt", "Zero") : step == LOADED ?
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

  } else if (step == FAILED || step == DONE) {
    centered(step == DONE ? tr("Gespeichert", "Saved") : error, 50);
    centered(step == DONE ? tr("Waage pruefen", "Verify scale") : tr("Unveraendert", "No changes"), 78);
    footer(tr("Klick: Menue", "Click: Menu"));
  } else {
    if (step == REVIEW) {
      centered(tr("Messung fertig","Ready to save"), 37);
      centered(tareOnly ? String("Tara") : massText(), 57);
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
  long raw = Dial::readEncoder();
  long delta = raw - lastEncoderRaw;
  lastEncoderRaw = raw;
  input(delta, Dial::isEncoderButtonClicked());
  if (currentState != ST_CAL) return;
  if (measuring()) measure();
  if (forceDisplayUpdate) { forceDisplayUpdate = false; draw(); }
}
} // namespace Cal

namespace Sync {
int deleting=-1;
Request deletion;
bool matchesScore(const Request& r) {
  const int i=r.bytes[2];
  if(i>=MAX_LEADERBOARD || !(leaderboard[i].maxWeight>0)) return false;
  const uint32_t stamp=leaderboard[i].timestamp>=1704067200 ? uint32_t(leaderboard[i].timestamp):0;
  return !memcmp(r.bytes+3,&leaderboard[i].maxWeight,4) && !memcmp(r.bytes+7,&stamp,4);
}
bool removeScore(int i) {
  // Stage a complete replacement. Keep live RAM intact if writing NVS fails.
  for(int j=0;j<MAX_LEADERBOARD-1;++j){
    const int src=j+(j>=i);
    archive.entries[j]=leaderboard[src];
    archive.curves[j]=curves[src];
  }
  archive.entries[MAX_LEADERBOARD-1]=LbEntry{};
  archive.curves[MAX_LEADERBOARD-1]=SavedCurve{};
  if(!preferences.begin("app_cfg",false))return false;
  const bool ok=preferences.putBytes("scoresV7",&archive,sizeof(archive))==sizeof(archive);
  preferences.end();
  if(!ok)return false;
  memcpy(leaderboard,archive.entries,sizeof(leaderboard));
  memcpy(curves,archive.curves,sizeof(curves));
  for(int j=i;j<MAX_LEADERBOARD-1;++j) pendingUs[j]=pendingUs[j+1];
  pendingUs[MAX_LEADERBOARD-1]=0;
  scoresDirty=true;
  return true;
}
void preview() {
  if(deleting>=0){
    u8g2.clearBuffer();
    heading(valLanguage?"DELETE SCORE?":"WERT LOESCHEN?");
    centered(String("#")+int(deleting+1),35);
    centered(String(leaderboard[deleting].maxWeight*(valUnit?2.20462f:1.0f),1)+(valUnit?" lb":" kg"),58);
    centered(valLanguage?"Incl. curve":"Mit Kurve",83);
    footer(accept?(valLanguage?"Click: Delete":"Klick: Loeschen"):(valLanguage?"Click: Cancel":"Klick: Abbruch"));
    flushDisplayChanges();
    return;
  }
  u8g2.clearBuffer();
  heading(valLanguage ? "APP / NEW PLAN" : "APP / NEUER PLAN");
  int f=proposed.flags;
  String u=(f & LBS)?"lb":"kg";
  centered(String(int(proposed.weight))+u+" x"+int(proposed.sets)+"  "+int(proposed.hold)+"/"+int(proposed.rest)+"s",30);
  centered(String("Step ")+int(proposed.dw)+u+" "+int(proposed.dt)+"s",44);
  centered(String((f&FREE_RUN)?"Free ":"Target ")+"+/-"+int(proposed.tolerance)+"%",58);
  centered(String("LED ")+(!(f&LIGHTS)?"off":(f&ACCESSIBLE)?"CB":"RGB")+"  Beep "+((f&SOUND)?String(int(proposed.volume)):String("off")),72);
  centered(proposed.language?"EN":"DE",86);
  centered(String((f&ACCESSIBLE)?"CB":"RGB")+"  Vol "+int(proposed.volume)+"/5",101);
  footer(accept ? (valLanguage?"Click: Save":"Klick: Speichern") :
                  (valLanguage?"Click: Reject":"Klick: Ablehnen"));
  flushDisplayChanges();
}

void finish(Result result) {
  respond(result);
  deleting=-1;
  showing=false;
  lastEncoderRaw=Dial::readEncoder();
  forceDisplayUpdate=true;
}
bool tick() {
  if (!inbox) return false;
  Request r;
  const bool received = xQueueReceive(inbox,&r,0)==pdTRUE;
  const bool linked = bleRunning && bleServer && bleServer->getConnectedCount()==1;
  if (!showing) {
    if (!received || !linked) return false;
    if (r.bytes[0]==3) {
      uint32_t stamp; memcpy(&stamp,r.bytes+2,4);
      if (stamp>=1704067200u && stamp<=2147483647u) {
        timeval tv={time_t(stamp),0}; settimeofday(&tv,nullptr);
      }
      return false;
    }
    token=r.bytes[1];
    if (currentState!=ST_TOP_MENU && currentState!=ST_MAIN_MENU) {
      respond(BUSY); return false;
    }
    if(r.bytes[0]==4){
      if(!matchesScore(r)){respond(STALE);return false;}
      deleting=r.bytes[2];deletion=r;
    }else{
    memcpy(&base,r.bytes+2,4);
    memcpy(&proposed,r.bytes+6,sizeof(proposed));
    if (r.bytes[0]!=2 || !validPlan(proposed)) { respond(INVALID); return false; }
    if (base!=planTag(currentPlan())) { respond(STALE); return false; }
    }
    showing=true;
    accept=false;
    since=millis();
    lastEncoderRaw=Dial::readEncoder();
    respond(WAITING);
    preview();
    return true;
  }
  if (!linked || uint32_t(millis()-since)>=30000) { finish(EXPIRED); return true; }
  long raw=Dial::readEncoder();
  if (raw!=lastEncoderRaw) {
    lastEncoderRaw=raw;
    accept=!accept;
    preview();
  }
  if (!Dial::isEncoderButtonClicked()) return true;
  if (!accept) { finish(REJECTED); return true; }
  if(deleting>=0){
    if(!matchesScore(deletion)){finish(STALE);return true;}
    if(!removeScore(deleting)){finish(STORAGE);return true;}
    lastBleUpdate=millis()-100;
    updateBLE();
    finish(SAVED);return true;
  }
  if (base!=planTag(currentPlan())) { finish(STALE); return true; }
  if (!preferences.begin("app_cfg",false)) { finish(STORAGE); return true; }
  bool ok=preferences.putBytes("planV2",&proposed,sizeof(proposed))==sizeof(proposed);
  preferences.end();
  if (!ok) { finish(STORAGE); return true; }

  const bool soundChanged=valBuzzerVol!=proposed.volume || valBuzzerState!=bool(proposed.flags&SOUND);
  applyPlan(proposed);

  if (soundChanged) { Sound::mute(); playBeep(2000,180); }
  lastBleUpdate=millis()-100;
  updateBLE(); // publish new config before the success acknowledgement
  finish(SAVED);
  return true;
}
} // namespace Sync


namespace Ota {
// Protocol 1: begin [1,size LE32,SHA256], data [2,offset LE32,bytes], end [3], abort [4].
// Status [1,state,offset LE32]; 0 idle, 1 confirm, 2 receiving, 3 verified, 4 rejected, 5 failed.
struct Packet { uint16_t len; uint8_t bytes[244]; };
QueueHandle_t queue=nullptr;
NimBLECharacteristic* status=nullptr;
uint8_t state=0; uint32_t total=0, offset=0, touched=0;
uint8_t expected[32]; bool accept=false, opened=false, hashOpen=false;
esp_ota_handle_t handle=0; const esp_partition_t* target=nullptr;
mbedtls_sha256_context hash;
class Receiver : public NimBLECharacteristicCallbacks {
 void onWrite(NimBLECharacteristic* c) override {
   auto v=c->getValue(); if(!queue || v.size()==0 || v.size()>244) return;
   Packet p={}; p.len=v.size(); memcpy(p.bytes,v.data(),p.len); xQueueSend(queue,&p,0);
 }
};
void publish(uint8_t next) { state=next; uint8_t b[6]={1,state}; memcpy(b+2,&offset,4); status->setValue(b,6); }
void setupService(NimBLEService* service) {
 queue=xQueueCreate(1,sizeof(Packet));
 auto version=service->createCharacteristic("7e570008-5a10-4a80-9000-000000000001",NIMBLE_PROPERTY::READ);
 // Retain a board/version identifier in the application image for release validation.
 static const char identity[]="LIGHTWEIGHT_BEETLE_C3:" LW_VERSION;
 Serial.println(identity);
 version->setValue(std::string(identity+sizeof("LIGHTWEIGHT_BEETLE_C3:")-1));
 auto cmd=service->createCharacteristic("7e570009-5a10-4a80-9000-000000000001",NIMBLE_PROPERTY::WRITE);
 status=service->createCharacteristic("7e57000a-5a10-4a80-9000-000000000001",NIMBLE_PROPERTY::READ);
 static Receiver receiver; cmd->setCallbacks(&receiver); publish(0);
}
void stop(uint8_t result) {
 if(opened) esp_ota_abort(handle);
 opened=false;
 if(hashOpen) mbedtls_sha256_free(&hash);
 hashOpen=false;
 if(Sync::inbox) xQueueReset(Sync::inbox);
 publish(result); lastEncoderRaw=Dial::readEncoder(); forceDisplayUpdate=true;
}
void draw() {
 u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x12_te); heading("Firmwareupdate");
 if(state==1) { centered("Update erlauben?",45); centered(accept?"> JA / YES":" > NEIN / NO",75); footer("Drehen + Klick"); }
 else { centered(state==3?"Neustart...":"Nicht ausschalten!",48); centered(String(total?offset*100/total:0)+" %",78); }
 u8g2.sendBuffer();
}
bool tick() {
 if(!queue) return false;
 bool linked=bleRunning && bleServer && bleServer->getConnectedCount()==1;
 Packet p; bool got=xQueueReceive(queue,&p,0)==pdTRUE;
 if(state==3) { if(millis()-touched>1800) ESP.restart(); return true; }
 if(state==1 || state==2) {
   if(!linked || millis()-touched>30000 || (got && p.bytes[0]==4)) { stop(4); return true; }
 }
 if(state==1) {
   long raw=Dial::readEncoder(); if(raw!=lastEncoderRaw){lastEncoderRaw=raw;accept=!accept;draw();}
   if(Dial::isEncoderButtonClicked()) {
     if(!accept){stop(4);return true;}
     if(esp_ota_begin(target,total,&handle)!=ESP_OK){stop(5);return true;}
     opened=true; mbedtls_sha256_init(&hash); hashOpen=true;
     if(mbedtls_sha256_starts_ret(&hash,0)!=0){stop(5);return true;}
     touched=millis(); publish(2); draw();
   } return true;
 }
 if(state==2) {
   if(!got) return true;
   if(p.bytes[0]==2 && p.len>5) {
     uint32_t pos; memcpy(&pos,p.bytes+1,4); uint32_t n=p.len-5;
     if(pos!=offset || n>total-offset || (offset==0 && (n<24 || p.bytes[5]!=0xe9 || p.bytes[17]!=5 || p.bytes[18]!=0))) {stop(5);return true;}
     if(esp_ota_write(handle,p.bytes+5,n)!=ESP_OK || mbedtls_sha256_update_ret(&hash,p.bytes+5,n)!=0){stop(5);return true;}
     offset+=n; touched=millis(); publish(2); static uint32_t lastDraw=0; if(millis()-lastDraw>250){lastDraw=millis();draw();} return true;
   }
   if(p.bytes[0]==3 && p.len==1 && offset==total) {
     uint8_t actual[32]; if(mbedtls_sha256_finish_ret(&hash,actual)!=0 || memcmp(actual,expected,32)){stop(5);return true;}
     mbedtls_sha256_free(&hash); hashOpen=false;
     esp_err_t result=esp_ota_end(handle); opened=false;
     if(result!=ESP_OK || esp_ota_set_boot_partition(target)!=ESP_OK){stop(5);return true;}
     touched=millis(); publish(3); draw(); return true;
   }
   stop(5); return true;
 }
 if(!got || !linked || p.bytes[0]!=1 || p.len!=37) return false;
 offset=0; memcpy(&total,p.bytes+1,4); memcpy(expected,p.bytes+5,32);
 target=esp_ota_get_next_update_partition(nullptr);
 if(Sync::showing || editingValue || (currentState!=ST_TOP_MENU && currentState!=ST_MAIN_MENU) || !target || total<24 || total>target->size){publish(5);return false;}
 accept=false; touched=millis(); lastEncoderRaw=Dial::readEncoder(); publish(1); draw(); return true;
}
}

void loop() {
  // 1. Process real-time sensor data constantly
  if (currentState != ST_CAL && isCalibrated) updateLoadCell();


  Sound::tick();
  // Keep the valid system clock even when the radio is disabled.
  bool validTime = time(nullptr) >= 1704067200;
  if (validTime != timeSynced) {
    timeSynced = validTime;
    forceDisplayUpdate = true;
    if (timeSynced) resolveTimes();
  }
  updateBLE();
  if (Ota::tick()) { delay(1); return; }
  if (Sync::tick()) { delay(1); return; }
  if (currentState == ST_CAL) {
    Cal::tick();
    delay(1);
    return;
  }

  // 3. Process UI Inputs
  long raw = Dial::readEncoder();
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
        if(currentState==ST_EDIT_BUZ_VOL) Sound::emit(2000,130,currentIndex);
        forceDisplayUpdate = true;
      }
    }
  }
  if (Dial::isEncoderButtonClicked()) {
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
        if(sensorFresh()) centered(String(currentWeight, 1) + " " + weightUnit(), 70);
        else centered("HX711 ?",70);
        footer(valLanguage == 0 ? "Klick = Zurueck" : "Click = Back");
        break;

      // WiFi/BT Connection Status Screen
      // [FIX] This screen previously ignored valLanguage entirely and always
      // showed German text, unlike every other screen in the app.
      case ST_CONN_STATUS:
        heading("Clock / BLE");
        centered(String("FW ")+LW_VERSION, 35);
        centered(timeSynced ? clockText("%H:%M:%S") : String("Sync via App"), 55);
        if(timeSynced) centered(clockText("%d.%m.%Y"), 75);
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
            u8g2.print(leaderboard[p].maxWeight*(valUnit?2.20462f:1.0f), 1); u8g2.print(valUnit == 0 ? " kg" : " lbs");

            // Render Date & Time under the weight
            u8g2.setCursor(18, yBase + 11);
            if (leaderboard[p].timestamp >= 1704067200) { // Plausible NTP time check
              struct tm * timeinfo = localtime(&leaderboard[p].timestamp);
              char tBuf[24];
              strftime(tBuf, sizeof(tBuf), "%d.%m.%Y %H:%M", timeinfo);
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
