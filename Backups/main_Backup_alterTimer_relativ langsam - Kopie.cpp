#include <Arduino.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <AiEsp32RotaryEncoder.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include <WiFi.h>
#include <time.h>
#include "HX711.h"

// --- PREFERENCES (FLASH-SPEICHER) ---
Preferences preferences;

// --- BUZZER SETUP ---
#define BUZZER_PIN 25 

// --- NEOPIXEL SETUP ---
#define LED_PIN 13
#define NUM_LEDS 4
Adafruit_NeoPixel pixels(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);
uint32_t lastPixelState[4] = {0,0,0,0}; // LED Caching für Performance

// --- HX711 LOAD CELL SETUP ---
#define LOADCELL_DOUT_PIN 34
#define LOADCELL_SCK_PIN  33
HX711 scale;
float currentWeight = 0.0;
unsigned long lastWeightRead = 0;
long loadcellOffset = 0; 

// --- ROTARY ENCODER PINS ---
#define ROTARY_ENCODER_A_PIN 27
#define ROTARY_ENCODER_B_PIN 14
#define ROTARY_ENCODER_BUTTON_PIN 12
#define ROTARY_ENCODER_STEPS 4

AiEsp32RotaryEncoder rotaryEncoder = AiEsp32RotaryEncoder(
  ROTARY_ENCODER_B_PIN, ROTARY_ENCODER_A_PIN, ROTARY_ENCODER_BUTTON_PIN, -1, ROTARY_ENCODER_STEPS
);

// --- DISPLAY SETUP ---
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, 22, 21);

// --- SPRACHE & TEXTE ---
int valLanguage = 0; // 0 = Deutsch, 1 = English

// NEUES HAUPTMENÜ (TOP MENU)
const char* TOP_MENU_DE[] = {"Training starten", "Waage (Live)", "Leistungstest", "Kalibrierung (Tarieren)", "Einstellungen"};
const char* TOP_MENU_EN[] = {"Start Training", "Scale (Live)", "Performance test", "Calibration (Tare)", "Settings"};
const int NUM_TOP_ITEMS = 5;

// NEUES EINSTELLUNGEN-MENÜ (MAIN MENU)
const char* MAIN_MENU_DE[] = {"Gewicht", "Dauer", "Pause", "Saetze", "Erhoehung", "Buzzer", "LED", "WLAN & BT", "Sprache", "Einheiten", "Zurueck"};
const char* MAIN_MENU_EN[] = {"Weight", "Duration", "Pause", "Sets", "Increase", "Buzzer", "LED", "WiFi & BT", "Language", "Units", "Back"};
const int NUM_MAIN_ITEMS = 11;

// UNTERMENÜS
const char* SUB_INC_DE[] = {"Gewicht", "Dauer", "Zurueck"};
const char* SUB_INC_EN[] = {"Weight", "Duration", "Back"};

const char* SUB_PERF_DE[] = {"Test starten", "Ergebnis (Kurve)", "Leaderboard", "Zurueck"};
const char* SUB_PERF_EN[] = {"Start Test", "Result (Curve)", "Leaderboard", "Back"};

const char* SUB_CONN_DE[] = {"WLAN Status", "WLAN (An/Aus)", "Bluetooth (An/Aus)", "Zurueck"};
const char* SUB_CONN_EN[] = {"WiFi Status", "WiFi (On/Off)", "Bluetooth (On/Off)", "Back"};

const char* SUB_BUZ_DE[] = {"Status", "Lautstaerke", "Zurueck"};
const char* SUB_BUZ_EN[] = {"State", "Volume", "Back"};

const char* SUB_LED_DE[] = {"Status", "Farbschema", "Zurueck"};
const char* SUB_LED_EN[] = {"State", "Color scheme", "Back"};

const char* ON_OFF_DE[] = {"Aus", "An"};
const char* ON_OFF_EN[] = {"Off", "On"};
const char* LANG_OPT[] = {"Deutsch", "English"};
const char* UNIT_OPT[] = {"kg", "lbs"};
const char* LED_SCHEME_DE[] = {"Standard (R-G-B)", "Farbenblind"};
const char* LED_SCHEME_EN[] = {"Standard (R-G-B)", "Colorblind"};

// --- VARIABLEN FÜR EINSTELLUNGEN ---
int valWeight = 3;       
int valDuration = 4;     
int valPause = 5;        
int valSets = 3;          
int valIncWeight = 1;     
int valIncDuration = 1;   
int valBuzzerState = 1;   
int valBuzzerVol = 3;     
int valLEDState = 1;      
int valLEDScheme = 0;     
int valWlanState = 0;     
int valBTState = 0;
int valUnit = 0;          

// --- LEISTUNGSTEST DATEN ---
float perfCurve[128];
int perfCurveCount = 0;
float perfMaxWeight = 0;
int perfPhase = 0; 
unsigned long perfTimer = 0;
unsigned long lastPerfSample = 0;

// Leaderboard Struct
#define MAX_LEADERBOARD 15
struct LbEntry {
  float maxWeight;
  time_t timestamp; 
} leaderboard[MAX_LEADERBOARD];

// --- TRAININGS-ZUSTÄNDE ---
enum TrainingPhase { TR_WORK, TR_PAUSE, TR_FINISHED };
TrainingPhase currentTrainingPhase = TR_WORK;
int currentSet = 1;
int timeRemaining = 0;
unsigned long lastLogicTime = 0;
unsigned long holdAccumulator = 0; // Neu: Behebt das Timer-Jitter Problem!

// --- ZUSTANDSMASCHINE ---
enum AppState {
  ST_TOP_MENU, ST_MAIN_MENU, ST_TRAINING, ST_SCALE_READ,
  ST_EDIT_WEIGHT, ST_EDIT_DURATION, ST_EDIT_PAUSE, ST_EDIT_SETS,
  ST_SUB_INCREASE, ST_EDIT_INC_WEIGHT, ST_EDIT_INC_DUR,
  ST_SUB_PERF, ST_PERF_START, ST_PERF_RESULTS, ST_PERF_LEADERBOARD,
  ST_SUB_CONN, ST_EDIT_WLAN_STATE, ST_EDIT_BT_STATE, ST_CONN_STATUS,
  ST_SUB_BUZZER, ST_EDIT_BUZ_STATE, ST_EDIT_BUZ_VOL,
  ST_SUB_LED, ST_EDIT_LED_STATE, ST_EDIT_LED_SCHEME,
  ST_EDIT_LANGUAGE, ST_EDIT_UNITS
};

AppState currentState = ST_TOP_MENU;
int currentIndex = 0; 
int topIndex = 0;
int mainMenuIndex = 0;
int subMenuIndex = 0;
bool timeSynced = false;

void IRAM_ATTR readEncoderISR() { rotaryEncoder.readEncoder_ISR(); }

// --- BUZZER FUNKTIONEN ---
void playBeep(int frequency, int durationMs) {
  if (valBuzzerState == 1) tone(BUZZER_PIN, frequency, durationMs);
}

void playFinishBeeps() {
  if (valBuzzerState == 1) {
    for (int i = 0; i < 4; i++) {
      tone(BUZZER_PIN, 1500, 100);
      delay(180);
    }
  }
}

// --- SPEICHER-FUNKTIONEN ---
void saveSettings() {
  preferences.begin("app_cfg", false);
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
  preferences.putBytes("leaderboard", leaderboard, sizeof(leaderboard)); 
  preferences.end();
}

void loadSettings() {
  preferences.begin("app_cfg", true);
  valWeight = preferences.getInt("weight", 3);
  valDuration = preferences.getInt("duration", 4);
  valPause = preferences.getInt("pause", 5);
  valSets = preferences.getInt("sets", 3);
  valIncWeight = preferences.getInt("incWeight", 1);
  valIncDuration = preferences.getInt("incDuration", 1);
  valBuzzerState = preferences.getInt("buzState", 1);
  valBuzzerVol = preferences.getInt("buzVol", 3);
  valLEDState = preferences.getInt("ledState", 1);
  valLEDScheme = preferences.getInt("ledScheme", 0);
  valWlanState = preferences.getInt("wlanState", 0);
  valBTState = preferences.getInt("btState", 0);
  valLanguage = preferences.getInt("lang", 0);
  valUnit = preferences.getInt("unit", 0);
  loadcellOffset = preferences.getLong("lcOffset", 0); 
  
  if (preferences.getBytesLength("leaderboard") == sizeof(leaderboard)) {
    preferences.getBytes("leaderboard", leaderboard, sizeof(leaderboard));
  } else {
    for(int i=0; i<MAX_LEADERBOARD; i++) leaderboard[i].maxWeight = 0;
  }
  preferences.end();
}

void manageWiFi() {
  if (valWlanState == 1 && WiFi.status() != WL_CONNECTED) {
    WiFi.begin("Wokwi-GUEST", ""); 
  } else if (valWlanState == 0 && WiFi.status() == WL_CONNECTED) {
    WiFi.disconnect(true);
    timeSynced = false;
  }
}

void transitionToEdit(AppState newState, int currentValue, int minVal, int maxVal) {
  currentState = newState;
  rotaryEncoder.setBoundaries(minVal, maxVal, false);
  rotaryEncoder.setEncoderValue(currentValue);
  currentIndex = currentValue;
}

void transitionToMenu(AppState newState, int savedIndex, int numItems) {
  currentState = newState;
  rotaryEncoder.setBoundaries(0, numItems - 1, true);
  rotaryEncoder.setEncoderValue(savedIndex);
  currentIndex = savedIndex;
  topIndex = 0;
}

int getTargetWeightForSet(int setNum) {
  int w = valWeight + (setNum - 1) * valIncWeight;
  int minW = (valUnit == 0) ? 1 : 2; 
  return (w < minW) ? minW : w;
}

int getTargetDurationForSet(int setNum) {
  int d = valDuration + (setNum - 1) * valIncDuration;
  return (d < 1) ? 1 : d; 
}

void addLeaderboardEntry(float newMax) {
  if (newMax <= 0) return;
  for (int i = 0; i < MAX_LEADERBOARD; i++) {
    if (newMax > leaderboard[i].maxWeight) {
      for (int j = MAX_LEADERBOARD - 1; j > i; j--) leaderboard[j] = leaderboard[j-1];
      leaderboard[i].maxWeight = newMax;
      time_t now; time(&now);
      leaderboard[i].timestamp = (now > 100000) ? now : (millis() / 1000); 
      saveSettings();
      break;
    }
  }
}

void startTraining() {
  currentState = ST_TRAINING;
  currentSet = 1;
  currentTrainingPhase = TR_WORK;
  timeRemaining = getTargetDurationForSet(currentSet);
  holdAccumulator = 0;
  lastLogicTime = millis();
}

void startPerformanceTest() {
  currentState = ST_PERF_START;
  perfPhase = 1; 
  perfTimer = millis();
  perfCurveCount = 0;
  perfMaxWeight = 0;
  for(int i=0; i<128; i++) perfCurve[i] = 0; 
}

void setup() {
  Serial.begin(115200);

  u8g2.begin();
  u8g2.setBusClock(400000); // BOOST: I2C Geschwindigkeit drastisch erhöht!
  u8g2.enableUTF8Print();
  u8g2.setFont(u8g2_font_6x12_te);

  rotaryEncoder.begin();
  rotaryEncoder.setup(readEncoderISR);
  rotaryEncoder.disableAcceleration();

  pinMode(BUZZER_PIN, OUTPUT);
  pixels.begin(); pixels.clear(); pixels.show();

  loadSettings();
  manageWiFi();

  scale.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);
  scale.set_scale(420.0f); 
  
  if (loadcellOffset == 0) {
    scale.tare();
    loadcellOffset = scale.get_offset();
    preferences.begin("app_cfg", false);
    preferences.putLong("lcOffset", loadcellOffset);
    preferences.end();
  } else {
    scale.set_offset(loadcellOffset);
  }

  transitionToMenu(ST_TOP_MENU, 0, NUM_TOP_ITEMS);
}

void handleButtonClick() {
  if (currentState == ST_TOP_MENU) {
    switch (currentIndex) {
      case 0: startTraining(); break; 
      case 1: currentState = ST_SCALE_READ; break; 
      case 2: transitionToMenu(ST_SUB_PERF, 0, 4); break; 
      case 3: 
        u8g2.clearBuffer();
        u8g2.setCursor(10, 30);
        u8g2.print(valLanguage == 0 ? "Waage wird genullt..." : "Taring scale...");
        u8g2.sendBuffer();
        scale.tare(); 
        loadcellOffset = scale.get_offset(); 
        preferences.begin("app_cfg", false);
        preferences.putLong("lcOffset", loadcellOffset); 
        preferences.end();
        delay(1000); 
        transitionToMenu(ST_TOP_MENU, 3, NUM_TOP_ITEMS); 
        break;
      case 4: transitionToMenu(ST_MAIN_MENU, 0, NUM_MAIN_ITEMS); break; 
    }
  }
  else if (currentState == ST_MAIN_MENU) {
    mainMenuIndex = currentIndex;
    switch (currentIndex) {
      case 0: transitionToEdit(ST_EDIT_WEIGHT, valWeight, (valUnit == 0 ? 1 : 2), 220); break;
      case 1: transitionToEdit(ST_EDIT_DURATION, valDuration, 1, 300); break;
      case 2: transitionToEdit(ST_EDIT_PAUSE, valPause, 1, 300); break;
      case 3: transitionToEdit(ST_EDIT_SETS, valSets, 1, 20); break;
      case 4: transitionToMenu(ST_SUB_INCREASE, 0, 3); break;
      case 5: transitionToMenu(ST_SUB_BUZZER, 0, 3); break;
      case 6: transitionToMenu(ST_SUB_LED, 0, 3); break;
      case 7: transitionToMenu(ST_SUB_CONN, 0, 4); break; 
      case 8: transitionToEdit(ST_EDIT_LANGUAGE, valLanguage, 0, 1); break;
      case 9: transitionToEdit(ST_EDIT_UNITS, valUnit, 0, 1); break;
      case 10: transitionToMenu(ST_TOP_MENU, 4, NUM_TOP_ITEMS); break; 
    }
  }
  else if (currentState == ST_SCALE_READ) {
    transitionToMenu(ST_TOP_MENU, 1, NUM_TOP_ITEMS);
  }
  else if (currentState == ST_TRAINING) {
    transitionToMenu(ST_TOP_MENU, 0, NUM_TOP_ITEMS);
  }
  else if (currentState == ST_SUB_PERF) {
    subMenuIndex = currentIndex;
    if (currentIndex == 0) startPerformanceTest();
    else if (currentIndex == 1) currentState = ST_PERF_RESULTS;
    else if (currentIndex == 2) transitionToMenu(ST_PERF_LEADERBOARD, 0, MAX_LEADERBOARD);
    else transitionToMenu(ST_TOP_MENU, 2, NUM_TOP_ITEMS);
  }
  else if (currentState == ST_PERF_START) {
    if (perfPhase == 2) {
      addLeaderboardEntry(perfMaxWeight);
      transitionToMenu(ST_SUB_PERF, subMenuIndex, 4);
    }
  }
  else if (currentState == ST_PERF_RESULTS || currentState == ST_PERF_LEADERBOARD) {
    transitionToMenu(ST_SUB_PERF, subMenuIndex, 4);
  }
  else if (currentState == ST_SUB_CONN) {
    subMenuIndex = currentIndex;
    if (currentIndex == 0) currentState = ST_CONN_STATUS; 
    else if (currentIndex == 1) transitionToEdit(ST_EDIT_WLAN_STATE, valWlanState, 0, 1);
    else if (currentIndex == 2) transitionToEdit(ST_EDIT_BT_STATE, valBTState, 0, 1);
    else transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
  }
  else if (currentState == ST_CONN_STATUS) {
    transitionToMenu(ST_SUB_CONN, subMenuIndex, 4);
  }
  else if (currentState == ST_SUB_INCREASE) {
    subMenuIndex = currentIndex;
    if (currentIndex == 0) transitionToEdit(ST_EDIT_INC_WEIGHT, valIncWeight, -22, 22); 
    else if (currentIndex == 1) transitionToEdit(ST_EDIT_INC_DUR, valIncDuration, -10, 10);
    else transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
  }
  else if (currentState == ST_SUB_BUZZER) {
    subMenuIndex = currentIndex;
    if (currentIndex == 0) transitionToEdit(ST_EDIT_BUZ_STATE, valBuzzerState, 0, 1);
    else if (currentIndex == 1) transitionToEdit(ST_EDIT_BUZ_VOL, valBuzzerVol, 1, 5);
    else transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
  }
  else if (currentState == ST_SUB_LED) {
    subMenuIndex = currentIndex;
    if (currentIndex == 0) transitionToEdit(ST_EDIT_LED_STATE, valLEDState, 0, 1);
    else if (currentIndex == 1) transitionToEdit(ST_EDIT_LED_SCHEME, valLEDScheme, 0, 1);
    else transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
  }
  else {
    if (currentState == ST_EDIT_WEIGHT) valWeight = currentIndex;
    if (currentState == ST_EDIT_DURATION) valDuration = currentIndex;
    if (currentState == ST_EDIT_PAUSE) valPause = currentIndex;
    if (currentState == ST_EDIT_SETS) valSets = currentIndex;
    if (currentState == ST_EDIT_LANGUAGE) valLanguage = currentIndex;
    
    if (currentState == ST_EDIT_WLAN_STATE) {
      valWlanState = currentIndex;
      manageWiFi();
    }
    if (currentState == ST_EDIT_BT_STATE) valBTState = currentIndex;
    
    if (currentState == ST_EDIT_UNITS && valUnit != currentIndex) { 
      if (currentIndex == 1) { 
        valWeight = (int)(valWeight * 2.20462 + 0.5);
        valIncWeight = (int)(valIncWeight * 2.20462 + 0.5);
      } else { 
        valWeight = (int)(valWeight / 2.20462 + 0.5);
        valIncWeight = (int)(valIncWeight / 2.20462 + 0.5);
      }
      valUnit = currentIndex;
    }

    if (currentState == ST_EDIT_INC_WEIGHT) valIncWeight = currentIndex;
    if (currentState == ST_EDIT_INC_DUR) valIncDuration = currentIndex;
    if (currentState == ST_EDIT_BUZ_STATE) valBuzzerState = currentIndex;
    if (currentState == ST_EDIT_BUZ_VOL) valBuzzerVol = currentIndex;
    if (currentState == ST_EDIT_LED_STATE) valLEDState = currentIndex;
    if (currentState == ST_EDIT_LED_SCHEME) valLEDScheme = currentIndex;

    saveSettings();

    if (currentState == ST_EDIT_INC_WEIGHT || currentState == ST_EDIT_INC_DUR) transitionToMenu(ST_SUB_INCREASE, subMenuIndex, 3);
    else if (currentState == ST_EDIT_BUZ_STATE || currentState == ST_EDIT_BUZ_VOL) transitionToMenu(ST_SUB_BUZZER, subMenuIndex, 3);
    else if (currentState == ST_EDIT_LED_STATE || currentState == ST_EDIT_LED_SCHEME) transitionToMenu(ST_SUB_LED, subMenuIndex, 3);
    else if (currentState == ST_EDIT_WLAN_STATE || currentState == ST_EDIT_BT_STATE) transitionToMenu(ST_SUB_CONN, subMenuIndex, 4);
    else transitionToMenu(ST_MAIN_MENU, mainMenuIndex, NUM_MAIN_ITEMS);
  }
}

void updateLoadCell() {
  if (millis() - lastWeightRead > 100) { 
    lastWeightRead = millis();
    if (scale.is_ready()) {
      float rawKg = scale.get_units(1);
      if (rawKg < 0) rawKg = 0.0;
      currentWeight = (valUnit == 1) ? (rawKg * 2.20462f) : rawKg;
    }
  }
}

void updateTrainingLogic() {
  unsigned long now = millis();
  unsigned long delta = now - lastLogicTime;
  lastLogicTime = now;
  
  int targetW = getTargetWeightForSet(currentSet);

  if (currentTrainingPhase == TR_WORK) {
    if (currentWeight >= targetW) {
      holdAccumulator += delta; 
      
      if (holdAccumulator >= 1000) {
        holdAccumulator -= 1000;
        timeRemaining--;

        if (timeRemaining <= 0) {
          if (currentSet >= valSets) {
            currentTrainingPhase = TR_FINISHED;
            playFinishBeeps(); 
          } else {
            playBeep(1000, 150); 
            currentTrainingPhase = TR_PAUSE;
            timeRemaining = valPause;
            holdAccumulator = 0;
          }
        }
      }
    } else {
      holdAccumulator = 0;
    }
  } 
  else if (currentTrainingPhase == TR_PAUSE) {
    holdAccumulator += delta;
    if (holdAccumulator >= 1000) {
      holdAccumulator -= 1000;
      timeRemaining--;

      if (timeRemaining == 2) playBeep(800, 100); 
      else if (timeRemaining == 1) playBeep(800, 100); 

      if (timeRemaining <= 0) {
        currentSet++;
        currentTrainingPhase = TR_WORK;
        timeRemaining = getTargetDurationForSet(currentSet);
        holdAccumulator = 0;
        playBeep(1200, 350); 
      }
    }
  }
}

void updatePerformanceTestLogic() {
  if (perfPhase == 1) {
    int cd = 3 - ((millis() - perfTimer) / 1000);
    if (cd <= 0) {
      perfPhase = 2; 
      playBeep(1200, 300);
      lastPerfSample = millis();
    }
  } 
  else if (perfPhase == 2) {
    if (millis() - lastPerfSample >= 100 && perfCurveCount < 128) {
      lastPerfSample = millis();
      perfCurve[perfCurveCount] = currentWeight;
      if (currentWeight > perfMaxWeight) perfMaxWeight = currentWeight;
      perfCurveCount++;
      
      if (perfCurveCount >= 128) {
        addLeaderboardEntry(perfMaxWeight);
        playFinishBeeps();
        transitionToMenu(ST_SUB_PERF, subMenuIndex, 4);
      }
    }
  }
}

void updateLEDs() {
  if (valLEDState == 0) {
    pixels.clear(); pixels.show();
    return;
  }
  
  bool ledsChanged = false;

  if (currentState == ST_TRAINING && currentTrainingPhase == TR_WORK) {
    float targetW = (float)getTargetWeightForSet(currentSet);
    if (targetW <= 0) targetW = 1.0f;
    float ratio = currentWeight / targetW;
    uint8_t r = 0, g = 0, b = 0;
    int ledsToLight = 0;
    bool shouldBlink = false;

    if (ratio < 1.0f) {
      ledsToLight = (int)(ratio * 4.0f);
      if (ledsToLight > 3) ledsToLight = 3;
      if (valLEDScheme == 0) { r = 255; g = 0; b = 0; }           
      else { r = 230; g = 159; b = 0; }                          
    } 
    else if (ratio <= 1.10f) {
      ledsToLight = 4;
      if (valLEDScheme == 0) { r = 0; g = 255; b = 0; }           
      else { r = 0; g = 158; b = 115; }                          
    } 
    else {
      ledsToLight = 4;
      shouldBlink = true;
      if (valLEDScheme == 0) { r = 0; g = 0; b = 255; }           
      else { r = 204; g = 121; b = 167; }                        
    }

    for(int i=0; i<4; i++) {
      uint32_t targetColor = pixels.Color(0,0,0);
      if (i < ledsToLight) {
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
    for(int i=0; i<4; i++) {
      if(lastPixelState[i] != 0) {
        lastPixelState[i] = 0;
        pixels.setPixelColor(i, 0);
        ledsChanged = true;
      }
    }
  }
  
  if (ledsChanged) pixels.show();
}

void drawTrainingScreen() {
  const char* unitStr = (valUnit == 0) ? "kg" : "lbs";
  int targetW = getTargetWeightForSet(currentSet);

  u8g2.setCursor(0, 12);
  if (currentTrainingPhase != TR_FINISHED) {
    u8g2.print(valLanguage == 0 ? "Satz " : "Set ");
    u8g2.print(currentSet); u8g2.print(" / "); u8g2.print(valSets);
  } else {
    u8g2.print(valLanguage == 0 ? "TRAINING BEENDET!" : "WORKOUT COMPLETE!");
  }

  u8g2.setCursor(0, 28);
  u8g2.print("Ist: "); u8g2.print(currentWeight, 1); u8g2.print(unitStr);
  u8g2.print(" | "); u8g2.print(targetW); u8g2.print(unitStr);

  u8g2.setCursor(0, 48);
  if (currentTrainingPhase == TR_WORK) {
    if (currentWeight >= targetW) {
      u8g2.print(valLanguage == 0 ? "Halten: " : "Hold: ");
      u8g2.print(timeRemaining); u8g2.print(" s");
    } else {
      u8g2.print(valLanguage == 0 ? "GEWICHT HALTEN!" : "HOLD WEIGHT!");
    }
  } 
  else if (currentTrainingPhase == TR_PAUSE) {
    u8g2.print(valLanguage == 0 ? "Pause: " : "Rest: ");
    u8g2.print(timeRemaining); u8g2.print(" s");
  } 
  else {
    u8g2.print(valLanguage == 0 ? "Gut gemacht!" : "Great job!");
  }

  u8g2.setCursor(0, 62);
  u8g2.print(valLanguage == 0 ? "(Klick = Beenden)" : "(Click = Exit)");
}

void drawListMenu(const char** menuItems, int numItems) {
  const int VISIBLE_ROWS = 4; 
  if (currentIndex < topIndex) topIndex = currentIndex;
  else if (currentIndex >= topIndex + VISIBLE_ROWS) topIndex = currentIndex - VISIBLE_ROWS + 1;

  for (int i = 0; i < VISIBLE_ROWS; i++) {
    int itemIdx = topIndex + i;
    if (itemIdx >= numItems) break;

    int yPos = (i + 1) * 16;
    if (itemIdx == currentIndex) {
      u8g2.setDrawColor(1);
      u8g2.drawBox(0, yPos - 13, 128, 16);
      u8g2.setDrawColor(0); 
      u8g2.setCursor(4, yPos - 3);
      u8g2.print("> "); u8g2.print(menuItems[itemIdx]);
      u8g2.setDrawColor(1); 
    } else {
      u8g2.setCursor(4, yPos - 3);
      u8g2.print("  "); u8g2.print(menuItems[itemIdx]);
    }
  }
}

unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_INTERVAL = 100; 

void loop() {
  updateLoadCell();

  if (WiFi.status() == WL_CONNECTED && !timeSynced) {
    configTzTime("CET-1CEST,M3.5.0,M10.5.0/3", "pool.ntp.org"); 
    timeSynced = true;
  }

  if (rotaryEncoder.encoderChanged()) currentIndex = rotaryEncoder.readEncoder();
  if (rotaryEncoder.isEncoderButtonClicked()) handleButtonClick();

  if (currentState == ST_TRAINING) updateTrainingLogic();
  if (currentState == ST_PERF_START) updatePerformanceTestLogic();

  if (millis() - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    lastDisplayUpdate = millis();

    updateLEDs(); 
    u8g2.clearBuffer();

    switch (currentState) {
      case ST_TOP_MENU: drawListMenu(valLanguage == 0 ? TOP_MENU_DE : TOP_MENU_EN, NUM_TOP_ITEMS); break;
      case ST_MAIN_MENU: drawListMenu(valLanguage == 0 ? MAIN_MENU_DE : MAIN_MENU_EN, NUM_MAIN_ITEMS); break;
      case ST_SUB_INCREASE: drawListMenu(valLanguage == 0 ? SUB_INC_DE : SUB_INC_EN, 3); break;
      case ST_SUB_BUZZER: drawListMenu(valLanguage == 0 ? SUB_BUZ_DE : SUB_BUZ_EN, 3); break;
      case ST_SUB_LED: drawListMenu(valLanguage == 0 ? SUB_LED_DE : SUB_LED_EN, 3); break;
      case ST_SUB_PERF: drawListMenu(valLanguage == 0 ? SUB_PERF_DE : SUB_PERF_EN, 4); break;
      case ST_SUB_CONN: drawListMenu(valLanguage == 0 ? SUB_CONN_DE : SUB_CONN_EN, 4); break;
      
      case ST_TRAINING: drawTrainingScreen(); break;

      case ST_SCALE_READ:
        u8g2.setCursor(0, 15); u8g2.print(valLanguage == 0 ? "LIVE WAAGE:" : "LIVE SCALE:");
        u8g2.setFont(u8g2_font_9x15_te);
        u8g2.setCursor(10, 40); u8g2.print(currentWeight, 1); u8g2.print(valUnit == 0 ? " kg" : " lbs");
        u8g2.setFont(u8g2_font_6x12_te);
        u8g2.setCursor(0, 60); u8g2.print(valLanguage == 0 ? "(Klick = Zurueck)" : "(Click = Back)");
        break;

      case ST_CONN_STATUS:
        u8g2.setCursor(0, 15); u8g2.print("WLAN Status:");
        u8g2.setCursor(0, 30);
        if (WiFi.status() == WL_CONNECTED) {
          u8g2.print("Verbunden!");
          u8g2.setCursor(0, 45); u8g2.print(WiFi.localIP().toString().c_str());
        } else {
          u8g2.print(valWlanState == 1 ? "Verbinde..." : "WLAN ist AUS");
        }
        u8g2.setCursor(0, 60); u8g2.print("(Klick = Zurueck)");
        break;

      case ST_PERF_START:
        if (perfPhase == 1) {
          int cd = 3 - ((millis() - perfTimer) / 1000);
          u8g2.setFont(u8g2_font_9x15_te);
          u8g2.setCursor(30, 35); u8g2.print(valLanguage == 0 ? "START IN: " : "START IN: "); u8g2.print(cd);
          u8g2.setFont(u8g2_font_6x12_te);
        } else {
          u8g2.setCursor(0, 15); u8g2.print("ZIEHEN! / PULL!");
          u8g2.setCursor(0, 30); u8g2.print("Aktuell: "); u8g2.print(currentWeight, 1);
          u8g2.setCursor(0, 45); u8g2.print("Max: "); u8g2.print(perfMaxWeight, 1);
          u8g2.setCursor(0, 60); u8g2.print("(Klick = Stop)");
        }
        break;

      case ST_PERF_RESULTS:
        u8g2.setCursor(0, 10); u8g2.print("Max: "); u8g2.print(perfMaxWeight, 1); u8g2.print(valUnit == 0 ? "kg" : "lb");
        if (perfMaxWeight > 0) {
          for(int i = 1; i < perfCurveCount; i++) {
            int y1 = 63 - (int)((perfCurve[i-1] / perfMaxWeight) * 50.0);
            int y2 = 63 - (int)((perfCurve[i] / perfMaxWeight) * 50.0);
            u8g2.drawLine(i-1, y1, i, y2);
          }
        }
        break;

      case ST_PERF_LEADERBOARD:
        {
          u8g2.setCursor(0, 12); u8g2.print("LEADERBOARD");
          int maxIdx = MAX_LEADERBOARD - 2; 
          if(maxIdx < 0) maxIdx = 0;
          if(currentIndex > maxIdx) { currentIndex = maxIdx; rotaryEncoder.setEncoderValue(currentIndex); }
          if(currentIndex < 0) { currentIndex = 0; rotaryEncoder.setEncoderValue(currentIndex); }

          for(int i = 0; i < 2; i++) { 
            int p = currentIndex + i;
            if(p >= MAX_LEADERBOARD || leaderboard[p].maxWeight <= 0) break;
            int yBase = 32 + (i * 22);
            u8g2.setCursor(0, yBase);
            u8g2.print(p+1); u8g2.print(". "); 
            u8g2.print(leaderboard[p].maxWeight, 1); u8g2.print(valUnit == 0 ? "kg" : "lb");
            
            u8g2.setCursor(18, yBase + 11); 
            if (leaderboard[p].timestamp > 1000000000) { 
              struct tm * timeinfo = localtime(&leaderboard[p].timestamp);
              char tBuf[24];
              strftime(tBuf, sizeof(tBuf), "%d.%m.%y %H:%M", timeinfo);
              u8g2.print(tBuf);
            } else {
              u8g2.print("--.--.-- --:--");
            }
          }
        }
        break;

      default: 
        u8g2.setCursor(0, 15); u8g2.print(valLanguage == 0 ? "Wert:" : "Value:");
        u8g2.setCursor(10, 40); u8g2.print("<  ");
        if (currentState == ST_EDIT_WLAN_STATE || currentState == ST_EDIT_BT_STATE) u8g2.print(valLanguage == 0 ? ON_OFF_DE[currentIndex] : ON_OFF_EN[currentIndex]);
        else if (currentState == ST_EDIT_UNITS) u8g2.print(UNIT_OPT[currentIndex]);
        else if (currentState == ST_EDIT_LANGUAGE) u8g2.print(LANG_OPT[currentIndex]);
        else u8g2.print(currentIndex);
        u8g2.print("  >");
        u8g2.setCursor(0, 60); u8g2.print(valLanguage == 0 ? "(Klicken = Speichern)" : "(Click = Save)");
        break;
    }
    u8g2.sendBuffer();
  }
  delay(1); 
}