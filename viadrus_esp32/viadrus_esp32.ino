/*
  Monitorizare + comanda clapetei de fum (motor pas cu pas) si a clapetei de aer (solenoid),
  boiler pe lemne Viadrus U22 - ESP32
  ---------------------------------------------------------------------------
  Placa: "ESP32 Dev Module", nucleu Arduino-ESP32 3.x (compatibil si cu 2.x).
  Pompele raman comandate de termostatele de contact (nu de acest program).

  Biblioteci necesare (Library Manager):
    - hd44780            (Bill Perry)      -> LCD 20x4 cu adaptor I2C PCF8574
    - OneWire            (>= 2.3.8)        -> DS18B20
    - DallasTemperature  (Miles Burton)    -> DS18B20
    - MAX6675 library    (Adafruit)        -> termocuplu fum
    (Wire, WiFi, HTTPClient, time vin odata cu nucleul ESP32; Stepper.h nu mai e necesara)

  Functii:
    - 5 x DS18B20 (CAZ, TUR, RTR, TIT, TIR) + termocuplu MAX6675 (FUM)
    - alarme: TUR-RTR prea mare (START PB), FUM prea mare, senzor defect, clapeta de fum blocata,
      FUM fara date de la termocuplu, clapeta de aer blocata
    - CLAPETA DE FUM (cea de pe spate, motor pas cu pas), dupa temperatura FUM:
        FUM < 85       -> clapeta de fum MAX
        100 < FUM <=130-> clapeta de fum MID
        FUM > 130      -> clapeta de fum MIN   (intre 85 si 100 ramane unde este)
      cu histerezis, timp minim intre schimbari, limita de pasi si oprire pe limitatoare
      fara citire valida de la termocuplu FUM (mai mult de SENSOR_FAULT_MS) -> clapeta de fum MIN
    - CLAPETA DE AER (cea din fata, solenoid cu retinere prin al doilea L298N), 2 pozitii: INCHIS / DESCHIS
        se deschide la cerere (buton "am alimentat", optional FUM scazut),
        se inchide cand FUM > 150 si ramane inchisa pana la urmatoarea cerere;
        fara date de la termocuplu: inchisa, iar cererile de deschidere sunt refuzate;
        switch de pozitie pe INCHIS: impulsul ratat sau clapeta mutata cu mana se corecteaza automat, apoi alarma
    - buzzer: apasarea butonului tace alarma curenta (se rearmeaza cand alarma dispare)
    - PIR aprinde iluminarea LCD
    - 2 pagini (rotind encoderul): principala si Info
    - data/ora prin NTP; date trimise pe ThingSpeak dintr-un task separat (nu blocheaza clapetele)
    - watchdog, recuperare bus I2C

  ATENTIE: ESP32 lucreaza la 3,3 V si pinii NU sunt tolerant 5 V (inclusiv limitatoarele!).
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <time.h>
#include <esp_task_wdt.h>

#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <max6675.h>

// =====================================================================
//  WIFI / ORA / THINGSPEAK
// =====================================================================
// WIFI_SSID, WIFI_PASS si TS_API_KEY sunt in secrets.h (copie din secrets.h.example; nu se pune in Git)
#include "secrets.h"
const char* const TZ_INFO   = "EET-2EEST,M3.5.0/3,M10.5.0/4";   // Romania
const char* const NTP_1     = "pool.ntp.org";
const char* const NTP_2     = "time.google.com";

constexpr uint32_t TS_PERIOD_MS = 30000;               // ThingSpeak gratuit: minim 15 s intre trimiteri

// =====================================================================
//  PINI (ESP32 DevKit cu ESP32-WROOM-32, 38 pini)
// =====================================================================
constexpr uint8_t PIN_SDA       = 21;   // I2C: doar LCD
constexpr uint8_t PIN_SCL       = 22;
constexpr uint8_t PIN_ONEWIRE   = 4;    // DS18B20 (rezistenta 4,7k la 3,3 V)
constexpr uint8_t PIN_TC_SCK    = 25;   // MAX6675 (SPI software)
constexpr uint8_t PIN_TC_CS     = 26;
constexpr uint8_t PIN_TC_SO     = 36;   // doar intrare - perfect pentru SO
constexpr uint8_t PIN_ENC_A     = 32;
constexpr uint8_t PIN_ENC_B     = 33;
constexpr uint8_t PIN_ENC_SW    = 13;
constexpr uint8_t PIN_PIR       = 34;   // doar intrare (HC-SR501 da 3,3 V)
constexpr uint8_t PIN_BUZZER    = 15;

// Motor pas cu pas prin L298N
constexpr uint8_t PIN_ST_IN1    = 16;
constexpr uint8_t PIN_ST_IN2    = 17;
constexpr uint8_t PIN_ST_IN3    = 18;
constexpr uint8_t PIN_ST_IN4    = 19;
constexpr uint8_t PIN_ST_ENA    = 23;   // ENA/ENB (scoate jumperul de pe modul). Pune 10k la GND pe acest pin.

// Limitatoare / contacte de pozitie: active pe HIGH (ca in programul vechi), conectate la 3,3 V
constexpr uint8_t PIN_FLUE_MIN   = 14;   // pull-down intern
constexpr uint8_t PIN_FLUE_MID   = 27;   // pull-down intern
constexpr uint8_t PIN_FLUE_MAX   = 35;   // doar intrare, FARA pull-down intern -> rezistenta 10k la GND

// Clapeta de aer: solenoid 12 V prin al doilea modul L298N (OUT1/OUT2); jumperul ENA ramane montat.
// Cate 10k la GND pe fiecare pin IN: GPIO12 trebuie sa fie LOW la pornire (strapping), iar la reset pinii devin intrari.
constexpr uint8_t PIN_SOL_IN1   = 12;
constexpr uint8_t PIN_SOL_IN2   = 2;
constexpr uint8_t PIN_AIR_BTN   = 5;    // buton "am alimentat cu lemne": intre pin si GND (pull-up intern)
constexpr uint8_t PIN_AIR_SW    = 39;   // doar intrare, FARA pull intern: 10k la GND; switch NO care se inchide la 3,3 V cand clapeta de aer e INCHISA
// Liber: GPIO0 (strapping, pull-up la pornire)

constexpr uint8_t LCD_ADDR      = 0x3F;  // 0x3F pentru PCF8574A, 0x27 pentru PCF8574

constexpr uint8_t BUZZER_ON     = LOW;   // buzzer activ, comandat pe LOW (ca in programul vechi)
constexpr uint8_t BUZZER_OFF    = HIGH;

constexpr bool    ENC_INVERT    = false; // true daca sensul de rotatie e inversat
constexpr int8_t  ENC_STEPS     = 4;     // tranzitii pe "clic" (4 pentru KY-040; 2 pentru unele modele)

// =====================================================================
//  PRAGURI SI TIMPI
// =====================================================================
constexpr int16_t  DT_MAX              = 50;      // alarma cand TUR - RTR depaseste valoarea
constexpr int16_t  FUM_MAX             = 190;     // alarma cand FUM depaseste (programul vechi: 190 / 175)
constexpr int16_t  HYST_DT             = 2;       // grade
constexpr int16_t  HYST_FUM            = 5;

constexpr uint32_t TEMP_PERIOD_MS      = 2000;    // interval citire temperaturi
constexpr uint32_t TEMP_CONV_MS        = 800;     // conversie DS18B20 12 biti ~750 ms
constexpr uint32_t SENSOR_FAULT_MS     = 15000;   // senzor invalid atat timp => defect
constexpr uint32_t BACKLIGHT_HOLD_MS   = 20000;   // cat ramane aprins ecranul dupa miscare
constexpr uint32_t INFO_TIMEOUT_MS     = 10000;   // pagina Info revine la principala
constexpr uint32_t DRAW_PERIOD_MS      = 250;

// --- Clapeta de fum (motor pas cu pas) ---
constexpr float    FLUE_T_MAX_BELOW     = 85.0f;   // FUM sub valoare       -> clapeta de fum MAX
constexpr float    FLUE_T_MID_ABOVE     = 100.0f;  // FUM peste valoare     -> clapeta de fum MID
constexpr float    FLUE_T_MIN_ABOVE     = 130.0f;  // FUM peste valoare     -> clapeta de fum MIN
constexpr float    FLUE_HYST            = 3.0f;    // grade; evita oscilatia la limita pragurilor
constexpr uint32_t FLUE_DWELL_MS        = 15000;   // timp minim intre doua schimbari de tinta (inchiderea spre MIN e imediata)
constexpr uint16_t FLUE_STEP_MS        = 30;      // 10 rpm la 200 pasi/tura (setSpeed(10) din programul vechi)
constexpr uint16_t FLUE_ENABLE_MS      = 50;      // pauza dupa activarea ENA, inainte de primul pas
constexpr uint16_t FLUE_MAX_STEPS      = 1000;    // limita de siguranta pe o deplasare; masoara cursa reala (vezi Serial) si pune ~1,5x
constexpr uint32_t FLUE_RETRY_MS       = 300000;  // dupa o blocare, reia reglarea dupa 5 minute
constexpr bool     FLUE_INVERT_DIR     = false;   // true daca motorul merge invers fata de limitatoare

// --- Clapeta de aer (solenoid) ---
constexpr float    AIR_CLOSE_ABOVE     = 150.0f;  // FUM peste valoare -> clapeta de aer se inchide si ramane inchisa pana la urmatoarea cerere
constexpr float    AIR_HYST            = 5.0f;    // dupa deschidere, inchiderea se "armeaza" cand FUM scade sub AIR_CLOSE_ABOVE - AIR_HYST (PROVIZORIU)
constexpr uint32_t AIR_MIN_OPEN_MS     = 600000;  // ... sau dupa acest timp de la deschidere, daca FUM n-a scazut deloc (10 min, PROVIZORIU)
constexpr float    AIR_REOPEN_BELOW    = 0.0f;    // deschidere automata cand FUM scade sub valoare; 0 = dezactivata
constexpr uint32_t AIR_MIN_CLOSED_MS   = 600000;  // cat sta inchisa minim inainte de o deschidere automata dupa FUM (PROVIZORIU)
constexpr uint8_t  AIR_SW_CLOSED_LEVEL = HIGH;    // nivelul citit pe PIN_AIR_SW cand clapeta de aer e INCHISA
constexpr uint8_t  AIR_MAX_TRIES       = 3;       // impulsuri consecutive pana la alarma "clapeta de aer blocata"
constexpr uint32_t AIR_RETRY_MS        = 300000;  // dupa alarma, o noua serie de incercari dupa acest timp (5 min)
constexpr uint16_t SOL_PULSE_MS        = 150;     // durata impulsului pentru solenoidul cu retinere (de verificat in fisa, PROVIZORIU)
constexpr uint16_t SOL_MIN_GAP_MS      = 2000;    // pauza dupa un impuls, apoi se verifica switch-ul; si pauza minima intre impulsuri (bobina de 24 W nu e facuta pentru ciclu continuu)
constexpr bool     SOL_OPEN_ON_IN1     = true;    // false daca impulsul pe IN1 inchide in loc sa deschida

// =====================================================================
//  OBIECTE
// =====================================================================
hd44780_I2Cexp lcd(LCD_ADDR);

OneWire oneWire(PIN_ONEWIRE);
DallasTemperature sensors(&oneWire);
MAX6675* thermocouple = nullptr;   // creat in setup() (nu in constructor global)

// Adresele DS18B20 - raman legate de senzorii fizici, le-am pastrat din programul vechi
enum { S_CAZ, S_TUR, S_RTR, S_TIT, S_TIR, S_FUM, S_COUNT };
constexpr uint8_t DS_COUNT = 5;
const uint8_t PROBES[DS_COUNT][8] = {
  { 0x28, 0xFF, 0x35, 0x28, 0x71, 0x15, 0x01, 0x7B },  // Probe01 -> CAZ
  { 0x28, 0xFF, 0x24, 0x8B, 0x71, 0x15, 0x02, 0x09 },  // Probe02 -> TUR
  { 0x28, 0xFF, 0xCD, 0x4C, 0x71, 0x15, 0x02, 0x9F },  // Probe03 -> RTR
  { 0x28, 0xFF, 0x05, 0x5C, 0x71, 0x15, 0x02, 0xBB },  // Probe04 -> TIT
  { 0x28, 0xFF, 0x55, 0x2A, 0x00, 0x16, 0x03, 0xC0 },  // Probe05 -> TIR
};
// Probe06 (nefolosit in programul vechi): { 0x28, 0xFF, 0xF9, 0x42, 0x00, 0x16, 0x03, 0x5E }

float    temp[S_COUNT];          // NAN = valoare invalida
uint32_t lastGood[S_COUNT];

// =====================================================================
//  STARE
// =====================================================================
bool     lcdOk = false;
uint8_t  i2cFails = 0;
uint16_t i2cRecoveries = 0;

enum FluePos : uint8_t { FL_UNKNOWN, FL_MIN, FL_MID, FL_MAX };
enum FlueState : uint8_t { FS_IDLE, FS_MOVING, FS_FAULT };
FluePos   fluePos = FL_UNKNOWN;   // pozitia cunoscuta (dupa ultimul limitator atins)
FluePos   flueDest = FL_MIN;      // destinatia miscarii curente
FluePos   flueTarget = FL_MIN;     // tinta decisa de regulator (MIN pana la prima citire valida)
FlueState flueState = FS_IDLE;
int8_t    flueDir = 0;
uint8_t   fluePhase = 0;
uint8_t   flueHits = 0;
uint16_t  flueSteps = 0;
uint32_t  flueT = 0, flueFaultT = 0, flueChangeT = 0;

enum AirState : uint8_t { AIR_UNKNOWN, AIR_CLOSED, AIR_OPEN };
AirState  airPos   = AIR_UNKNOWN;   // pozitia MASURATA (switch de pe clapeta de aer)
AirState  airWant  = AIR_CLOSED;    // pozitia dorita (la pornire: inchisa)
bool      airArmed = false;         // inchiderea dupa FUM este permisa
bool      solPulse = false;
uint8_t   airTries = 0;             // impulsuri trimise fara sa se vada pozitia dorita
bool      airFault = false;         // clapeta de aer nu ajunge in pozitia dorita
uint32_t  airFaultT = 0;
uint32_t  solPulseEnd = 0, solLastEnd = 0, airOpenT = 0, airCloseT = 0;

enum AlarmId : uint8_t { AL_DT, AL_FUM, AL_FAULT, AL_FLUE, AL_FUMDATA, AL_AIR, AL_COUNT };
struct Alarm { bool active = false; bool silenced = false; } alarms[AL_COUNT];

enum Page : uint8_t { PG_MAIN, PG_INFO, PG_COUNT };
Page     page = PG_MAIN;

uint32_t lastActivity = 0;   // pentru iluminarea LCD
uint32_t lastUiAct = 0;      // pentru timeout pagina Info
uint32_t beepUntil = 0;
bool     blOn = true;

volatile int tsCode = 0;     // ultimul cod HTTP de la ThingSpeak (200 = ok)

// ---------------------------------------------------------------------
//  Watchdog (compatibil cu nucleele 2.x si 3.x)
// ---------------------------------------------------------------------
void wdtSetup() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t c = {};
  c.timeout_ms = 8000;
  c.idle_core_mask = 0;
  c.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&c) != ESP_OK) esp_task_wdt_init(&c);
#else
  esp_task_wdt_init(8, true);
#endif
  esp_task_wdt_add(NULL);
}
inline void wdtFeed() { esp_task_wdt_reset(); }

// ---------------------------------------------------------------------
//  I2C: pornire + recuperare bus (inlocuieste I2C_ClearBus din varianta veche)
// ---------------------------------------------------------------------
void i2cBegin() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(100);
}

void i2cRecover() {
  Wire.end();
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SCL, HIGH);
  delayMicroseconds(10);
  // pana la 9 impulsuri de ceas ca sa elibereze un slave care tine SDA jos
  for (uint8_t i = 0; i < 9 && digitalRead(PIN_SDA) == LOW; i++) {
    digitalWrite(PIN_SCL, LOW);  delayMicroseconds(10);
    digitalWrite(PIN_SCL, HIGH); delayMicroseconds(10);
  }
  // conditie STOP
  pinMode(PIN_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SDA, LOW);  delayMicroseconds(10);
  digitalWrite(PIN_SCL, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_SDA, HIGH); delayMicroseconds(10);
  i2cBegin();
}

bool i2cPing(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// ---------------------------------------------------------------------
//  LCD (scrie doar liniile care s-au schimbat -> mai putin trafic pe I2C, fara palpaieri)
// ---------------------------------------------------------------------
char shadow[4][21];

void lcdInvalidate() { for (auto& r : shadow) r[0] = '\0'; }

void lcdApplyBacklight() {
  if (!lcdOk) return;
  if (blOn) lcd.backlight(); else lcd.noBacklight();
}

void lcdInit() {
  lcdOk = (lcd.begin(20, 4) == 0);
  lcdInvalidate();
  lcdApplyBacklight();
}

void lcdLine(uint8_t row, const char* text) {
  char buf[21];
  snprintf(buf, sizeof buf, "%-20.20s", text);
  if (strcmp(buf, shadow[row]) != 0) {
    lcd.setCursor(0, row);
    lcd.print(buf);
    strcpy(shadow[row], buf);
  }
}

// ---------------------------------------------------------------------
//  Retea + ora (NTP + ceasul intern)
// ---------------------------------------------------------------------
struct tm nowTm;
bool timeOk = false;

void networkInit() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);          // nu blocheaza; se conecteaza in fundal
  configTzTime(TZ_INFO, NTP_1, NTP_2);       // sincronizeaza singur, periodic
}

void timeTask() {
  static uint32_t t = 0;
  if (millis() - t < 500) return;
  t = millis();
  timeOk = getLocalTime(&nowTm, 0);          // false cat timp ceasul nu a fost sincronizat
}

// ---------------------------------------------------------------------
//  Encoder rotativ (decodor prin tabel, in ISR - fara delay, fara I2C)
// ---------------------------------------------------------------------
static const int8_t DRAM_ATTR ENC_TAB[16] = { 0, -1, 1, 0,  1, 0, 0, -1,  -1, 0, 0, 1,  0, 1, -1, 0 };
volatile uint8_t encHist = 0;
volatile int8_t  encAcc = 0;
volatile int16_t encDelta = 0;

void IRAM_ATTR encISR() {
  uint8_t s = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  encHist = ((encHist << 2) | s) & 0x0F;
  encAcc += ENC_TAB[encHist];
  if (encAcc >= ENC_STEPS)       { encDelta += ENC_INVERT ? -1 : 1; encAcc = 0; }
  else if (encAcc <= -ENC_STEPS) { encDelta += ENC_INVERT ? 1 : -1; encAcc = 0; }
}

int16_t encTake() {
  noInterrupts();
  int16_t d = encDelta;
  encDelta = 0;
  interrupts();
  return d;
}

bool buttonEvent() {   // true o singura data la fiecare apasare (cu anti-zgomot)
  static bool lastRaw = HIGH, stable = HIGH;
  static uint32_t t = 0;
  bool raw = digitalRead(PIN_ENC_SW);
  if (raw != lastRaw) { lastRaw = raw; t = millis(); }
  if (millis() - t > 30 && raw != stable) {
    stable = raw;
    if (stable == LOW) return true;
  }
  return false;
}

// ---------------------------------------------------------------------
//  Buzzer (fara delay)
// ---------------------------------------------------------------------
void beepMs(uint16_t ms) { beepUntil = millis() + ms; }

bool anyActive() { for (auto& a : alarms) if (a.active) return true; return false; }
bool anyLoud()   { for (auto& a : alarms) if (a.active && !a.silenced) return true; return false; }
void silenceAll() { for (auto& a : alarms) if (a.active) a.silenced = true; }

uint8_t alarmMask() {
  uint8_t m = 0;
  for (uint8_t i = 0; i < AL_COUNT; i++) if (alarms[i].active) m |= (1 << i);
  return m;
}

void buzzerTask() {
  bool on;
  if (anyLoud()) on = (millis() % 200) < 100;           // 100 ms pornit / 100 ms oprit
  else           on = (int32_t)(beepUntil - millis()) > 0;
  digitalWrite(PIN_BUZZER, on ? BUZZER_ON : BUZZER_OFF);
}

// ---------------------------------------------------------------------
//  Temperaturi (citire nonblocanta)
// ---------------------------------------------------------------------
bool sensorFault(uint8_t i) { return isnan(temp[i]) && (millis() - lastGood[i] > SENSOR_FAULT_MS); }

void storeTemp(uint8_t i, float v) {
  temp[i] = v;
  if (!isnan(v)) lastGood[i] = millis();
}

uint32_t tempT0 = 0;
uint8_t  tempState = 0;

void tempTask() {
  uint32_t now = millis();
  if (tempState == 0) {
    if (now - tempT0 >= TEMP_PERIOD_MS) {
      sensors.requestTemperatures();   // nu blocheaza (setWaitForConversion(false))
      tempT0 = now;
      tempState = 1;
    }
  } else if (now - tempT0 >= TEMP_CONV_MS) {
    for (uint8_t i = 0; i < DS_COUNT; i++) {
      float t = sensors.getTempC(PROBES[i]);
      if (t == DEVICE_DISCONNECTED_C || t < -55.0f || t > 125.0f) t = NAN;
      storeTemp(i, t);
    }
    float f = thermocouple->readCelsius();   // o singura citire per ciclu (MAX6675 are nevoie de >220 ms)
    if (isnan(f) || f < -20.0f || f > 1023.0f) f = NAN;
    storeTemp(S_FUM, f);
    tempState = 0;
  }
}

// ---------------------------------------------------------------------
//  Clapeta de fum: motor pas cu pas (nonblocant) + limitatoare
// ---------------------------------------------------------------------
void stepperEnable(bool on) { digitalWrite(PIN_ST_ENA, on ? HIGH : LOW); }

void stepperPhase(uint8_t p) {   // aceeasi secventa ca Stepper.h cu 4 fire: 1010, 0110, 0101, 1001
  static const uint8_t SEQ[4][4] = { {1,0,1,0}, {0,1,1,0}, {0,1,0,1}, {1,0,0,1} };
  digitalWrite(PIN_ST_IN1, SEQ[p][0]);
  digitalWrite(PIN_ST_IN2, SEQ[p][1]);
  digitalWrite(PIN_ST_IN3, SEQ[p][2]);
  digitalWrite(PIN_ST_IN4, SEQ[p][3]);
}

bool atSwitch(FluePos p) {
  switch (p) {
    case FL_MIN: return digitalRead(PIN_FLUE_MIN) == HIGH;
    case FL_MID: return digitalRead(PIN_FLUE_MID) == HIGH;
    case FL_MAX: return digitalRead(PIN_FLUE_MAX) == HIGH;
    default:     return false;
  }
}

const char* flueName(FluePos p) {
  static const char* const N[4] = { "?", "MIN", "MID", "MAX" };
  return N[p];
}

void flueFault(const char* why) {
  stepperEnable(false);
  flueState = FS_FAULT;
  flueFaultT = millis();
  fluePos = FL_UNKNOWN;
  Serial.printf("CLAPETA DE FUM BLOCATA: %s\n", why);
}

void flueTask() {
  uint32_t now = millis();

  if (flueState == FS_FAULT) {
    if (now - flueFaultT >= FLUE_RETRY_MS) { flueState = FS_IDLE; fluePos = FL_UNKNOWN; }   // reia reglarea
    return;
  }

  if (flueState == FS_IDLE) {
    FluePos dest = (fluePos == FL_UNKNOWN) ? FL_MIN : flueTarget;   // pozitie necunoscuta: mai intai referinta MIN
    if (dest == fluePos) return;
    if (atSwitch(dest)) { fluePos = dest; return; }                // este deja pe limitator

    if (dest == FL_MIN)      flueDir = -1;
    else if (dest == FL_MAX) flueDir = +1;
    else                     flueDir = (fluePos == FL_MAX) ? -1 : +1;   // MID: din MAX scade, din MIN creste

    flueDest = dest;
    flueSteps = 0;
    flueHits = 0;
    stepperEnable(true);
    flueT = now;
    flueState = FS_MOVING;
    return;
  }

  // FS_MOVING
  if (now - flueT < (flueSteps == 0 ? FLUE_ENABLE_MS : FLUE_STEP_MS)) return;
  flueT = now;

  if (atSwitch(flueDest)) {                       // limitatorul trebuie vazut la 2 citiri la rand
    if (++flueHits >= 2) {
      stepperEnable(false);
      fluePos = flueDest;
      flueState = FS_IDLE;
      Serial.printf("Clapeta de fum: %s dupa %u pasi\n", flueName(fluePos), flueSteps);
    }
    return;
  }
  flueHits = 0;

  if (flueDest == FL_MID) {                       // daca ajunge la capatul opus fara sa vada MID => contact MID defect
    if (atSwitch(flueDir < 0 ? FL_MIN : FL_MAX)) { flueFault("contactul MID nu a fost atins"); return; }
  }
  if (flueSteps >= FLUE_MAX_STEPS) { flueFault("limita de pasi depasita (limitator/motor/mecanica)"); return; }

  int8_t d = FLUE_INVERT_DIR ? -flueDir : flueDir;
  fluePhase = (uint8_t)((fluePhase + d + 4) & 3);
  stepperPhase(fluePhase);
  flueSteps++;
}

// Tinta clapetei de fum in functie de FUM, cu histerezis; intre 85 si 100 ramane unde este (ca in programul vechi)
FluePos decideFlue(float t, FluePos cur) {
  if (t > (cur == FL_MIN ? FLUE_T_MIN_ABOVE - FLUE_HYST : FLUE_T_MIN_ABOVE)) return FL_MIN;
  if (t < (cur == FL_MAX ? FLUE_T_MAX_BELOW + FLUE_HYST : FLUE_T_MAX_BELOW)) return FL_MAX;
  if (t > (cur == FL_MID ? FLUE_T_MID_ABOVE - FLUE_HYST : FLUE_T_MID_ABOVE)) return FL_MID;
  return cur;
}

void flueControlTask() {
  float t = temp[S_FUM];
  if (isnan(t)) {
    // fara citire valida de la termocuplu: dupa SENSOR_FAULT_MS (aceeasi conditie ca alarma de senzor)
    // clapeta de fum se inchide pe MIN, ca la temperatura prea mare a fumului; pana atunci pastreaza tinta
    if (sensorFault(S_FUM) && flueTarget != FL_MIN) {
      flueTarget = FL_MIN;
      flueChangeT = millis();
      Serial.println("FUM fara citire valida: clapeta de fum -> MIN");
    }
    return;
  }
  FluePos nt = decideFlue(t, flueTarget);
  if (nt != flueTarget && (nt == FL_MIN || millis() - flueChangeT >= FLUE_DWELL_MS)) {
    flueTarget = nt;
    flueChangeT = millis();
    Serial.printf("Tinta clapeta de fum: %s (FUM=%.1f)\n", flueName(flueTarget), t);
  }
}

void flueStatusText(char* o, size_t n) {
  if (flueState == FS_FAULT)           snprintf(o, n, "Fum:BLOCAT");
  else if (flueState == FS_MOVING)     snprintf(o, n, "Fum:->%s", flueName(flueDest));
  else if (fluePos == FL_UNKNOWN)      snprintf(o, n, "Fum:?");
  else                                 snprintf(o, n, "Fum:%s", flueName(fluePos));
}

// ---------------------------------------------------------------------
//  Clapeta de aer: solenoid cu retinere prin L298N (impulsuri) + switch de pozitie pe INCHIS
//    impuls pe IN1 = o pozitie, impuls pe IN2 = cealalta; intre impulsuri bobina nu are curent.
//    Switch-ul (NO, se inchide la 3,3 V cand clapeta e INCHISA) da pozitia reala; "deschis" = switch inactiv.
//    Un fir rupt se vede ca "deschis": sistemul incearca sa inchida, nu reuseste si da alarma.
//    Daca pozitia citita difera de cea dorita (impuls ratat, clapeta mutata cu mana) se retrimite impulsul,
//    de cel mult AIR_MAX_TRIES ori; apoi alarma AL_AIR si o noua serie dupa AIR_RETRY_MS.
//    Ciclul: se deschide la cerere (buton / FUM scazut), se inchide cand FUM > AIR_CLOSE_ABOVE
//    si ramane inchisa pana la urmatoarea cerere. FUM fara date => inchisa, iar cererile de deschidere sunt refuzate.
// ---------------------------------------------------------------------
const char* airName(AirState a) {
  static const char* const N[3] = { "?", "INCHIS", "DESCHIS" };
  return N[a];
}

void airStatusText(char* o, size_t n) {
  snprintf(o, n, "Aer:%s", airPos == AIR_OPEN ? "DESC" : airPos == AIR_CLOSED ? "INCH" : "?");
}

void solenoidIdle() {
  digitalWrite(PIN_SOL_IN1, LOW);
  digitalWrite(PIN_SOL_IN2, LOW);
}

void airReadSwitch() {   // pozitia reala, cu anti-zgomot 100 ms
  static bool lastRaw = false;
  static uint32_t t = 0;
  uint32_t now = millis();
  bool raw = (digitalRead(PIN_AIR_SW) == AIR_SW_CLOSED_LEVEL);
  if (raw != lastRaw) { lastRaw = raw; t = now; }
  AirState p = raw ? AIR_CLOSED : AIR_OPEN;
  if (now - t >= 100 && p != airPos) {
    airPos = p;
    Serial.printf("Clapeta de aer (switch): %s\n", airName(airPos));
  }
}

void airPulseTask() {
  uint32_t now = millis();
  airReadSwitch();

  if (solPulse) {                                // impuls in curs
    if ((int32_t)(now - solPulseEnd) >= 0) {
      solenoidIdle();
      solPulse = false;
      solLastEnd = now;
    }
    return;
  }
  if (airWant == airPos) {                       // pozitia dorita este si cea citita
    airTries = 0;
    if (airFault) { airFault = false; Serial.println("Clapeta de aer: OK"); }
    return;
  }
  if (airFault) {                                // renuntat: o noua serie dupa AIR_RETRY_MS
    if (now - airFaultT < AIR_RETRY_MS) return;
    airFault = false;
    airTries = 0;
  }
  if (solLastEnd != 0 && now - solLastEnd < SOL_MIN_GAP_MS) return;   // lasa timp ca pozitia sa se vada
  if (airTries >= AIR_MAX_TRIES) {
    airFault = true;
    airFaultT = now;
    Serial.printf("CLAPETA DE AER BLOCATA: dorit %s, citit %s\n", airName(airWant), airName(airPos));
    return;
  }
  bool in1 = ((airWant == AIR_OPEN) == SOL_OPEN_ON_IN1);
  digitalWrite(PIN_SOL_IN1, in1 ? HIGH : LOW);
  digitalWrite(PIN_SOL_IN2, in1 ? LOW : HIGH);
  solPulse = true;
  solPulseEnd = now + SOL_PULSE_MS;
  airTries++;
  Serial.printf("Clapeta de aer: impuls spre %s (incercarea %u)\n", airName(airWant), airTries);
}

bool airButtonEvent() {   // true o singura data la fiecare apasare (anti-zgomot), activ pe LOW
  static bool lastRaw = HIGH, stable = HIGH;
  static uint32_t t = 0;
  bool raw = digitalRead(PIN_AIR_BTN);
  if (raw != lastRaw) { lastRaw = raw; t = millis(); }
  if (millis() - t > 30 && raw != stable) {
    stable = raw;
    if (stable == LOW) return true;
  }
  return false;
}

void airRequestOpen(const char* why) {
  if (sensorFault(S_FUM)) {                      // fara temperatura de fum nu se deschide aerul
    beepMs(300);
    Serial.printf("Clapeta de aer: cerere de deschidere (%s) REFUZATA, FUM fara date\n", why);
    return;
  }
  airWant = AIR_OPEN;
  airOpenT = millis();
  airArmed = false;
  beepMs(50);
  Serial.printf("Clapeta de aer: se deschide (%s)\n", why);
}

void airControlTask() {
  uint32_t now = millis();
  float f = temp[S_FUM];

  if (airButtonEvent()) airRequestOpen("buton");

  if (sensorFault(S_FUM)) {                      // fara date de la termocuplu: inchisa (ca la clapeta de fum)
    if (airWant != AIR_CLOSED) {
      airWant = AIR_CLOSED;
      airCloseT = now;
      Serial.println("FUM fara citire valida: clapeta de aer se inchide");
    }
    return;
  }
  if (isnan(f)) return;                          // lipsa scurta (< SENSOR_FAULT_MS): nu schimba nimic

  if (airWant == AIR_OPEN) {
    if (!airArmed && (f < AIR_CLOSE_ABOVE - AIR_HYST || now - airOpenT >= AIR_MIN_OPEN_MS)) airArmed = true;
    if (airArmed && f > AIR_CLOSE_ABOVE) {
      airWant = AIR_CLOSED;
      airCloseT = now;
      Serial.printf("Clapeta de aer: se inchide (FUM=%.1f)\n", f);
    }
  } else if (AIR_REOPEN_BELOW > 0.0f && f < AIR_REOPEN_BELOW && now - airCloseT >= AIR_MIN_CLOSED_MS) {
    airRequestOpen("FUM scazut");
  }
}

// ---------------------------------------------------------------------
//  Alarme
// ---------------------------------------------------------------------
void setAlarm(uint8_t i, bool on) {
  if (on) {
    alarms[i].active = true;
  } else {
    alarms[i].active = false;
    alarms[i].silenced = false;   // se rearmeaza cand conditia a disparut
  }
}

void evalAlarms() {
  float dt = temp[S_TUR] - temp[S_RTR];
  if (!isnan(dt))
    setAlarm(AL_DT, alarms[AL_DT].active ? dt > (DT_MAX - HYST_DT) : dt > DT_MAX);

  float f = temp[S_FUM];
  if (!isnan(f))
    setAlarm(AL_FUM, alarms[AL_FUM].active ? f > (FUM_MAX - HYST_FUM) : f > FUM_MAX);

  bool fault = sensorFault(S_CAZ) || sensorFault(S_TUR) || sensorFault(S_RTR);
  setAlarm(AL_FAULT, fault);
  setAlarm(AL_FLUE, flueState == FS_FAULT);
  setAlarm(AL_AIR, airFault);
  setAlarm(AL_FUMDATA, sensorFault(S_FUM));   // fara date de la termocuplu: clapeta de fum si clapeta de aer se inchid (vezi flueControlTask / airControlTask)
}

const char* alarmText() {
  static const char* const TXT[AL_COUNT] = { "START PB!!!", "Temp FUM mare!!!", "SENZOR DEFECT!!!", "CL. FUM BLOCATA!", "FUM - NO DATA", "CL. AER BLOCATA!" };
  uint8_t act[AL_COUNT], n = 0;
  for (uint8_t i = 0; i < AL_COUNT; i++) if (alarms[i].active) act[n++] = i;
  if (!n) return nullptr;
  return TXT[act[(millis() / 2000) % n]];   // daca sunt mai multe, le afiseaza pe rand
}

// ---------------------------------------------------------------------
//  Iluminare LCD (PIR)
// ---------------------------------------------------------------------
void backlightTask() {
  if (digitalRead(PIN_PIR) == HIGH || anyLoud()) lastActivity = millis();
  bool want = (millis() - lastActivity) < BACKLIGHT_HOLD_MS;
  if (want != blOn) {
    blOn = want;
    lcdApplyBacklight();
  }
}

// ---------------------------------------------------------------------
//  Verificare periodica I2C si recuperare
// ---------------------------------------------------------------------
void i2cHealthTask() {
  static uint32_t t = 0;
  if (millis() - t < 3000) return;
  t = millis();

  if (lcdOk && i2cPing(LCD_ADDR)) { i2cFails = 0; return; }
  if (lcdOk) i2cFails++;

  // LCD care nu a pornit la boot se reincearca; dupa 2 esecuri la rand: recuperare bus
  if (i2cFails >= 2 || !lcdOk) {
    i2cRecover();
    i2cRecoveries++;
    i2cFails = 0;
    lcdInit();
    Serial.printf("I2C recuperat (#%u), lcdOk=%d\n", i2cRecoveries, lcdOk);
  }
}

// ---------------------------------------------------------------------
//  ThingSpeak (task separat, pe nucleul 0: nu blocheaza clapetele si alarmele)
//    field1 FUM, field2 CAZ, field3 TUR, field4 RTR, field5 TIT, field6 TIR,
//    field7 = 10 x clapeta de aer (0=necunoscut, 1=inchis, 2=deschis) + clapeta de fum (0=necunoscut, 1=MIN, 2=MID, 3=MAX),
//    field8 masca alarme (1=dT, 2=fum, 4=senzor, 8=clapeta de fum, 16=FUM fara date, 32=clapeta de aer)
// ---------------------------------------------------------------------
void appendField(char* url, size_t n, uint8_t idx, float v) {
  if (isnan(v)) return;
  size_t l = strlen(url);
  snprintf(url + l, n - l, "&field%u=%.1f", idx, v);
}

void uploadTask(void*) {
  vTaskDelay(pdMS_TO_TICKS(20000));              // asteapta conectarea la WiFi
  for (;;) {
    if (WiFi.status() == WL_CONNECTED) {
      char url[300];
      snprintf(url, sizeof url, "https://api.thingspeak.com/update?api_key=%s", TS_API_KEY);
      appendField(url, sizeof url, 1, temp[S_FUM]);
      appendField(url, sizeof url, 2, temp[S_CAZ]);
      appendField(url, sizeof url, 3, temp[S_TUR]);
      appendField(url, sizeof url, 4, temp[S_RTR]);
      appendField(url, sizeof url, 5, temp[S_TIT]);
      appendField(url, sizeof url, 6, temp[S_TIR]);
      appendField(url, sizeof url, 7, (float)(10 * airPos + fluePos));
      appendField(url, sizeof url, 8, (float)alarmMask());

      WiFiClientSecure client;
      client.setInsecure();                      // cripteaza traficul, dar nu valideaza certificatul serverului
      HTTPClient http;
      http.setConnectTimeout(4000);
      http.setTimeout(4000);
      if (http.begin(client, url)) {
        tsCode = http.GET();
        http.end();
      } else {
        tsCode = -1;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(TS_PERIOD_MS));
  }
}

// ---------------------------------------------------------------------
//  Interfata (2 pagini LCD)
// ---------------------------------------------------------------------
void fmtT(char* o, size_t n, float v) {
  if (isnan(v)) snprintf(o, n, "  ---"); else snprintf(o, n, "%5.1f", v);
}

void drawAlarmLine() {                           // linia 1: alarma (clipeste) alternand cu starea clapetelor
  const char* t = alarmText();
  char l[32], s[24], a[12];
  if (t && ((millis() / 500) % 2 == 0)) {
    snprintf(l, sizeof l, "   %s", t);
  } else {
    flueStatusText(s, sizeof s);
    airStatusText(a, sizeof a);
    snprintf(l, sizeof l, "%-10s %s", s, a);
  }
  lcdLine(1, l);
}

void drawMain() {
  static const char* const WD[7] = { "Dum", "Lun", "Mar", "Mie", "Joi", "Vin", "Sam" };
  char l[32], a[10], b[10];

  if (timeOk)
    snprintf(l, sizeof l, "   %s-%02d-%02d   %02d:%02d", WD[nowTm.tm_wday],
             nowTm.tm_mday, nowTm.tm_mon + 1, nowTm.tm_hour, nowTm.tm_min);
  else
    snprintf(l, sizeof l, "   fara ora (NTP)");
  lcdLine(0, l);

  drawAlarmLine();

  fmtT(a, sizeof a, temp[S_CAZ]); fmtT(b, sizeof b, temp[S_FUM]);
  snprintf(l, sizeof l, "CAZ=%s  FUM=%s", a, b);
  lcdLine(2, l);

  fmtT(a, sizeof a, temp[S_TUR]); fmtT(b, sizeof b, temp[S_RTR]);
  snprintf(l, sizeof l, "TUR=%s  RTR=%s", a, b);
  lcdLine(3, l);
}

void drawInfo() {
  char l[32], a[10], b[10], w[12];

  if (timeOk)
    snprintf(l, sizeof l, "Info        %02d:%02d:%02d", nowTm.tm_hour, nowTm.tm_min, nowTm.tm_sec);
  else
    snprintf(l, sizeof l, "Info        --:--:--");
  lcdLine(0, l);

  drawAlarmLine();

  if (WiFi.status() == WL_CONNECTED) snprintf(w, sizeof w, "%ddBm", (int)WiFi.RSSI());
  else                               snprintf(w, sizeof w, "--");
  snprintf(l, sizeof l, "WiFi=%s I2Cr=%u", w, i2cRecoveries);
  lcdLine(2, l);

  fmtT(a, sizeof a, temp[S_TIT]); fmtT(b, sizeof b, temp[S_TIR]);
  snprintf(l, sizeof l, "TIT=%s  TIR=%s", a, b);
  lcdLine(3, l);
}

void drawTask() {
  static uint32_t t = 0;
  if (millis() - t < DRAW_PERIOD_MS) return;
  t = millis();
  if (!lcdOk) return;
  if (page == PG_MAIN) drawMain(); else drawInfo();
}

void uiTask() {
  int16_t d = encTake();
  bool pressed = buttonEvent();

  if (d == 0 && !pressed) {
    if (page == PG_INFO && millis() - lastUiAct > INFO_TIMEOUT_MS) page = PG_MAIN;
    return;
  }

  lastUiAct = lastActivity = millis();
  beepMs(4);

  if (pressed && anyLoud()) silenceAll();                        // butonul tace alarma
  if (d) page = (Page)((((int)page + (d % PG_COUNT)) + PG_COUNT) % PG_COUNT);   // encoderul schimba pagina
}

// ---------------------------------------------------------------------
//  Diagnostic pe serial
// ---------------------------------------------------------------------
void serialTask() {
  static uint32_t t = 0;
  if (millis() - t < 10000) return;
  t = millis();
  Serial.printf("CAZ=%.1f TUR=%.1f RTR=%.1f TIT=%.1f TIR=%.1f FUM=%.1f | fum=%s tinta=%s aer=%s | alarme=0x%02X | ora=%d TS=%d\n",
                temp[S_CAZ], temp[S_TUR], temp[S_RTR], temp[S_TIT], temp[S_TIR], temp[S_FUM],
                flueName(fluePos), flueName(flueTarget), airName(airPos), alarmMask(), timeOk, (int)tsCode);
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  wdtSetup();

  // motor oprit inainte de orice altceva (ENA jos => L298N dezactivat)
  pinMode(PIN_ST_ENA, OUTPUT);
  digitalWrite(PIN_ST_ENA, LOW);
  pinMode(PIN_ST_IN1, OUTPUT);
  pinMode(PIN_ST_IN2, OUTPUT);
  pinMode(PIN_ST_IN3, OUTPUT);
  pinMode(PIN_ST_IN4, OUTPUT);
  stepperPhase(0);

  pinMode(PIN_SOL_IN1, OUTPUT);                  // solenoid oprit (ambele intrari LOW) inainte de orice
  pinMode(PIN_SOL_IN2, OUTPUT);
  solenoidIdle();
  pinMode(PIN_AIR_BTN, INPUT_PULLUP);
  pinMode(PIN_AIR_SW, INPUT);                    // GPIO39: fara pull intern, foloseste rezistenta externa de 10k la GND
  airPos = (digitalRead(PIN_AIR_SW) == AIR_SW_CLOSED_LEVEL) ? AIR_CLOSED : AIR_OPEN;   // pozitia reala la pornire

  pinMode(PIN_FLUE_MIN, INPUT_PULLDOWN);
  pinMode(PIN_FLUE_MID, INPUT_PULLDOWN);
  pinMode(PIN_FLUE_MAX, INPUT);                   // GPIO35: fara pull-down intern, foloseste rezistenta externa

  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, BUZZER_OFF);

  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);

  for (uint8_t i = 0; i < S_COUNT; i++) { temp[i] = NAN; lastGood[i] = millis(); }
  lastActivity = millis();
  flueChangeT = millis() - FLUE_DWELL_MS;
  airOpenT = airCloseT = millis();          // prima schimbare de tinta e permisa imediat

  i2cRecover();            // curata bus-ul si porneste Wire
  wdtFeed();
  lcdInit();
  if (lcdOk) {
    lcdLine(0, "Viadrus U22");
    lcdLine(1, "ESP32 fum+aer");
  }

  sensors.begin();
  sensors.setWaitForConversion(false);
  for (uint8_t i = 0; i < DS_COUNT; i++) sensors.setResolution(PROBES[i], 12);
  thermocouple = new MAX6675(PIN_TC_SCK, PIN_TC_CS, PIN_TC_SO);
  tempT0 = millis() - TEMP_PERIOD_MS;   // prima citire imediat

  networkInit();
  if (strncmp(TS_API_KEY, "CHEIA", 5) != 0)
    xTaskCreatePinnedToCore(uploadTask, "thingspeak", 8192, NULL, 1, NULL, 0);
  wdtFeed();

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encISR, CHANGE);

  delay(1500);             // ecranul de pornire ramane vizibil
  lcdInvalidate();
  lastUiAct = millis();
  Serial.println("Viadrus ESP32 pornit; clapeta de fum se aduce pe MIN (referinta), clapeta de aer se inchide daca nu e deja inchisa");
}

void loop() {
  wdtFeed();
  timeTask();
  tempTask();
  evalAlarms();
  flueControlTask();
  flueTask();
  airControlTask();
  airPulseTask();
  uiTask();
  drawTask();
  buzzerTask();
  backlightTask();
  i2cHealthTask();
  serialTask();
  delay(2);
}
