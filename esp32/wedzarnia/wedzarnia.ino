/*
  WĘDZARNIA ESP32
  Sterownik wędzarni: 4 sondy mięsa + sonda komory (NTC 100 kΩ, B 3950 – ok. 110 kΩ w temp. pokojowej, sondy zgodne z ThermoPro),
  grzałka 230 V przez przekaźnik SSR, dane i sterowanie przez WiFi
  (aplikacja „Wędzarnia” na tablecie albo przeglądarka).

  Podłączenie (schemat w README):
    S1..S4 (mięso) -> GPIO32, GPIO33, GPIO34, GPIO35
    K (komora)     -> GPIO36 (VP)
    każdy kanał:   3V3 -> 47 kΩ -> pin -> sonda -> GND, 100 nF pin–GND
    SSR            -> GPIO26 -> 1 kΩ -> baza BC547 (10 kΩ baza–GND), kolektor -> SSR 4−, SSR 3+ -> 5V
    akumulator     -> (opcjonalnie) B+ ogniw -> 100 kΩ -> GPIO39 (VN) -> 100 kΩ -> GND, 100 nF VN–GND
    dioda WiFi     -> +5V -> 470 Ω -> LED -> kolektor BC547, emiter GND; GPIO25 -> 1 kΩ -> baza, 10 kΩ baza-GND
                      (na obudowie, niebieska; świeci = w sieci, miga = łączy się / konfiguracja)
    dioda zasilania-> +5V (J6) -> 470 Ω -> LED (niebieska) -> GND  (bez udziału programu)

  Biblioteki: tylko wbudowane w pakiet ESP32 (WiFi, WebServer, ESPmDNS, Preferences, Update, LittleFS).

  Programy: wędzenie bez programu (zadana komory + cele sond) albo program z etapami (osuszanie, wędzenie,
  parzenie…), każdy z temperaturą komory (stałą albo Delta-T = środek mięsa + X °C) i warunkiem końca
  (czas, sonda, P70, ręcznie). Receptury i archiwum partii są w pamięci ESP32 (LittleFS, partycja „spiffs”).
  Płytka w Arduino IDE: „ESP32 Dev Module”, schemat partycji „Default 4MB with spiffs”
  (dwa miejsca na program – potrzebne do aktualizacji przez WiFi).

  Aktualizacja przez WiFi: aplikacja (Ustawienia → Program sterownika) albo strona http://<adres>/update.
  Nowy program musi się zgłosić w sieci w ciągu 5 minut, inaczej ESP32 wraca do poprzedniego.

  Bezpieczeństwo:
  - regulacja komory: histereza albo PID (grzałka sterowana proporcjonalnie w oknie 10 s, automatyczne strojenie),
  - grzałka działa tylko w trakcie wędzenia (START) i tylko przy poprawnym odczycie komory,
  - przegrzanie komory, brak sondy komory przez 5 min, maks. czas -> grzałka OFF,
  - grzałka pracuje 20 min bez przerwy, a komora nie rośnie -> awaria (sonda komory poza komorą?),
  - zawieszony program -> watchdog restartuje ESP32,
  - po restarcie ESP32 proces NIE wznawia się sam (grzałka zostaje wyłączona),
  - sterowanie odbywa się w ESP32: utrata WiFi albo wyłączony tablet nie przerywa procesu,
  - termik NC w obwodzie 230 V jest i tak konieczny (zabezpieczenie niezależne od elektroniki).
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <LittleFS.h>
#include <time.h>
#include <math.h>
#include <stdarg.h>

#define FW_VERSION "1.3.1"   // wersja programu – zmieniaj przy każdej zmianie programu

// ================== SPRZĘT ==================
static const uint8_t PIN_PROBE[5] = {32, 33, 34, 35, 36};  // S1..S4, K
static const uint8_t PIN_HEATER = 26;   // wejście sterownika SSR (stan wysoki = grzałka ON)
static const uint8_t PIN_LED = 2;       // dioda na płytce: świeci = grzałka ON, miga = brak WiFi
static const uint8_t PIN_WLED = 25;     // dioda WiFi na obudowie: świeci = w sieci domowej, miga wolno = łączy się, szybko = sieć konfiguracyjna
static const uint8_t PIN_BOOT = 0;      // przycisk BOOT: przytrzymaj 5 s = konfiguracja WiFi od nowa
static const uint8_t PIN_BAT = 39;      // VN: napięcie akumulatora przez dzielnik 100k/100k (opcjonalnie)
static const float BAT_DIV = 2.0f;      // (R górny + R dolny) / R dolny

static const float R_FIX = 47000.0f;    // rezystor dzielnika (ok. połowa rezystancji sondy w 25 °C)
// domyślna krzywa sondy przed kalibracją: NTC 100 kΩ w 25 °C, B = 3950
static const float NTC_R25 = 100000.0f;
static const float NTC_BETA = 3950.0f;
static const float VCC = 3.30f;         // napięcie zasilania dzielnika

// ================== SIEĆ ==================
static const char *HOSTNAME = "wedzarnia";        // http://wedzarnia.local
static const char *AP_SSID = "Wedzarnia-ESP32";   // własna sieć, gdy nie ma połączenia z domowym WiFi
static const char *AP_PASS = "wedzarnia";

// ================== REGULACJA ==================
static const uint16_t MIN_ON_GAP_S = 10;     // najkrótsza przerwa przed ponownym włączeniem grzałki
static const uint16_t K_FAULT_LIMIT_S = 300; // brak odczytu komory dłużej niż 5 min = przerwanie
static const uint16_t NO_RISE_LIMIT_S = 1200; // grzałka pracuje 20 min bez przerwy, a komora nie rośnie = awaria
static const float NO_RISE_MIN_C = 2.0f;      // …o co najmniej tyle stopni
static const int HIST_N = 720;               // historia: 720 punktów co minutę = 12 h
static const uint32_t PID_WINDOW_MS = 10000;  // PID: okno sterowania SSR (grzałka wł. przez część okna)
static const uint32_t PID_MIN_PULSE_MS = 200; // krótszych impulsów nie dajemy (SSR i tak przełącza w zerze)
static const float PID_I_BAND = 10.0f;        // całkowanie tylko blisko zadanej (mniejsze przeregulowanie)
static const float TUNE_H = 0.5f;             // strojenie: histereza przekaźnika ±0,5 °C
static const uint8_t TUNE_PEAKS = 4;          // strojenie: tyle szczytów (pierwszy pomijamy)
static const uint32_t TUNE_MAX_MS = 4UL * 3600UL * 1000UL;  // strojenie najdłużej 4 h

#define NP 5   // liczba sond
#define KI 4   // indeks sondy komory

enum State : uint8_t { ST_IDLE, ST_RUN, ST_DONE, ST_FAULT };
static const char *STATE_NAME[] = {"idle", "run", "done", "fault"};

struct Probe {
  float v = 0;          // napięcie na pinie [V]
  float r = NAN;        // rezystancja sondy [Ω] (filtrowana)
  float t = NAN;        // temperatura [°C]
  uint8_t err = 1;      // 0 OK, 1 brak sondy, 2 zwarcie, 3 poza zakresem
  uint8_t badCnt = 0;   // kolejne złe odczyty (odporność na zakłócenia)
  // kalibracja: krzywa beta przechodząca przez punkt (tref, rref)
  float tref = 25.0f, rref = NTC_R25, beta = NTC_BETA;
  float c1t = NAN, c1r = NAN;  // pierwszy punkt kalibracji (do wyliczenia beta z drugiego)
  float c2t = NAN;             // drugi punkt (tylko do pokazania w aplikacji)
};
Probe pr[NP];

struct Cfg {
  float kSet = 70.0f;      // zadana temperatura komory
  float hyst = 2.0f;       // histereza regulacji
  float kMax = 140.0f;     // przegrzanie komory -> awaria
  float target[4] = {70, 70, 70, 70};  // docelowa temp. mięsa; 0 = sonda tylko do podglądu
  uint8_t endMode = 0;     // 0 = koniec, gdy wszystkie sondy dojdą; 1 = gdy dowolna dojdzie
  uint16_t maxMin = 720;   // maksymalny czas procesu [min]
  uint8_t mode = 0;        // regulacja: 0 = histereza, 1 = PID
  float kp = 6.0f;         // PID: wzmocnienie [% mocy na °C]
  float ki = 0.01f;        // PID: całka [% na °C·s]  (Ti = kp/ki = 600 s)
  float kd = 120.0f;       // PID: różniczka [% na °C/s] (Td = kd/kp = 20 s)
  uint8_t tuned = 0;       // 1 = nastawy z automatycznego strojenia
  float heatW = 2000.0f;   // moc grzałki [W] – licznik energii
  float price = 1.10f;     // cena energii [zł/kWh]
  float z = 10.0f;         // P70: wartość z [°C]
  float p70 = 2.0f;        // P70: próg „bezpieczne” [min]
  float nearC = 5.0f;      // alarm: sonda tyle °C przed celem (0 = wył.)
  float devC = 8.0f;       // alarm: komora odbiega od zadanej o tyle °C dłużej niż 5 min (0 = wył.)
} cfg;

Preferences prefs;
WebServer server(80);

State st = ST_IDLE;
char msg[112] = "";
bool heater = false;
uint32_t lastOnMs = 0;       // kiedy grzałka ostatnio się WYŁĄCZYŁA (do przerwy MIN_ON_GAP_S)
uint32_t runStartMs = 0;
uint32_t runEndSec = 0;      // czas trwania zakończonego procesu
bool req[4] = {false, false, false, false};  // sondy, na które czekamy
bool hit[4] = {false, false, false, false};  // sondy, które doszły do celu
uint16_t kBadSec = 0;
uint32_t heatOnSince = 0;     // od kiedy grzałka pracuje bez przerwy
float heatOnTemp = NAN;       // temperatura komory w chwili włączenia
uint32_t evNo = 0;
char evTxt[112] = "";

// historia co minutę: temperatury ×10 (INT16_MIN = brak) + udział pracy grzałki w %
int16_t hist[HIST_N][NP];
uint8_t histH[HIST_N];
int histCount = 0, histHead = 0;
uint32_t lastHistMs = 0;
uint32_t minuteStartMs = 0, minuteOnMs = 0, heatOnAt = 0;   // udział pracy grzałki w bieżącej minucie

// PID
bool pidOn = false;           // grzałką steruje PID (okno czasowe w heaterTick)
float pidI = 0, pidOut = 0, pidTf = NAN;
uint32_t pidLastMs = 0, winStart = 0;

// automatyczne strojenie (metoda przekaźnikowa)
bool tuning = false;
uint8_t tunePh = 0;           // 0 = dogrzewanie do zadanej, 1 = oscylacje
bool tuneRelay = false;
float tuneHi = -1e9f, tuneLo = 1e9f;
uint32_t tuneHiAt = 0, tuneStartMs = 0, tuneLastSwMs = 0;
float tuneMax[8], tuneMin[8];
uint32_t tuneMaxAt[8];
uint8_t tuneNMax = 0, tuneNMin = 0;

// WiFi
// akumulator (opcjonalny): NAN = nie wykryto
float batV = NAN, batK = 1.0f;
uint8_t batPct = 0, batBadCnt = 0, batWarned = 100;

String wifiSsid, wifiPass;
bool staOk = false, apOn = false;
uint32_t staLostMs = 0, apOffAtMs = 0;

// ================== PROGRAM (etapy) ==================
#define MAXST 8
enum StageEnd : uint8_t { SE_TIME, SE_ANY, SE_ALL, SE_P70, SE_MANUAL };
struct Stage {
  char nm[24];   // nazwa etapu
  float k;       // temperatura komory (przy Delta-T: najwyżej tyle)
  float dt;      // > 0: Delta-T – komora = najzimniejsza sonda mięsa + dt
  uint8_t e;     // warunek końca (StageEnd)
  float v;       // wartość warunku: minuty / °C / minuty P70
  uint8_t w;     // 1 = po zakończeniu czekaj na potwierdzenie
};
struct Prog { char nm[40] = ""; char rec[16] = ""; uint8_t n = 0; Stage s[MAXST]; } prog;   // n = 0: bez programu
uint8_t stI = 0;              // bieżący etap
uint32_t stStartMs = 0;       // początek bieżącego etapu
bool stWait = false;          // etap zakończony, czeka na potwierdzenie (Dalej)
bool stNoProbe = false;       // etap czeka na sondę, której nie ma
uint32_t stSec[MAXST];        // sekunda procesu, w której zaczął się etap

// P70: minuty odpowiednika 70 °C zebrane przez środek mięsa
float p70v[4] = {0, 0, 0, 0};

// energia: czas pracy grzałki
uint64_t heatMs = 0;          // łącznie od uruchomienia ESP32 [ms]
uint32_t heatOn0 = 0;         // kiedy grzałka ostatnio się włączyła
uint64_t runHeat0 = 0;        // heatMs na starcie procesu
uint64_t runHeatEnd = 0;      // czas pracy grzałki w zakończonym procesie [ms]
double eSavedSec = 0;         // licznik całkowity zapisany w pamięci [s pracy grzałki]
uint64_t eSavedAt = 0;        // heatMs w chwili odczytu/zapisu licznika
uint32_t eSaveMs = 0;

// zdarzenia (ostatnie 8) – aplikacja i powiadomienia w tle pobierają je z /api/state
enum EvType : uint8_t { EV_INFO, EV_START, EV_STOP, EV_PROBE, EV_NEAR, EV_DEV, EV_DROP, EV_STAGE, EV_WAIT, EV_DONE, EV_FAULT, EV_BAT, EV_TUNE };
static const char *EV_NAME[] = {"info", "start", "stop", "probe", "near", "dev", "drop", "stage", "wait", "done", "fault", "bat", "tune"};
#define EVN 8
struct Ev { uint32_t n; uint8_t ty; uint32_t sec; char tx[100]; };
Ev evs[EVN];

// alarmy w trakcie wędzenia
bool nearSent[4], probeWasOk[4], usedP[4];   // usedP: sonda brała udział (do P70 partii)
uint32_t dropAt[4];
float ring[4][60];            // temperatury sond z ostatniej minuty (co sekundę)
uint8_t ringI = 0, ringN = 0;
bool devReached = false, devSent = false;
uint32_t devSince = 0;

// PIN (pusty = bez blokady)
String pin;
uint8_t pinBad = 0;
uint32_t pinLockAt = 0;

// czas: aplikacja podaje go przy starcie, w sieci domowej także NTP
uint32_t epochBase = 0, epochBaseMs = 0;
int16_t tzMin = 60;

// archiwum partii (LittleFS)
bool fsOk = false;
char batchId[24] = "";        // otwarta partia (zapis co minutę)

// ================== POMOCNICZE ==================
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static void setHeater(bool on) {
  if (on == heater) return;
  heater = on;
  digitalWrite(PIN_HEATER, on ? HIGH : LOW);
  uint32_t now = millis();
  if (!on) { lastOnMs = now; minuteOnMs += now - heatOnAt; heatMs += now - heatOn0; }
  else {
    heatOnAt = now; heatOn0 = now;
    // przy PID impulsy w oknie nie zerują licznika „grzeje bez przerwy” – liczy się dopiero przerwa dłuższa niż okno
    if (!(pidOn && now - lastOnMs < PID_WINDOW_MS + 1000)) { heatOnSince = now; heatOnTemp = pr[KI].t; }
  }
}

static uint32_t runSeconds() {
  if (st == ST_RUN) return (millis() - runStartMs) / 1000UL;
  return runEndSec;
}

static void batchLine(const char *line);
static void vEvent(uint8_t ty, const char *fmt, va_list a) {
  vsnprintf(evTxt, sizeof(evTxt), fmt, a);
  evNo++;
  Ev &e = evs[evNo % EVN];
  e.n = evNo; e.ty = ty; e.sec = runSeconds();
  snprintf(e.tx, sizeof(e.tx), "%s", evTxt);
  Serial.printf("[zdarzenie %lu %s] %s\n", (unsigned long)evNo, EV_NAME[ty], evTxt);
  if (batchId[0]) {
    char line[150];
    snprintf(line, sizeof(line), "e,%lu,%s,", (unsigned long)e.sec, EV_NAME[ty]);
    size_t m = strlen(line);
    for (const char *c = evTxt; *c && m < sizeof(line) - 2; c++) line[m++] = (*c == '\n' || *c == '\r') ? ' ' : *c;
    line[m++] = '\n'; line[m] = 0;
    batchLine(line);
  }
}
static void event(const char *fmt, ...) { va_list a; va_start(a, fmt); vEvent(EV_INFO, fmt, a); va_end(a); }
static void evt(uint8_t ty, const char *fmt, ...) { va_list a; va_start(a, fmt); vEvent(ty, fmt, a); va_end(a); }

// czas uniksowy (0 = nieznany)
static uint32_t epochNow() {
  time_t t = time(nullptr);
  if (t > 1700000000) return (uint32_t)t;
  if (epochBase) return epochBase + (millis() - epochBaseMs) / 1000UL;
  return 0;
}

// energia [kWh] z czasu pracy grzałki
static uint64_t heatMsNow() { return heatMs + (heater ? (uint64_t)(millis() - heatOn0) : 0); }
static float kwhOf(double ms) { return (float)(ms / 3600000.0 * cfg.heatW / 1000.0); }
static float runKwh() { return kwhOf((double)(st == ST_RUN ? heatMsNow() - runHeat0 : runHeatEnd)); }
static double totSec() { return eSavedSec + (double)(heatMsNow() - eSavedAt) / 1000.0; }
static void saveEnergy() {
  eSavedSec = totSec(); eSavedAt = heatMsNow(); eSaveMs = millis();
  prefs.begin("en", false); prefs.putDouble("sec", eSavedSec); prefs.end();
}

// sonda mięsa bierze udział w procesie: podłączona i ma cel (0 = tylko podgląd)
static bool useP(int i) { return cfg.target[i] > 0 && pr[i].err == 0; }
static float coreMin() {
  float m = NAN;
  for (int i = 0; i < 4; i++) if (useP(i) && (isnan(m) || pr[i].t < m)) m = pr[i].t;
  return m;
}
// zadana komory w tej chwili (program: etap, Delta-T)
static float kTarget() {
  if (st == ST_RUN && !tuning && prog.n) {
    const Stage &s = prog.s[stI < prog.n ? stI : prog.n - 1];
    if (s.dt > 0) { float c = coreMin(); if (!isnan(c)) return clampf(c + s.dt, 30.0f, s.k); }
    return s.k;
  }
  return cfg.kSet;
}
// cel sondy w tej chwili (do alarmu „przed celem” i aplikacji)
static float probeGoal(int i) {
  if (prog.n && st == ST_RUN) {
    const Stage &s = prog.s[stI < prog.n ? stI : prog.n - 1];
    return (s.e == SE_ANY || s.e == SE_ALL) ? s.v : 0;
  }
  return cfg.target[i];
}


// ================== PAMIĘĆ NIEULOTNA ==================
static void loadCfg() {
  prefs.begin("cfg", true);
  cfg.kSet = prefs.getFloat("kSet", cfg.kSet);
  cfg.hyst = prefs.getFloat("hyst", cfg.hyst);
  cfg.kMax = prefs.getFloat("kMax", cfg.kMax);
  for (int i = 0; i < 4; i++) {
    char k[4] = {'t', char('1' + i), 0};
    cfg.target[i] = prefs.getFloat(k, cfg.target[i]);
  }
  cfg.endMode = prefs.getUChar("end", cfg.endMode);
  cfg.maxMin = prefs.getUShort("maxMin", cfg.maxMin);
  cfg.mode = prefs.getUChar("mode", cfg.mode) ? 1 : 0;
  cfg.kp = prefs.getFloat("kp", cfg.kp);
  cfg.ki = prefs.getFloat("ki", cfg.ki);
  cfg.kd = prefs.getFloat("kd", cfg.kd);
  cfg.tuned = prefs.getUChar("tuned", cfg.tuned);
  cfg.heatW = prefs.getFloat("heatW", cfg.heatW);
  cfg.price = prefs.getFloat("price", cfg.price);
  cfg.z = prefs.getFloat("z", cfg.z);
  cfg.p70 = prefs.getFloat("p70", cfg.p70);
  cfg.nearC = prefs.getFloat("nearC", cfg.nearC);
  cfg.devC = prefs.getFloat("devC", cfg.devC);
  batK = prefs.getFloat("batK", 1.0f);
  if (!(batK > 0.85f && batK < 1.15f)) batK = 1.0f;
  prefs.end();

  prefs.begin("cal", true);
  // kalibracja zapisana przy innym rezystorze dzielnika (np. 4,7 kΩ ze starszej wersji) nie pasuje – pomijamy ją
  bool calOk = prefs.getFloat("rfix", 0) == R_FIX;
  for (int i = 0; calOk && i < NP; i++) {
    char k[8];
    snprintf(k, sizeof(k), "tr%d", i); pr[i].tref = prefs.getFloat(k, pr[i].tref);
    snprintf(k, sizeof(k), "rr%d", i); pr[i].rref = prefs.getFloat(k, pr[i].rref);
    snprintf(k, sizeof(k), "b%d", i);  pr[i].beta = prefs.getFloat(k, pr[i].beta);
    snprintf(k, sizeof(k), "ct%d", i); pr[i].c1t = prefs.getFloat(k, NAN);
    snprintf(k, sizeof(k), "cr%d", i); pr[i].c1r = prefs.getFloat(k, NAN);
    snprintf(k, sizeof(k), "c2%d", i); pr[i].c2t = prefs.getFloat(k, NAN);
  }
  prefs.end();

  prefs.begin("sec", true);
  pin = prefs.getString("pin", "");
  prefs.end();
  prefs.begin("en", true);
  eSavedSec = prefs.getDouble("sec", 0);
  prefs.end();
}

static void saveCfg() {
  prefs.begin("cfg", false);
  prefs.putFloat("kSet", cfg.kSet);
  prefs.putFloat("hyst", cfg.hyst);
  prefs.putFloat("kMax", cfg.kMax);
  for (int i = 0; i < 4; i++) {
    char k[4] = {'t', char('1' + i), 0};
    prefs.putFloat(k, cfg.target[i]);
  }
  prefs.putUChar("end", cfg.endMode);
  prefs.putUShort("maxMin", cfg.maxMin);
  prefs.putUChar("mode", cfg.mode);
  prefs.putFloat("kp", cfg.kp);
  prefs.putFloat("ki", cfg.ki);
  prefs.putFloat("kd", cfg.kd);
  prefs.putUChar("tuned", cfg.tuned);
  prefs.putFloat("heatW", cfg.heatW);
  prefs.putFloat("price", cfg.price);
  prefs.putFloat("z", cfg.z);
  prefs.putFloat("p70", cfg.p70);
  prefs.putFloat("nearC", cfg.nearC);
  prefs.putFloat("devC", cfg.devC);
  prefs.putFloat("batK", batK);
  prefs.end();
}

static void saveCal() {
  prefs.begin("cal", false);
  prefs.putFloat("rfix", R_FIX);
  for (int i = 0; i < NP; i++) {
    char k[8];
    snprintf(k, sizeof(k), "tr%d", i); prefs.putFloat(k, pr[i].tref);
    snprintf(k, sizeof(k), "rr%d", i); prefs.putFloat(k, pr[i].rref);
    snprintf(k, sizeof(k), "b%d", i);  prefs.putFloat(k, pr[i].beta);
    snprintf(k, sizeof(k), "ct%d", i); prefs.putFloat(k, pr[i].c1t);
    snprintf(k, sizeof(k), "cr%d", i); prefs.putFloat(k, pr[i].c1r);
    snprintf(k, sizeof(k), "c2%d", i); prefs.putFloat(k, pr[i].c2t);
  }
  prefs.end();
}

// ================== POMIAR ==================
static float ntcTemp(const Probe &p, float r) {
  float invT = 1.0f / (p.tref + 273.15f) + logf(r / p.rref) / p.beta;
  return 1.0f / invT - 273.15f;
}

static void readProbes() {
  for (int i = 0; i < NP; i++) {
    uint32_t mv = 0;
    for (int s = 0; s < 32; s++) mv += analogReadMilliVolts(PIN_PROBE[i]);
    float v = mv / 32.0f / 1000.0f;
    Probe &p = pr[i];
    p.v = v;

    uint8_t e = 0;
    float r = NAN, t = NAN;
    if (v > 3.08f) e = 1;            // obwód otwarty: brak sondy albo przerwany przewód
    else if (v < 0.05f) e = 2;       // zwarcie
    else {
      r = R_FIX * v / (VCC - v);
      float rf = (p.err == 0 && !isnan(p.r)) ? p.r + 0.3f * (r - p.r) : r;   // filtr
      t = ntcTemp(p, rf);
      if (isnan(t) || t < -30.0f || t > 320.0f) e = 3;
      r = rf;
    }

    if (e == 0) {
      p.err = 0; p.badCnt = 0; p.r = r; p.t = t;
    } else if (p.err == 0 && ++p.badCnt < 3) {
      // pojedynczy zły odczyt ignorujemy (zostaje poprzednia wartość)
    } else {
      p.err = e; p.badCnt = 3; p.t = NAN;
      p.r = (e == 3) ? R_FIX * v / (VCC - v) : NAN;
    }
  }
}

// ================== AKUMULATOR ==================
// Napięcie ogniwa Li-ion pod obciążeniem sterownika (ok. 150 mA) -> procent naładowania
static const float BAT_V[] = {3.30f, 3.45f, 3.54f, 3.61f, 3.66f, 3.70f, 3.73f, 3.76f, 3.79f, 3.82f, 3.87f, 3.93f, 4.00f, 4.10f, 4.18f};
static const uint8_t BAT_P[] = {0, 3, 6, 11, 18, 26, 34, 42, 50, 58, 66, 74, 82, 92, 100};

static uint8_t batPercent(float v) {
  const int n = sizeof(BAT_V) / sizeof(BAT_V[0]);
  if (v <= BAT_V[0]) return 0;
  if (v >= BAT_V[n - 1]) return 100;
  for (int i = 1; i < n; i++) {
    if (v < BAT_V[i]) return (uint8_t)lroundf(BAT_P[i - 1] + (BAT_P[i] - BAT_P[i - 1]) * (v - BAT_V[i - 1]) / (BAT_V[i] - BAT_V[i - 1]));
  }
  return 100;
}

// co 1 s; brak dzielnika albo odłączony akumulator = batV NAN (aplikacja chowa wskaźnik)
static void readBattery() {
  uint32_t sum = 0, mn = UINT32_MAX, mx = 0;
  for (int s = 0; s < 32; s++) {
    uint32_t m = analogReadMilliVolts(PIN_BAT);
    sum += m; if (m < mn) mn = m; if (m > mx) mx = m;
  }
  float v = sum / 32.0f / 1000.0f * BAT_DIV * batK;
  float spread = (mx - mn) / 1000.0f * BAT_DIV;
  if (v < 2.8f || v > 4.6f || spread > 0.4f) {     // 0 V = brak akumulatora, skaczący odczyt = wolne wejście
    if (batBadCnt < 10) batBadCnt++;
    if (batBadCnt >= 5) { batV = NAN; batWarned = 100; }
    return;
  }
  batBadCnt = 0;
  batV = isnan(batV) ? v : batV + 0.05f * (v - batV);   // uśrednianie ok. 20 s
  batPct = batPercent(batV);
  // ostrzeżenia przy 20% i 10% (jedno na próg, od nowa po naładowaniu powyżej 30%)
  if (batPct > 30) batWarned = 100;
  else if (batPct <= 10 && batWarned > 10) { batWarned = 10; evt(EV_BAT, "Akumulator: zostało %u%% – podłącz zasilanie", batPct); }
  else if (batPct <= 20 && batWarned > 20) { batWarned = 20; evt(EV_BAT, "Akumulator: zostało %u%%", batPct); }
}

// ================== HISTORIA ==================
static void histClear() { histCount = 0; histHead = 0; minuteStartMs = millis(); minuteOnMs = 0; heatOnAt = millis(); }
static uint8_t minuteDuty() {   // % pracy grzałki od początku bieżącej minuty
  uint32_t now = millis(), on = minuteOnMs + (heater ? now - heatOnAt : 0), all = now - minuteStartMs;
  return all ? (uint8_t)clampf(on * 100.0f / all, 0, 100) : (heater ? 100 : 0);
}

static void histPush() {
  for (int i = 0; i < NP; i++)
    hist[histHead][i] = pr[i].err == 0 ? (int16_t)lroundf(pr[i].t * 10.0f) : INT16_MIN;
  histH[histHead] = minuteDuty();
  if (batchId[0]) {   // wiersz archiwum: m,sekunda,S1..S4,K (×10),praca grzałki %,etap,zadana komory (×10)
    char line[96];
    size_t m = snprintf(line, sizeof(line), "m,%lu", (unsigned long)runSeconds());
    for (int i = 0; i < NP; i++) {
      if (hist[histHead][i] == INT16_MIN) m += snprintf(line + m, sizeof(line) - m, ",");
      else m += snprintf(line + m, sizeof(line) - m, ",%d", hist[histHead][i]);
    }
    snprintf(line + m, sizeof(line) - m, ",%u,%u,%ld\n", histH[histHead], prog.n ? stI + 1 : 0, lroundf(kTarget() * 10.0f));
    batchLine(line);
  }
  histHead = (histHead + 1) % HIST_N;
  if (histCount < HIST_N) histCount++;
  minuteStartMs = millis(); minuteOnMs = 0; heatOnAt = millis();
  lastHistMs = millis();
}

// ================== PROCES ==================
static void batchClose(const char *state);
static void finish(State s, const char *fmt, ...) {
  runEndSec = runSeconds();
  runHeatEnd = heatMsNow() - runHeat0;
  bool wasTune = tuning;
  st = s;
  tuning = false; pidOn = false; stWait = false;
  setHeater(false);
  va_list a;
  va_start(a, fmt);
  vsnprintf(msg, sizeof(msg), fmt, a);
  va_end(a);
  evt(wasTune ? EV_TUNE : (s == ST_FAULT ? EV_FAULT : EV_DONE), "%s", msg);
  histPush();
  batchClose(s == ST_FAULT ? "fault" : "done");
  saveEnergy();
}
static void stopRun(const char *why) {   // zatrzymanie ręczne
  runEndSec = runSeconds();
  runHeatEnd = heatMsNow() - runHeat0;
  st = ST_IDLE;
  pidOn = false; stWait = false;
  setHeater(false);
  snprintf(msg, sizeof(msg), "%s", why);
  evt(EV_STOP, tuning ? "Strojenie PID przerwane ręcznie" : "Wędzenie zatrzymane ręcznie");
  tuning = false;
  histPush();
  batchClose("stop");
  saveEnergy();
}

static void runReset() {   // wspólne dla wędzenia i strojenia
  for (int i = 0; i < 4; i++) { hit[i] = false; nearSent[i] = false; usedP[i] = false; probeWasOk[i] = pr[i].err == 0; dropAt[i] = 0; p70v[i] = 0; }
  ringN = 0; ringI = 0;
  devReached = false; devSent = false; devSince = 0;
  kBadSec = 0;
  msg[0] = 0;
  runStartMs = millis();
  runEndSec = 0;
  runHeat0 = heatMsNow(); runHeatEnd = 0;
  pidI = 0; pidOut = 0; pidTf = NAN; pidLastMs = 0; winStart = millis();
  stI = 0; stWait = false; stNoProbe = false;
}

static void stageBegin(uint8_t i) {
  stI = i; stStartMs = millis(); stWait = false; stNoProbe = false;
  stSec[i] = runSeconds();
  for (int j = 0; j < 4; j++) nearSent[j] = false;
  devReached = false; devSent = false; devSince = 0;
  const Stage &s = prog.s[i];
  if (s.dt > 0) evt(EV_STAGE, "Etap %u/%u: %s – komora Delta-T %.0f °C (najwyżej %.0f °C)", i + 1, prog.n, s.nm, s.dt, s.k);
  else evt(EV_STAGE, "Etap %u/%u: %s – komora %.0f °C", i + 1, prog.n, s.nm, s.k);
}

// program w formacie aplikacji: etapy rozdzielone „;”, pola „|”: nazwa|komora|deltaT|warunek|wartość|czekaj
static bool parseProg(const String &src, char *err, size_t errLen) {
  prog.n = 0;
  if (src.length() > 900) { snprintf(err, errLen, "Program za długi"); return false; }
  char buf[904];
  snprintf(buf, sizeof(buf), "%s", src.c_str());
  char *sp1 = nullptr;
  for (char *st1 = strtok_r(buf, ";", &sp1); st1 && prog.n < MAXST; st1 = strtok_r(nullptr, ";", &sp1)) {
    char *f[6] = {0}; int nf = 0;
    char *p = st1;
    f[nf++] = p;
    while (*p && nf < 6) { if (*p == '|') { *p = 0; f[nf++] = p + 1; } p++; }
    if (nf < 5) { snprintf(err, errLen, "Błędny etap %u programu", prog.n + 1); return false; }
    Stage &s = prog.s[prog.n];
    snprintf(s.nm, sizeof(s.nm), "%s", f[0][0] ? f[0] : "Etap");
    s.k = clampf(atof(f[1]), 20, cfg.kMax - 5);
    s.dt = clampf(atof(f[2]), 0, 60);
    s.e = (uint8_t)atoi(f[3]); if (s.e > SE_MANUAL) s.e = SE_TIME;
    s.v = atof(f[4]);
    s.w = nf > 5 && atoi(f[5]) ? 1 : 0;
    if (s.e == SE_TIME) s.v = clampf(s.v, 1, 2880);
    else if (s.e == SE_ANY || s.e == SE_ALL) s.v = clampf(s.v, 30, 120);
    else if (s.e == SE_P70) s.v = clampf(s.v, 0.1f, 1000);
    prog.n++;
  }
  if (!prog.n) { snprintf(err, errLen, "Program nie ma etapów"); return false; }
  return true;
}

static void batchOpen(const char *names);
static bool startProcess(char *err, size_t errLen, const String &progSrc = String(), const char *progName = "",
                         const char *rec = "", const char *names = "") {
  if (st == ST_RUN) { snprintf(err, errLen, "Wędzenie już trwa"); return false; }
  if (pr[KI].err != 0) { snprintf(err, errLen, "Podłącz sondę komory (K) – bez niej grzałka nie ruszy"); return false; }
  if (progSrc.length()) {
    if (!parseProg(progSrc, err, errLen)) return false;
    snprintf(prog.nm, sizeof(prog.nm), "%s", progName && progName[0] ? progName : "Program");
    snprintf(prog.rec, sizeof(prog.rec), "%s", rec ? rec : "");
  } else {
    prog.n = 0; prog.nm[0] = 0; prog.rec[0] = 0;
  }
  runReset();
  for (int i = 0; i < 4; i++) req[i] = cfg.target[i] > 0 && pr[i].err == 0;
  st = ST_RUN;
  tuning = false;
  histClear();
  batchOpen(names);
  histPush();
  if (prog.n) {
    evt(EV_START, "Start programu „%s” (%u etapy, %s)", prog.nm, prog.n, cfg.mode ? "PID" : "histereza");
    stageBegin(0);
  } else {
    evt(EV_START, "Start wędzenia: komora %.0f °C (%s)", cfg.kSet, cfg.mode ? "PID" : "histereza");
  }
  return true;
}

// automatyczne strojenie PID: grzałka wł./wył. wokół zadanej (±TUNE_H), z amplitudy i okresu
// wahań liczymy wzmocnienie krytyczne Ku i okres Tu, a z nich nastawy (reguła Tyreusa–Luybena:
// spokojna regulacja bez dużego przeregulowania, dobra dla wolnych obiektów cieplnych)
static bool startTune(char *err, size_t errLen) {
  if (st == ST_RUN) { snprintf(err, errLen, "Najpierw zakończ wędzenie"); return false; }
  if (pr[KI].err != 0) { snprintf(err, errLen, "Podłącz sondę komory (K) – bez niej strojenie nie ruszy"); return false; }
  prog.n = 0; prog.nm[0] = 0; prog.rec[0] = 0;
  runReset();
  for (int i = 0; i < 4; i++) req[i] = false;
  st = ST_RUN;
  tuning = true; tunePh = 0; tuneRelay = false;
  tuneHi = -1e9f; tuneLo = 1e9f; tuneNMax = tuneNMin = 0;
  tuneStartMs = tuneLastSwMs = millis();
  histClear(); histPush();
  evt(EV_TUNE, "Strojenie PID: komora %.0f °C – nie otwieraj drzwi do końca", cfg.kSet);
  return true;
}

static void tuneFinish() {
  // ostatnie dwa pełne okresy (pierwszy szczyt po dogrzaniu pomijamy)
  float aMax = (tuneMax[tuneNMax - 1] + tuneMax[tuneNMax - 2]) / 2.0f;
  float aMin = (tuneMin[tuneNMin - 1] + tuneMin[tuneNMin - 2]) / 2.0f;
  float a = (aMax - aMin) / 2.0f;
  float tu = ((tuneMaxAt[tuneNMax - 1] - tuneMaxAt[tuneNMax - 3]) / 2.0f) / 1000.0f;
  if (!(a > TUNE_H * 1.05f) || tu < 20.0f || tu > 7200.0f) {
    finish(ST_FAULT, "Strojenie nieudane: wahania %.1f °C, okres %.0f s – spróbuj ponownie przy zamkniętej komorze", a, tu);
    return;
  }
  float ku = 4.0f * 50.0f / (PI * sqrtf(a * a - TUNE_H * TUNE_H));   // przekaźnik 0–100% = ±50%
  float kp = ku / 2.2f, ti = 2.2f * tu, td = tu / 6.3f;
  cfg.kp = clampf(kp, 0.2f, 100.0f);
  cfg.ki = clampf(cfg.kp / ti, 0.0f, 5.0f);
  cfg.kd = clampf(cfg.kp * td, 0.0f, 5000.0f);
  cfg.mode = 1; cfg.tuned = 1;
  saveCfg();
  tuning = false;
  finish(ST_DONE, "Strojenie zakończone: Kp %.1f, Ti %.0f s, Td %.0f s – regulacja PID włączona", cfg.kp, ti, td);
}

static void tuneStep(float t) {
  uint32_t now = millis();
  if (now - tuneStartMs > TUNE_MAX_MS || now - tuneLastSwMs > 90UL * 60UL * 1000UL) {
    tuning = false;
    finish(ST_FAULT, "Strojenie przerwane: komora za długo nie osiąga zadanej – sprawdź grzałkę i drzwi");
    return;
  }
  if (t > tuneHi) { tuneHi = t; tuneHiAt = now; }
  if (t < tuneLo) tuneLo = t;
  if (!tuneRelay && t < cfg.kSet - TUNE_H) {          // włącz: kończy się faza chłodzenia → zapisz szczyt
    if (tunePh == 1 && tuneNMax < 8) { tuneMax[tuneNMax] = tuneHi; tuneMaxAt[tuneNMax] = tuneHiAt; tuneNMax++; }
    tuneRelay = true; tuneLo = t; tuneLastSwMs = now;
  } else if (tuneRelay && t > cfg.kSet + TUNE_H) {    // wyłącz: kończy się faza grzania → zapisz dołek
    if (tunePh == 1 && tuneNMin < 8) { tuneMin[tuneNMin] = tuneLo; tuneNMin++; }
    tunePh = 1;
    tuneRelay = false; tuneHi = t; tuneHiAt = now; tuneLastSwMs = now;
  }
  setHeater(tuneRelay);
  if (tuneNMax >= TUNE_PEAKS && tuneNMin >= TUNE_PEAKS - 1) tuneFinish();
}

static void pidStep(float t) {
  uint32_t now = millis();
  float dt = pidLastMs ? (now - pidLastMs) / 1000.0f : 1.0f;
  if (dt <= 0 || dt > 5) dt = 1.0f;
  if (!pidOn) {   // przełączenie na PID w trakcie: start od bieżącej mocy (bez szarpnięcia)
    pidI = minuteDuty(); pidTf = t; winStart = now;
  }
  pidLastMs = now;
  float tfPrev = isnan(pidTf) ? t : pidTf;
  pidTf = tfPrev + (t - tfPrev) * 0.2f;               // filtr do różniczki (ok. 5 s)
  float e = kTarget() - t;
  float P = cfg.kp * e, D = -cfg.kd * (pidTf - tfPrev) / dt;
  float u = P + pidI + D;
  bool satHi = u >= 100 && e > 0, satLo = u <= 0 && e < 0;   // nie całkuj w stronę nasycenia
  if (fabsf(e) < PID_I_BAND && !satHi && !satLo) pidI += cfg.ki * e * dt;
  pidI = clampf(pidI, 0, 100);
  pidOut = clampf(P + pidI + D, 0, 100);
  pidOn = true;
}

// okno czasowe PID: grzałka wł. przez pidOut % z każdych 10 s (wołane w każdym obiegu pętli)
static void heaterTick() {
  if (!pidOn || st != ST_RUN || pr[KI].err != 0) return;
  uint32_t now = millis();
  if (now - winStart >= PID_WINDOW_MS) winStart += PID_WINDOW_MS * ((now - winStart) / PID_WINDOW_MS);
  uint32_t onMs = (uint32_t)(pidOut * PID_WINDOW_MS / 100.0f);
  if (onMs < PID_MIN_PULSE_MS) onMs = 0;
  if (onMs > PID_WINDOW_MS - PID_MIN_PULSE_MS) onMs = PID_WINDOW_MS;
  setHeater(now - winStart < onMs);
}

// P70: każda sekunda środka mięsa w temperaturze T daje 10^((T−70)/z) s odpowiednika 70 °C
static void p70Step() {
  for (int i = 0; i < 4; i++)
    if (pr[i].err == 0 && pr[i].t >= 50.0f) p70v[i] += powf(10.0f, (pr[i].t - 70.0f) / cfg.z) / 60.0f;
}

static void alarmsStep() {
  uint32_t now = millis();
  // sonda blisko celu
  for (int i = 0; i < 4; i++) {
    float g = probeGoal(i);
    if (cfg.nearC > 0 && useP(i) && g > 0 && !nearSent[i] && pr[i].t >= g - cfg.nearC && pr[i].t < g) {
      nearSent[i] = true;
      evt(EV_NEAR, "Sonda S%d: %.0f °C do celu %.0f °C", i + 1, g - pr[i].t, g);
    }
  }
  // sonda wypadła z mięsa (szybki spadek przy gorącej komorze) albo odłączona
  for (int i = 0; i < 4; i++) {
    bool ok = pr[i].err == 0;
    if (useP(i)) usedP[i] = true;
    if (cfg.target[i] > 0 && probeWasOk[i] && !ok) evt(EV_DROP, "Sonda S%d: brak odczytu – sprawdź wtyk i przewód", i + 1);
    probeWasOk[i] = ok;
    if (ringN >= 60 && useP(i)) {
      float old = ring[i][ringI];   // odczyt sprzed minuty
      if (!isnan(old) && old - pr[i].t >= 8.0f && pr[KI].err == 0 && pr[KI].t > pr[i].t + 15.0f &&
          (!dropAt[i] || now - dropAt[i] > 600000UL)) {
        dropAt[i] = now;
        evt(EV_DROP, "Sonda S%d: spadek o %.0f °C w minutę – sprawdź, czy nie wypadła z mięsa", i + 1, old - pr[i].t);
      }
    }
    ring[i][ringI] = ok ? pr[i].t : NAN;
  }
  ringI = (ringI + 1) % 60;
  if (ringN < 60) ringN++;
  // komora odbiega od zadanej
  if (pr[KI].err == 0 && cfg.devC > 0) {
    float set = kTarget(), d = fabsf(pr[KI].t - set);
    if (d <= (cfg.hyst > 1.5f ? cfg.hyst : 1.5f)) { devReached = true; devSince = 0; devSent = false; }
    else if (devReached && d > cfg.devC) {
      if (!devSince) devSince = now;
      if (!devSent && now - devSince >= 300000UL) {
        devSent = true;
        evt(EV_DEV, "Komora %.0f °C – od 5 min odbiega od zadanej %.0f °C", pr[KI].t, set);
      }
    } else devSince = 0;
  }
}

// warunek końca etapu; noProbe = etap czeka na sondę, której nie ma
static bool stageDone(const Stage &s, bool &noProbe) {
  noProbe = false;
  if (s.e == SE_TIME) return (millis() - stStartMs) / 1000UL >= (uint32_t)(s.v * 60.0f);
  if (s.e == SE_MANUAL) return false;
  int n = 0, ok = 0;
  for (int i = 0; i < 4; i++) {
    if (!useP(i)) continue;
    n++;
    if ((s.e == SE_P70 ? p70v[i] : pr[i].t) >= s.v) ok++;
  }
  if (!n) { noProbe = true; return false; }
  return s.e == SE_ANY ? ok > 0 : ok == n;
}
static void stageNext() {   // następny etap albo koniec programu
  if (stI + 1 >= prog.n) finish(ST_DONE, "Program „%s” zakończony – grzałka wyłączona", prog.nm);
  else stageBegin(stI + 1);
}
// true = proces zakończony
static bool progStep() {
  if (stWait) return false;
  const Stage &s = prog.s[stI];
  bool noP;
  bool d = stageDone(s, noP);
  if (noP && !stNoProbe) {
    stNoProbe = true;
    evt(EV_WAIT, "Etap „%s” czeka na sondę mięsa z celem – podłącz sondę albo przejdź dalej ręcznie", s.nm);
  }
  if (!d) return false;
  if (stI + 1 >= prog.n) { stageNext(); return true; }
  if (s.w) {
    stWait = true;
    evt(EV_WAIT, "Etap „%s” zakończony – potwierdź przejście do „%s”", s.nm, prog.s[stI + 1].nm);
    return false;
  }
  stageNext();
  return st != ST_RUN;
}

static void control1s() {
  bool wasPid = pidOn;
  pidOn = false;   // włączy go z powrotem tylko gałąź PID na końcu
  if (millis() - lastHistMs >= 60000UL) histPush();

  if (st != ST_RUN) { tuning = false; setHeater(false); return; }

  Probe &k = pr[KI];

  if (!tuning) {
    p70Step();
    alarmsStep();
    if (prog.n) {
      if (progStep()) return;
    } else {
      // bez programu: sondy mięsa z celem kończą proces
      int nReq = 0, nHit = 0;
      for (int i = 0; i < 4; i++) {
        if (cfg.target[i] <= 0) { req[i] = false; hit[i] = false; continue; }
        if (pr[i].err == 0) req[i] = true;   // sonda podłączona w trakcie też się liczy
        if (req[i] && !hit[i] && pr[i].err == 0 && pr[i].t >= cfg.target[i]) {
          hit[i] = true;
          evt(EV_PROBE, "Sonda S%d osiągnęła %.0f °C", i + 1, cfg.target[i]);
        }
        if (req[i]) { nReq++; if (hit[i]) nHit++; }
      }
      bool done = cfg.endMode == 0 ? (nReq > 0 && nHit == nReq) : (nHit > 0);
      if (done) {
        finish(ST_DONE, "Mięso osiągnęło zadaną temperaturę – grzałka wyłączona");
        return;
      }
    }
    if (millis() - eSaveMs > 30UL * 60UL * 1000UL) saveEnergy();
  }
  if (!tuning && runSeconds() >= (uint32_t)cfg.maxMin * 60UL) {
    finish(ST_DONE, "Minął maksymalny czas wędzenia (%u min) – grzałka wyłączona", cfg.maxMin);
    return;
  }
  if (k.err == 0 && k.t > cfg.kMax) {
    finish(ST_FAULT, "Przegrzanie komory (%.0f °C) – grzałka wyłączona", k.t);
    return;
  }
  if (k.err != 0) {
    if (++kBadSec >= K_FAULT_LIMIT_S) {
      finish(ST_FAULT, "Brak odczytu z sondy komory przez 5 min – proces przerwany");
      return;
    }
  } else {
    kBadSec = 0;
  }

  // regulacja komory
  if (k.err != 0) { setHeater(false); return; }

  // grzałka grzeje długo, a komora stoi daleko poniżej zadanej: sonda komory wypadła na zewnątrz
  // albo grzałka nie działa
  if (heater && millis() - heatOnSince >= NO_RISE_LIMIT_S * 1000UL) {
    if (k.t < kTarget() - 15.0f && !(k.t - heatOnTemp >= NO_RISE_MIN_C)) {
      finish(ST_FAULT, "Grzałka pracuje 20 min, a komora się nie nagrzewa – sprawdź sondę komory i grzałkę");
      return;
    }
    heatOnSince = millis(); heatOnTemp = k.t;   // sprawdzamy kolejne 20 min
  }

  if (tuning) { tuneStep(k.t); return; }
  if (cfg.mode == 1) { pidOn = wasPid; pidStep(k.t); heaterTick(); return; }

  float kt = kTarget();
  float lo = kt - cfg.hyst / 2.0f, hi = kt + cfg.hyst / 2.0f;
  if (heater && k.t >= hi) setHeater(false);
  else if (!heater && k.t <= lo && millis() - lastOnMs >= MIN_ON_GAP_S * 1000UL) setHeater(true);
}

// ================== JSON ==================
static char jb[9216];
static size_t jl = 0;
static void J(const char *fmt, ...) {
  if (jl >= sizeof(jb) - 1) return;
  va_list a;
  va_start(a, fmt);
  int n = vsnprintf(jb + jl, sizeof(jb) - jl, fmt, a);
  va_end(a);
  if (n > 0) jl = (jl + n < sizeof(jb) - 1) ? jl + n : sizeof(jb) - 1;
}
static void Jf(float v, const char *fmt = "%.1f") {
  if (isnan(v)) J("null"); else J(fmt, v);
}
static void Jstr(const char *s) {   // napis z ucieczką cudzysłowów
  J("\"");
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') J("\\%c", *s);
    else if ((uint8_t)*s >= 0x20) J("%c", *s);
  }
  J("\"");
}

static void cors() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Cache-Control", "no-store");
}
static void sendJb(int code = 200) {
  cors();
  server.send(code, "application/json; charset=utf-8", jb);
}
static void sendResult(bool ok, const char *text) {
  jl = 0;
  J("{\"ok\":%d,\"msg\":", ok ? 1 : 0); Jstr(text); J("}");
  sendJb(ok ? 200 : 400);
}

static void buildState() {
  jl = 0;
  Probe &k = pr[KI];
  J("{\"v\":1,\"fw\":\"%s\",\"st\":\"%s\",\"msg\":", FW_VERSION, STATE_NAME[st]); Jstr(msg);
  J(",\"heat\":%d,\"run\":%lu,\"up\":%lu", heater ? 1 : 0, (unsigned long)runSeconds(), (unsigned long)(millis() / 1000UL));
  J(",\"mode\":%u,\"out\":%.0f", cfg.mode, st == ST_RUN ? (pidOn ? pidOut : (heater ? 100.0f : 0.0f)) : 0.0f);
  J(",\"pid\":{\"kp\":%.2f,\"ki\":%.4f,\"kd\":%.1f,\"tuned\":%u}", cfg.kp, cfg.ki, cfg.kd, cfg.tuned);
  if (tuning) J(",\"tune\":{\"ph\":%u,\"n\":%u,\"need\":%u,\"min\":%lu}", tunePh, tuneNMax, TUNE_PEAKS, (unsigned long)((millis() - tuneStartMs) / 60000UL));
  else J(",\"tune\":null");
  J(",\"end\":%u,\"maxMin\":%u,\"ev\":%lu,\"evt\":", cfg.endMode, cfg.maxMin, (unsigned long)evNo); Jstr(evTxt);
  if (isnan(batV)) J(",\"bat\":null");
  else { J(",\"bat\":{\"v\":"); Jf(batV, "%.2f"); J(",\"pct\":%u}", batPct); }
  J(",\"k\":{\"t\":"); Jf(k.t);
  J(",\"err\":%u,\"set\":", k.err); Jf(st == ST_RUN ? kTarget() : cfg.kSet);
  J(",\"kset\":"); Jf(cfg.kSet);
  J(",\"hyst\":"); Jf(cfg.hyst);
  J(",\"max\":"); Jf(cfg.kMax, "%.0f");
  J(",\"r\":"); Jf(k.r, "%.0f");
  J(",\"bad\":%u}", kBadSec);
  J(",\"p\":[");
  for (int i = 0; i < 4; i++) {
    if (i) J(",");
    J("{\"t\":"); Jf(pr[i].t);
    J(",\"err\":%u,\"tg\":", pr[i].err); Jf(cfg.target[i], "%.0f");
    J(",\"req\":%d,\"hit\":%d,\"r\":", req[i] ? 1 : 0, hit[i] ? 1 : 0); Jf(pr[i].r, "%.0f");
    J(",\"p70\":%.2f,\"goal\":", p70v[i]); Jf(probeGoal(i), "%.0f");
    J("}");
  }
  J("],\"wifi\":{\"sta\":%d,\"ap\":%d,\"rssi\":%d,\"ip\":\"%s\",\"ssid\":",
    staOk ? 1 : 0, apOn ? 1 : 0, staOk ? (int)WiFi.RSSI() : 0,
    staOk ? WiFi.localIP().toString().c_str() : WiFi.softAPIP().toString().c_str());
  Jstr(wifiSsid.c_str());
  J("}");
  // program
  if (prog.n) {
    J(",\"prog\":{\"nm\":"); Jstr(prog.nm); J(",\"rec\":"); Jstr(prog.rec);
    J(",\"i\":%u,\"n\":%u,\"wait\":%d,\"np\":%d,\"el\":%lu,\"ss\":[", stI, prog.n, stWait ? 1 : 0, stNoProbe ? 1 : 0,
      (unsigned long)(st == ST_RUN ? (millis() - stStartMs) / 1000UL : 0));
    for (int i = 0; i <= stI && i < prog.n; i++) J("%s%lu", i ? "," : "", (unsigned long)stSec[i]);
    J("],\"st\":[");
    for (int i = 0; i < prog.n; i++) {
      const Stage &s = prog.s[i];
      J("%s{\"nm\":", i ? "," : ""); Jstr(s.nm);
      J(",\"k\":%.0f,\"dt\":%.0f,\"e\":%u,\"v\":%g,\"w\":%u}", s.k, s.dt, s.e, s.v, s.w);
    }
    J("]}");
  } else J(",\"prog\":null");
  J(",\"p70\":{\"z\":%.1f,\"min\":%.1f}", cfg.z, cfg.p70);
  J(",\"en\":{\"w\":%.0f,\"pr\":%.2f,\"run\":%.3f,\"tot\":%.2f}", cfg.heatW, cfg.price, runKwh(), kwhOf(totSec() * 1000.0));
  J(",\"al\":{\"near\":%.0f,\"dev\":%.0f}", cfg.nearC, cfg.devC);
  J(",\"pin\":%d,\"t\":%lu,\"batch\":", pin.length() ? 1 : 0, (unsigned long)epochNow());
  if (batchId[0]) Jstr(batchId); else J("null");
  J(",\"evs\":[");
  bool first = true;
  for (uint32_t n = evNo >= EVN ? evNo - EVN + 1 : 1; n <= evNo; n++) {
    const Ev &e = evs[n % EVN];
    if (e.n != n) continue;
    J("%s{\"n\":%lu,\"ty\":\"%s\",\"s\":%lu,\"tx\":", first ? "" : ",", (unsigned long)e.n, EV_NAME[e.ty], (unsigned long)e.sec);
    Jstr(e.tx); J("}");
    first = false;
  }
  J("]}");
}

// ================== HTTP: API ==================
static void otaConfirm(const char *why);

// PIN: wymagany do zmian (start, stop, ustawienia, kalibracja, aktualizacja, WiFi, receptury, archiwum)
static int pinCheck() {   // 0 = OK, 1 = brak/błędny, 2 = blokada
  if (!pin.length()) return 0;
  if (pinLockAt && millis() - pinLockAt < 60000UL) return 2;
  pinLockAt = 0;
  String p = server.arg("pin");
  if (p == pin) { pinBad = 0; return 0; }
  if (p.length() && ++pinBad >= 5) { pinBad = 0; pinLockAt = millis(); return 2; }
  return 1;
}
static bool pinOk() {
  int r = pinCheck();
  if (!r) return true;
  jl = 0;
  J("{\"ok\":0,\"pin\":1,\"msg\":");
  Jstr(r == 2 ? "Za dużo błędnych PIN-ów – odczekaj minutę" : (server.arg("pin").length() ? "Błędny PIN" : "Podaj PIN"));
  J("}");
  sendJb(403);
  return false;
}
static void handleState() { buildState(); sendJb(); otaConfirm("aplikacja połączona"); }

static void handleHistory() {
  cors();
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json; charset=utf-8", "");
  char buf[1400];
  size_t n = snprintf(buf, sizeof(buf), "{\"step\":60,\"age\":%lu,\"run\":%lu,\"d\":[",
                      (unsigned long)((millis() - lastHistMs) / 1000UL), (unsigned long)runSeconds());
  int start = (histHead - histCount + HIST_N) % HIST_N;
  for (int j = 0; j < histCount; j++) {
    int idx = (start + j) % HIST_N;
    char row[64];
    size_t m = 0;
    m += snprintf(row + m, sizeof(row) - m, "%s[", j ? "," : "");
    for (int i = 0; i < NP; i++) {
      if (hist[idx][i] == INT16_MIN) m += snprintf(row + m, sizeof(row) - m, "null,");
      else m += snprintf(row + m, sizeof(row) - m, "%d,", hist[idx][i]);
    }
    m += snprintf(row + m, sizeof(row) - m, "%u]", histH[idx]);
    if (n + m >= sizeof(buf) - 4) { server.sendContent(buf, n); n = 0; }
    memcpy(buf + n, row, m);
    n += m;
  }
  n += snprintf(buf + n, sizeof(buf) - n, "]}");
  server.sendContent(buf, n);
  server.sendContent("");
}

static void recTouch(const char *id);
static void clockFromArgs() {
  if (server.hasArg("t")) {
    uint32_t t = (uint32_t)strtoul(server.arg("t").c_str(), nullptr, 10);
    if (t > 1700000000UL) { epochBase = t; epochBaseMs = millis(); }
  }
  if (server.hasArg("tz")) tzMin = (int16_t)clampf(server.arg("tz").toInt(), -720, 840);
}
static void handleCmd() {
  String a = server.arg("do");
  if (a != "ack" && !pinOk()) return;
  char err[112];
  clockFromArgs();
  if (a == "start") {
    String pn = server.arg("pn"), rec = server.arg("rec"), nm = server.arg("nm");
    if (startProcess(err, sizeof(err), server.arg("prog"), pn.c_str(), rec.c_str(), nm.c_str())) {
      if (rec.length()) recTouch(rec.c_str());
      sendResult(true, prog.n ? "Program rozpoczęty" : "Wędzenie rozpoczęte");
    } else sendResult(false, err);
  } else if (a == "next") {
    if (st != ST_RUN || !prog.n || tuning) { sendResult(false, "Nie ma programu w toku"); return; }
    bool last = stI + 1 >= prog.n;
    evt(EV_STAGE, stWait ? "Potwierdzono przejście do następnego etapu" : "Etap „%s” zakończony ręcznie", prog.s[stI].nm);
    stageNext();
    sendResult(true, last ? "Program zakończony" : "Następny etap");
  } else if (a == "tune") {
    if (startTune(err, sizeof(err))) sendResult(true, "Strojenie rozpoczęte");
    else sendResult(false, err);
  } else if (a == "stop") {
    if (st == ST_RUN) stopRun(tuning ? "Strojenie przerwane ręcznie" : "Zatrzymane ręcznie");
    sendResult(true, "Zatrzymane – grzałka wyłączona");
  } else if (a == "ack") {
    if (st == ST_DONE || st == ST_FAULT) { st = ST_IDLE; msg[0] = 0; }
    sendResult(true, "OK");
  } else {
    sendResult(false, "Nieznane polecenie");
  }
}

static void handleSet() {
  bool any = false;
  if (server.args() > (server.hasArg("pin") ? 1 : 0) && !pinOk()) return;
  if (server.hasArg("k")) {
    float k = clampf(server.arg("k").toFloat(), 20, 200);
    if (st == ST_RUN && prog.n && !tuning) prog.s[stI].k = clampf(k, 20, cfg.kMax - 5);   // tylko bieżący etap
    else { cfg.kSet = k; any = true; }
  }
  if (server.hasArg("w"))      { cfg.heatW = clampf(server.arg("w").toFloat(), 100, 6000); any = true; }
  if (server.hasArg("pr"))     { cfg.price = clampf(server.arg("pr").toFloat(), 0, 20); any = true; }
  if (server.hasArg("z"))      { cfg.z = clampf(server.arg("z").toFloat(), 5, 20); any = true; }
  if (server.hasArg("p70"))    { cfg.p70 = clampf(server.arg("p70").toFloat(), 0.1f, 120); any = true; }
  if (server.hasArg("near"))   { cfg.nearC = clampf(server.arg("near").toFloat(), 0, 30); any = true; }
  if (server.hasArg("dev"))    { cfg.devC = clampf(server.arg("dev").toFloat(), 0, 50); any = true; }
  if (server.hasArg("etot"))   { eSavedSec = 0; eSavedAt = heatMsNow(); saveEnergy(); }
  if (server.hasArg("newpin")) {
    String np = server.arg("newpin");
    bool okp = np.length() == 0 || (np.length() >= 4 && np.length() <= 8);
    for (size_t i = 0; i < np.length(); i++) if (np[i] < '0' || np[i] > '9') okp = false;
    if (!okp) { sendResult(false, "PIN to 4–8 cyfr"); return; }
    pin = np;
    prefs.begin("sec", false); prefs.putString("pin", pin); prefs.end();
    sendResult(true, pin.length() ? "PIN ustawiony" : "PIN wyłączony");
    return;
  }
  if (server.hasArg("h"))      { cfg.hyst = clampf(server.arg("h").toFloat(), 0.5f, 20); any = true; }
  if (server.hasArg("kmax"))   { cfg.kMax = clampf(server.arg("kmax").toFloat(), 50, 250); any = true; }
  if (server.hasArg("end"))    { cfg.endMode = server.arg("end").toInt() ? 1 : 0; any = true; }
  if (server.hasArg("maxmin")) { cfg.maxMin = (uint16_t)clampf(server.arg("maxmin").toInt(), 10, 2880); any = true; }
  if (server.hasArg("mode"))   { cfg.mode = server.arg("mode").toInt() ? 1 : 0; any = true; }
  if (server.hasArg("kp"))     { cfg.kp = clampf(server.arg("kp").toFloat(), 0.2f, 100); cfg.tuned = 0; any = true; }
  if (server.hasArg("ki"))     { cfg.ki = clampf(server.arg("ki").toFloat(), 0, 5); cfg.tuned = 0; any = true; }
  if (server.hasArg("kd"))     { cfg.kd = clampf(server.arg("kd").toFloat(), 0, 5000); cfg.tuned = 0; any = true; }
  if (server.hasArg("pidreset")) { Cfg d; cfg.kp = d.kp; cfg.ki = d.ki; cfg.kd = d.kd; cfg.tuned = 0; any = true; }
  for (int i = 0; i < 4; i++) {
    char k[3] = {'t', char('1' + i), 0};
    if (server.hasArg(k)) {
      float t = server.arg(k).toFloat();
      cfg.target[i] = t <= 0 ? 0 : clampf(t, 30, 150);
      if (cfg.target[i] <= 0 || pr[i].err != 0 || pr[i].t < cfg.target[i]) hit[i] = false;  // podniesiony cel
      any = true;
    }
  }
  if (cfg.kMax < cfg.kSet + 10) cfg.kMax = cfg.kSet + 10;
  // kalibracja akumulatora: /api/set?batv=3.95 (napięcie zmierzone miernikiem), batv=0 = bez poprawki
  if (server.hasArg("batv")) {
    float m = server.arg("batv").toFloat();
    if (m <= 0) batK = 1.0f;
    else if (!isnan(batV) && m > 2.8f && m < 4.4f) batK = clampf(batK * m / batV, 0.85f, 1.15f);
    batV = NAN;           // nowa średnia od następnego odczytu
    any = true;
    readBattery();
  }
  if (any) saveCfg();
  buildState();
  sendJb();
}

// kalibracja: /api/cal?t=100  (wszystkie podłączone sondy w tej samej wodzie)
//             /api/cal?t=0&p=2 (tylko S3; p=0..3 mięso, 4 komora)
//             /api/cal?reset=1 (wszystkie)  /api/cal?reset=1&p=2 (tylko S3)
static void probeName(int i, char *out, size_t n) { snprintf(out, n, i == KI ? "K" : "S%d", i + 1); }
static void fmtC(float t, char *out, size_t n) {   // 63.5 -> "63,5"
  long x = lroundf(t * 10.0f);
  snprintf(out, n, "%s%ld,%ld", x < 0 ? "-" : "", labs(x) / 10, labs(x) % 10);
}
static void calReset(int i) {
  pr[i].tref = 25; pr[i].rref = NTC_R25; pr[i].beta = NTC_BETA;
  pr[i].c1t = NAN; pr[i].c1r = NAN; pr[i].c2t = NAN;
}
static void handleCal() {
  if ((server.hasArg("t") || server.hasArg("reset")) && !pinOk()) return;
  int only = server.hasArg("p") ? server.arg("p").toInt() : -1;
  if (only >= NP || (server.hasArg("p") && only < 0)) { sendResult(false, "Nieznana sonda"); return; }
  char name[4] = "";
  if (only >= 0) probeName(only, name, sizeof(name));
  if (server.hasArg("reset")) {
    if (st == ST_RUN) { sendResult(false, "Kalibracja niedostępna w trakcie wędzenia"); return; }
    char out[96];
    if (only >= 0) {
      calReset(only);
      snprintf(out, sizeof(out), "%s: przywrócono kalibrację fabryczną", name);
    } else {
      for (int i = 0; i < NP; i++) calReset(i);
      snprintf(out, sizeof(out), "Kalibracja wszystkich sond przywrócona do ustawień fabrycznych");
    }
    saveCal();
    sendResult(true, out);
    return;
  }
  if (server.hasArg("t")) {
    if (st == ST_RUN) { sendResult(false, "Kalibracja niedostępna w trakcie wędzenia"); return; }
    float T = server.arg("t").toFloat();
    char ts[12]; fmtC(T, ts, sizeof(ts));
    if (T < -10.0f || T > 160.0f) { sendResult(false, "Temperatura wzorcowa poza zakresem −10…160 °C"); return; }
    char done[64] = "", bad[96] = "";
    bool beta2 = false;
    for (int i = 0; i < NP; i++) {
      if (only >= 0 && i != only) continue;
      Probe &p = pr[i];
      char nm[4]; probeName(i, nm, sizeof(nm));
      if (p.err != 0 || isnan(p.r)) {
        if (only >= 0) {
          char out[96]; snprintf(out, sizeof(out), "%s: brak poprawnego odczytu (sonda odłączona albo uszkodzona)", nm);
          sendResult(false, out); return;
        }
        continue;
      }
      if (p.v > 3.0f || p.v < 0.12f) {  // poza zakresem, w którym ADC mierzy wiarygodnie
        strncat(bad, " ", sizeof(bad) - strlen(bad) - 1);
        strncat(bad, nm, sizeof(bad) - strlen(bad) - 1);
        continue;
      }
      float r = p.r;
      if (isnan(p.c1t) || fabsf(T - p.c1t) < 15.0f) {
        // pierwszy punkt (albo powtórzony): przesuwa krzywą, beta bez zmian
        p.tref = T; p.rref = r; p.c1t = T; p.c1r = r; p.c2t = NAN;
      } else {
        // drugi punkt: wylicza beta z dwóch temperatur
        float b = logf(p.c1r / r) / (1.0f / (p.c1t + 273.15f) - 1.0f / (T + 273.15f));
        if (b < 2000 || b > 6000 || isnan(b)) {
          strncat(bad, " ", sizeof(bad) - strlen(bad) - 1);
          strncat(bad, nm, sizeof(bad) - strlen(bad) - 1);
          continue;
        }
        p.beta = b; p.tref = p.c1t; p.rref = p.c1r; p.c2t = T;
        beta2 = true;
      }
      strncat(done, " ", sizeof(done) - strlen(done) - 1);
      strncat(done, nm, sizeof(done) - strlen(done) - 1);
    }
    saveCal();
    char out[320];
    if (only >= 0 && done[0]) {
      if (beta2) snprintf(out, sizeof(out), "%s: zapisano drugi punkt %s °C, nowa beta %.0f", name, ts, pr[only].beta);
      else snprintf(out, sizeof(out), "%s: zapisano punkt %s °C", name, ts);
    }
    else if (only >= 0) snprintf(out, sizeof(out), "%s: nic nie zapisano – odczyt poza zakresem albo punkt niezgodny z poprzednim (sprawdź temperaturę wzorcową)", name);
    else if (done[0] && !bad[0]) snprintf(out, sizeof(out), "Zapisano punkt %s °C dla:%s", ts, done);
    else if (done[0]) snprintf(out, sizeof(out), "Zapisano %s °C dla:%s. Pominięte (zły odczyt):%s", ts, done, bad);
    else if (bad[0]) snprintf(out, sizeof(out), "Nic nie zapisano – odczyt poza zakresem:%s", bad);
    else snprintf(out, sizeof(out), "Nic nie zapisano – brak podłączonych sond");
    sendResult(done[0] != 0, out);
    return;
  }
  // bez parametrów: aktualne dane kalibracji
  jl = 0;
  J("{\"rfix\":%.0f,\"p\":[", R_FIX);
  for (int i = 0; i < NP; i++) {
    if (i) J(",");
    J("{\"tref\":"); Jf(pr[i].tref);
    J(",\"rref\":"); Jf(pr[i].rref, "%.0f");
    J(",\"beta\":"); Jf(pr[i].beta, "%.0f");
    J(",\"c1\":"); Jf(pr[i].c1t);
    J(",\"c2\":"); Jf(pr[i].c2t);
    J(",\"t\":"); Jf(pr[i].t);
    J(",\"r\":"); Jf(pr[i].r, "%.0f");
    J(",\"v\":%.3f,\"err\":%u}", pr[i].v, pr[i].err);
  }
  J("]}");
  sendJb();
}

// ================== AKTUALIZACJA PRZEZ WIFI (OTA) ==================
// POST /api/ota?size=<bajty>&md5=<suma>  (multipart, pole „fw”) – nowy program trafia do wolnego
// miejsca na program; stary zostaje, dopóki nowy nie zostanie w całości zapisany i sprawdzony.
static bool otaPending = false;          // nowy program po aktualizacji czeka na potwierdzenie
static uint32_t otaRestartAt = 0;        // restart po wysłaniu odpowiedzi
static char otaErr[120] = "";
static size_t otaGot = 0;

// rdzeń ESP32 nie zatwierdza programu sam – robimy to, gdy nowy program działa (otaConfirm)
extern "C" bool verifyRollbackLater() { return true; }

static void otaCheckBoot() {
  esp_ota_img_states_t s;
  const esp_partition_t *run = esp_ota_get_running_partition();
  if (run && esp_ota_get_state_partition(run, &s) == ESP_OK && s == ESP_OTA_IMG_PENDING_VERIFY) {
    otaPending = true;
    event("Nowy program " FW_VERSION " – czekam na potwierdzenie działania");
  }
}
static void otaConfirm(const char *why) {
  if (!otaPending) return;
  otaPending = false;
  esp_ota_mark_app_valid_cancel_rollback();
  event("Aktualizacja zakończona: program " FW_VERSION " działa (%s)", why);
}
static void otaLoop() {
  if (otaRestartAt && (int32_t)(millis() - otaRestartAt) > 0) { Serial.println("Restart po aktualizacji"); delay(100); ESP.restart(); }
  if (!otaPending) return;
  if (staOk && millis() > 120000UL) otaConfirm("WiFi połączone");            // sieć działa – aktualizacje dalej możliwe
  else if (millis() > 300000UL && st != ST_RUN) {                            // 5 min bez sieci: wracamy do poprzedniego
    Serial.println("Nowy program nie połączył się z siecią – powrót do poprzedniej wersji");
    delay(100);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}
static void otaFail(const char *t) { if (!otaErr[0]) snprintf(otaErr, sizeof(otaErr), "%s", t); }
static void otaUpdErr(bool atBegin) {
  // tłumaczenie błędów biblioteki Update na zrozumiały komunikat
  int e = Update.getError();
  if (atBegin && (e == UPDATE_ERROR_SPACE || e == UPDATE_ERROR_SIZE || e == UPDATE_ERROR_NO_PARTITION))
    otaFail("Brak miejsca na nowy program – wgraj raz kablem z partycjami „Default 4MB with spiffs”");
  else if (e == UPDATE_ERROR_MD5) otaFail("Plik uszkodzony – suma kontrolna się nie zgadza");
  else if (e == UPDATE_ERROR_MAGIC_BYTE) otaFail("To nie jest program dla ESP32 (zły plik .bin)");
  else if (e == UPDATE_ERROR_SPACE || e == UPDATE_ERROR_SIZE) otaFail("Plik ma inny rozmiar niż zapowiedziany – stary program zostaje");
  else { char t[110]; snprintf(t, sizeof(t), "Błąd zapisu programu (%s) – stary program zostaje", Update.errorString()); otaFail(t); }
}
static void otaUpload() {
  HTTPUpload &u = server.upload();
  feedLoopWDT();   // zapis trwa dłużej niż jeden obieg pętli – nie dajmy się zrestartować watchdogowi
  if (u.status == UPLOAD_FILE_START) {
    otaErr[0] = 0; otaGot = 0;
    if (pinCheck()) { otaFail(server.arg("pin").length() ? "Błędny PIN" : "Podaj PIN"); return; }
    if (st == ST_RUN) { otaFail("Aktualizacja niedostępna w trakcie wędzenia"); return; }
    setHeater(false);
    size_t size = server.hasArg("size") ? (size_t)server.arg("size").toInt() : 0;
    Serial.printf("Aktualizacja: start, %u B\n", (unsigned)size);
    if (!Update.begin(size > 0 ? size : UPDATE_SIZE_UNKNOWN, U_FLASH)) { otaUpdErr(true); return; }
    if (server.hasArg("md5") && server.arg("md5").length() == 32) Update.setMD5(server.arg("md5").c_str());
  } else if (u.status == UPLOAD_FILE_WRITE) {
    if (otaErr[0]) return;
    if (Update.write(u.buf, u.currentSize) != u.currentSize) { otaUpdErr(false); Update.abort(); return; }
    otaGot += u.currentSize;
  } else if (u.status == UPLOAD_FILE_END) {
    if (otaErr[0]) return;
    if (!Update.end(true)) { otaUpdErr(false); return; }
    Serial.printf("Aktualizacja: zapisano %u B\n", (unsigned)otaGot);
  } else if (u.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    otaFail("Przesyłanie przerwane – stary program zostaje");
  }
}
static void otaDone() {
  if (!otaErr[0] && !Update.isFinished()) otaFail("Nie odebrano pliku programu");
  if (otaErr[0]) {
    event("Aktualizacja nieudana: %s", otaErr);
    sendResult(false, otaErr);
    return;
  }
  event("Aktualizacja: program zapisany (%u kB) – restart", (unsigned)(otaGot / 1024));
  sendResult(true, "Program zapisany – sterownik uruchamia się ponownie");
  otaRestartAt = millis() + 1000;
}
static void handleOtaOptions() { cors(); server.sendHeader("Access-Control-Allow-Headers", "*"); server.send(204); }

static const char PAGE_UPDATE[] PROGMEM = R"HTML(<!doctype html><html lang="pl"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Wędzarnia – aktualizacja</title>
<style>body{font:16px system-ui,sans-serif;margin:0;padding:16px;background:#0d121b;color:#e7ebf2;max-width:560px}
h1{font-size:20px}.m{color:#93a0b6;font-size:14px}button,input{font:inherit;margin:8px 0}button{padding:10px 16px;border-radius:8px;border:0;background:#f0a53a;color:#111;font-weight:700}
progress{width:100%;height:16px}a{color:#f0a53a}</style></head><body>
<h1>Aktualizacja programu sterownika</h1><p class="m">Program w sterowniku: <b id="v">…</b>. Wybierz plik <b>wedzarnia.bin</b> (z GitHuba albo z Arduino IDE: Szkic → Eksportuj skompilowany plik binarny).</p>
<input type="file" id="f" accept=".bin"><br><input id="pn" type="password" inputmode="numeric" placeholder="PIN (jeśli ustawiony)"><br><button id="b">Wgraj</button><progress id="p" max="100" value="0" hidden></progress><p id="s" class="m"></p>
<p class="m"><a href="/">← wróć</a></p>
<script>
const $=i=>document.getElementById(i);
fetch('/api/state').then(r=>r.json()).then(d=>$('v').textContent=d.fw||'?').catch(()=>{});
$('b').onclick=()=>{const f=$('f').files[0];if(!f){$('s').textContent='Najpierw wybierz plik .bin';return}
const fd=new FormData();fd.append('fw',f,f.name);const x=new XMLHttpRequest();$('p').hidden=false;$('b').disabled=true;
x.upload.onprogress=e=>{if(e.lengthComputable){$('p').value=e.loaded*100/e.total;$('s').textContent='Wysyłam… '+Math.round(e.loaded*100/e.total)+'%'}};
x.onload=()=>{let m='';try{m=JSON.parse(x.responseText).msg}catch(e){m=x.responseText}$('s').textContent=m;
if(x.status==200){let n=0;const t=setInterval(()=>{fetch('/api/state').then(r=>r.json()).then(d=>{clearInterval(t);$('s').textContent='Gotowe – program w sterowniku: '+d.fw;$('v').textContent=d.fw}).catch(()=>{if(++n>45){clearInterval(t);$('s').textContent='Sterownik nie odpowiada – sprawdź za chwilę'}})},2000)}else $('b').disabled=false};
x.onerror=()=>{$('s').textContent='Błąd połączenia – stary program zostaje';$('b').disabled=false};
x.open('POST','/api/ota?size='+f.size+'&pin='+encodeURIComponent($('pn').value));x.send(fd)};
</script></body></html>)HTML";
static void handleUpdatePage() { server.send(200, "text/html; charset=utf-8", PAGE_UPDATE); }

// ================== PLIKI: RECEPTURY I ARCHIWUM PARTII ==================
// LittleFS na partycji „spiffs” (1,4 MB). Partia = plik /b/<id>.csv:
//   1. wiersz: JSON z opisem (program, etapy, cele, nazwy sond, moc grzałki…)
//   m,sekunda,S1,S2,S3,S4,K (×10, puste = brak),praca grzałki %,etap,zadana komory ×10   – co minutę
//   e,sekunda,typ,tekst                                                              – zdarzenia
//   ostatni wiersz: JSON z wynikiem (stan, czas, kWh, koszt, P70, początki etapów)
// /b/idx.csv – spis partii: id;start;czas;stan;nazwa;kWh;koszt;P70 min;komunikat
// /b/<id>.n – notatka do partii (JSON z aplikacji), /r/<id>.json – receptura (JSON z aplikacji)
uint32_t batchT0 = 0;

static bool idOk(const String &id, size_t maxLen) {
  if (!id.length() || id.length() > maxLen) return false;
  for (size_t i = 0; i < id.length(); i++) {
    char c = id[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || c == '-' || c == '_')) return false;
  }
  return true;
}
static String fsRead(const String &path) {
  String s;
  File f = LittleFS.open(path, "r");
  if (f) { s = f.readString(); f.close(); }
  return s;
}
static void fsWrite(const String &path, const String &s, const char *mode = "w") {
  File f = LittleFS.open(path, mode);
  if (f) { f.print(s); f.close(); }
}
static String csvClean(const char *t) {   // bez średników i nowych linii (pola spisu)
  String o;
  for (; *t; t++) o += (*t == ';') ? ',' : ((*t == '\n' || *t == '\r') ? ' ' : *t);
  return o;
}

static void batchLine(const char *line) {
  if (!fsOk || !batchId[0]) return;
  fsWrite(String("/b/") + batchId + ".csv", line, "a");
}
static void batchRemove(const String &id) {
  LittleFS.remove("/b/" + id + ".csv");
  LittleFS.remove("/b/" + id + ".n");
}
// pamięć zapełniona w 75 %: usuwamy najstarsze partie
static void fsTrim() {
  String idx = fsRead("/b/idx.csv");
  bool changed = false;
  while (LittleFS.usedBytes() > LittleFS.totalBytes() * 3 / 4 && idx.length()) {
    int nl = idx.indexOf('\n');
    String line = nl < 0 ? idx : idx.substring(0, nl);
    idx = nl < 0 ? String() : idx.substring(nl + 1);
    int sc = line.indexOf(';');
    if (sc > 0) { batchRemove(line.substring(0, sc)); Serial.printf("Archiwum: usunięto najstarszą partię %s\n", line.substring(0, sc).c_str()); }
    changed = true;
  }
  if (changed) fsWrite("/b/idx.csv", idx);
}

static void batchOpen(const char *names) {
  batchId[0] = 0;
  if (!fsOk) return;
  fsTrim();
  batchT0 = epochNow();
  char date[16];
  if (batchT0) {
    time_t lt = (time_t)batchT0 + tzMin * 60;
    struct tm tm;
    gmtime_r(&lt, &tm);
    snprintf(date, sizeof(date), "%04d-%02d-%02d", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday);
  } else {
    snprintf(date, sizeof(date), "partia");
  }
  String idx = "\n" + fsRead("/b/idx.csv");
  for (int n = 1; n < 1000; n++) {
    char id[24];
    snprintf(id, sizeof(id), "%s-%d", date, n);
    if (idx.indexOf(String("\n") + id + ";") < 0 && !LittleFS.exists(String("/b/") + id + ".csv")) {
      snprintf(batchId, sizeof(batchId), "%s", id);
      break;
    }
  }
  if (!batchId[0]) return;
  jl = 0;
  J("{\"id\":\"%s\",\"t0\":%lu,\"tz\":%d,\"fw\":\"%s\",\"nm\":", batchId, (unsigned long)batchT0, tzMin, FW_VERSION);
  Jstr(prog.n ? prog.nm : "Bez programu");
  J(",\"rec\":"); Jstr(prog.rec);
  J(",\"reg\":\"%s\",\"k\":%.0f,\"end\":%u,\"maxMin\":%u,\"tg\":[%.0f,%.0f,%.0f,%.0f],\"w\":%.0f,\"pr\":%.2f,\"z\":%.1f,\"p70min\":%.1f,\"names\":",
    cfg.mode ? "pid" : "hist", cfg.kSet, cfg.endMode, cfg.maxMin, cfg.target[0], cfg.target[1], cfg.target[2], cfg.target[3],
    cfg.heatW, cfg.price, cfg.z, cfg.p70);
  Jstr(names ? names : "");
  J(",\"st\":[");
  for (int i = 0; i < prog.n; i++) {
    const Stage &s = prog.s[i];
    J("%s{\"nm\":", i ? "," : ""); Jstr(s.nm);
    J(",\"k\":%.0f,\"dt\":%.0f,\"e\":%u,\"v\":%g,\"w\":%u}", s.k, s.dt, s.e, s.v, s.w);
  }
  J("]}\n");
  fsWrite(String("/b/") + batchId + ".csv", jb);
  fsWrite("/b/cur", batchId);
}

static void batchIndex(const char *id, uint32_t t0, uint32_t dur, const char *state, const char *name, float kwh, const char *m) {
  float pm = NAN;
  for (int i = 0; i < 4; i++) if (usedP[i] && (isnan(pm) || p70v[i] < pm)) pm = p70v[i];
  char head[96], tail[48];
  snprintf(head, sizeof(head), "%s;%lu;%lu;%s;", id, (unsigned long)t0, (unsigned long)dur, state);
  if (isnan(pm)) snprintf(tail, sizeof(tail), ";%.3f;%.2f;;", kwh, kwh * cfg.price);
  else snprintf(tail, sizeof(tail), ";%.3f;%.2f;%.2f;", kwh, kwh * cfg.price, pm);
  fsWrite("/b/idx.csv", String(head) + csvClean(name) + tail + csvClean(m) + "\n", "a");
}

static void batchClose(const char *state) {
  if (!batchId[0]) return;
  float kwh = runKwh();
  jl = 0;
  J("{\"end\":1,\"st\":\"%s\",\"dur\":%lu,\"kwh\":%.3f,\"cost\":%.2f,\"msg\":", state, (unsigned long)runSeconds(), kwh, kwh * cfg.price);
  Jstr(msg);
  J(",\"p70\":[%.2f,%.2f,%.2f,%.2f],\"ss\":[", p70v[0], p70v[1], p70v[2], p70v[3]);
  for (int i = 0; prog.n && i <= stI && i < prog.n; i++) J("%s%lu", i ? "," : "", (unsigned long)stSec[i]);
  J("]}\n");
  batchLine(jb);
  batchIndex(batchId, batchT0, runSeconds(), state, prog.n ? prog.nm : "Bez programu", kwh, msg);
  LittleFS.remove("/b/cur");
  batchId[0] = 0;
}

// partia otwarta przed restartem: zamykamy ją z adnotacją
static void closeStaleBatch() {
  String id = fsRead("/b/cur");
  id.trim();
  if (!idOk(id, 23) || !LittleFS.exists("/b/" + id + ".csv")) { LittleFS.remove("/b/cur"); return; }
  String path = "/b/" + id + ".csv";
  File f = LittleFS.open(path, "r");
  String first = f.readStringUntil('\n');
  size_t sz = f.size();
  uint32_t dur = 0;
  if (sz > 600) f.seek(sz - 600);
  while (f.available()) {   // ostatni wiersz pomiarów
    String l = f.readStringUntil('\n');
    if (l.startsWith("m,")) dur = (uint32_t)l.substring(2).toInt();
  }
  f.close();
  uint32_t t0 = 0;
  int a = first.indexOf("\"t0\":");
  if (a >= 0) t0 = (uint32_t)first.substring(a + 5).toInt();
  String nm = "Partia";
  a = first.indexOf("\"nm\":\"");
  if (a >= 0) { int b = first.indexOf('"', a + 6); if (b > a) nm = first.substring(a + 6, b); }
  const char *m = "Przerwane – restart sterownika (zanik zasilania?)";
  fsWrite(path, String("{\"end\":1,\"st\":\"restart\",\"dur\":") + dur + ",\"kwh\":null,\"msg\":\"" + m + "\",\"p70\":null,\"ss\":[]}\n", "a");
  for (int i = 0; i < 4; i++) usedP[i] = false;
  batchIndex(id.c_str(), t0, dur, "restart", nm.c_str(), NAN, m);
  LittleFS.remove("/b/cur");
  Serial.printf("Archiwum: partia %s zamknięta po restarcie\n", id.c_str());
}

// receptury przykładowe – tylko przy pierwszym uruchomieniu pamięci
static const char REC_EX1[] PROGMEM = R"J({"id":"boczek","nm":"Boczek (przykład)","note":"Przykład – dopasuj temperatury i czasy do swojego przepisu. Boczek po peklowaniu i osuszeniu.","st":[{"nm":"Osuszanie","k":45,"dt":0,"e":0,"v":60,"w":0},{"nm":"Wędzenie","k":60,"dt":0,"e":0,"v":180,"w":0},{"nm":"Pieczenie","k":80,"dt":0,"e":2,"v":68,"w":0}]})J";
static const char REC_EX2[] PROGMEM = R"J({"id":"kielbasa","nm":"Kiełbasa (przykład)","note":"Przykład. Po wędzeniu sterownik czeka na potwierdzenie (np. zamknięcie dopływu dymu), potem piecze do osiągnięcia P70.","st":[{"nm":"Osuszanie","k":45,"dt":0,"e":0,"v":45,"w":0},{"nm":"Wędzenie","k":60,"dt":0,"e":0,"v":120,"w":1},{"nm":"Pieczenie","k":75,"dt":0,"e":3,"v":2,"w":0}]})J";
static const char REC_EX3[] PROGMEM = R"J({"id":"szynka","nm":"Szynka – Delta-T (przykład)","note":"Przykład parzenia metodą Delta-T: komora 20 °C cieplej niż środek szynki (najwyżej 80 °C) – mniejszy ubytek masy.","st":[{"nm":"Osuszanie","k":45,"dt":0,"e":0,"v":60,"w":0},{"nm":"Wędzenie","k":55,"dt":0,"e":0,"v":180,"w":0},{"nm":"Parzenie","k":80,"dt":20,"e":2,"v":68,"w":0}]})J";
static void seedRecipes() {
  if (LittleFS.exists("/r/.seed")) return;
  fsWrite("/r/boczek.json", REC_EX1);
  fsWrite("/r/kielbasa.json", REC_EX2);
  fsWrite("/r/szynka.json", REC_EX3);
  fsWrite("/r/order.txt", "boczek,kielbasa,szynka");
  fsWrite("/r/.seed", "1");
}

static void fsBegin() {
  fsOk = LittleFS.begin(true);
  if (!fsOk) { Serial.println("Pamięć plików niedostępna – receptury i archiwum wyłączone"); return; }
  if (!LittleFS.exists("/b")) LittleFS.mkdir("/b");
  if (!LittleFS.exists("/r")) LittleFS.mkdir("/r");
  closeStaleBatch();
  seedRecipes();
  Serial.printf("Pamięć plików: %u / %u kB\n", (unsigned)(LittleFS.usedBytes() / 1024), (unsigned)(LittleFS.totalBytes() / 1024));
}

static String orderWithout(const String &order, const String &id) {
  String o;
  int a = 0;
  while (a <= (int)order.length()) {
    int b = order.indexOf(',', a);
    if (b < 0) b = order.length();
    String x = order.substring(a, b);
    if (x.length() && x != id) { if (o.length()) o += ","; o += x; }
    a = b + 1;
  }
  return o;
}
static void recTouch(const char *id) {   // ostatnio używana na początek listy
  if (!fsOk || !idOk(id, 12)) return;
  String o = orderWithout(fsRead("/r/order.txt"), id);
  fsWrite("/r/order.txt", String(id) + (o.length() ? "," + o : String()));
}

// GET /api/rec – {"order":"id,id…","list":[receptury]}; POST /api/rec?id=X (JSON w treści); /api/rec?id=X&del=1
static void handleRec() {
  if (!fsOk) { sendResult(false, "Pamięć plików niedostępna"); return; }
  String id = server.arg("id");
  if (server.hasArg("del")) {
    if (!pinOk()) return;
    if (!idOk(id, 12)) { sendResult(false, "Błędna receptura"); return; }
    LittleFS.remove("/r/" + id + ".json");
    fsWrite("/r/order.txt", orderWithout(fsRead("/r/order.txt"), id));
    sendResult(true, "Receptura usunięta");
    return;
  }
  if (server.method() == HTTP_POST) {
    if (!pinOk()) return;
    String body = server.arg("plain");
    if (!idOk(id, 12) || body.length() < 10 || body.length() > 3000 || body[0] != '{') { sendResult(false, "Błędna receptura"); return; }
    String path = "/r/" + id + ".json";
    if (!LittleFS.exists(path)) {
      int n = 0;
      File d = LittleFS.open("/r");
      for (File f = d.openNextFile(); f; f = d.openNextFile()) if (String(f.name()).endsWith(".json")) n++;
      if (n >= 40) { sendResult(false, "Za dużo receptur (najwyżej 40)"); return; }
      String o = fsRead("/r/order.txt");
      fsWrite("/r/order.txt", o.length() ? o + "," + id : id);
    }
    fsWrite(path, body);
    sendResult(true, "Receptura zapisana");
    return;
  }
  cors();
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json; charset=utf-8", "");
  String o = fsRead("/r/order.txt");
  o.replace("\"", "");
  server.sendContent("{\"order\":\"" + o + "\",\"list\":[");
  bool first = true;
  File d = LittleFS.open("/r");
  for (File f = d.openNextFile(); f; f = d.openNextFile()) {
    String nm = f.name();
    if (!nm.endsWith(".json")) continue;
    String body = f.readString();
    f.close();
    if (!body.startsWith("{")) continue;
    if (!first) server.sendContent(",");
    server.sendContent(body);
    first = false;
  }
  server.sendContent("]}");
  server.sendContent("");
}

// GET /api/batches – spis partii (CSV), pierwszy wiersz: #fs;zajęte;całość;otwarta partia
static void handleBatches() {
  cors();
  if (!fsOk) { server.send(200, "text/plain; charset=utf-8", "#fs;0;0;\n"); return; }
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/plain; charset=utf-8", "");
  server.sendContent(String("#fs;") + (unsigned long)LittleFS.usedBytes() + ";" + (unsigned long)LittleFS.totalBytes() + ";" + batchId + "\n");
  File f = LittleFS.open("/b/idx.csv", "r");
  if (f) {
    char buf[512];
    while (f.available()) { size_t n = f.readBytes(buf, sizeof(buf)); server.sendContent(buf, n); }
    f.close();
  }
  server.sendContent("");
}

// GET /api/batch?id=X – przebieg partii; &note=1 – notatka (GET czyta, POST zapisuje); &del=1 – usuń
static void handleBatch() {
  String id = server.arg("id");
  if (!fsOk || !idOk(id, 23)) { sendResult(false, "Nie ma takiej partii"); return; }
  if (server.hasArg("del")) {
    if (!pinOk()) return;
    if (id == batchId) { sendResult(false, "Tej partii nie można usunąć – wędzenie trwa"); return; }
    batchRemove(id);
    String idx = fsRead("/b/idx.csv"), out;
    int a = 0;
    while (a < (int)idx.length()) {
      int b = idx.indexOf('\n', a);
      if (b < 0) b = idx.length();
      String line = idx.substring(a, b);
      if (line.length() && !line.startsWith(id + ";")) out += line + "\n";
      a = b + 1;
    }
    fsWrite("/b/idx.csv", out);
    sendResult(true, "Partia usunięta");
    return;
  }
  if (server.hasArg("note")) {
    String path = "/b/" + id + ".n";
    if (server.method() == HTTP_POST) {
      if (!pinOk()) return;
      String body = server.arg("plain");
      if (body.length() > 2000 || !body.startsWith("{")) { sendResult(false, "Notatka za długa"); return; }
      fsWrite(path, body);
      sendResult(true, "Zapisano");
      return;
    }
    cors();
    String n = fsRead(path);
    server.send(200, "application/json; charset=utf-8", n.length() ? n : String("{}"));
    return;
  }
  File f = LittleFS.open("/b/" + id + ".csv", "r");
  if (!f) { sendResult(false, "Nie ma takiej partii"); return; }
  cors();
  server.streamFile(f, "text/plain; charset=utf-8");
  f.close();
}

// ================== HTTP: STRONY ==================
static const char PAGE_HOME[] PROGMEM = R"HTML(<!doctype html><html lang="pl"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Wędzarnia</title>
<style>body{font:16px system-ui,sans-serif;margin:0;padding:16px;background:#0d121b;color:#e7ebf2}
h1{font-size:20px;margin:0 0 12px}.g{display:grid;grid-template-columns:repeat(auto-fill,minmax(140px,1fr));gap:10px}
.c{background:#151c29;border:1px solid #253044;border-radius:10px;padding:12px}.t{font-size:32px;font-weight:700}
.m{color:#93a0b6;font-size:13px}a{color:#f0a53a}</style></head><body>
<h1>Wędzarnia ESP32</h1><div id="s" class="m">Łączenie…</div><div class="g" id="g"></div>
<p class="m">Pełne sterowanie: aplikacja „Wędzarnia”. <a href="/api/batches">Archiwum (CSV)</a> · <a href="/wifi">Ustawienia WiFi</a> · <a href="/update">Aktualizacja programu</a> · <a href="/api/state">JSON</a></p>
<script>
const N=['S1','S2','S3','S4'];
function f(t){return t==null?'—':t.toFixed(1)+' °C'}
async function u(){try{const d=await(await fetch('/api/state')).json();
const st={idle:'Czeka',run:'Wędzenie trwa',done:'Zakończone',fault:'Awaria'}[d.st];
document.getElementById('s').textContent=st+(d.msg?' – '+d.msg:'')+' · grzałka '+(d.st=='run'&&d.mode?d.out+'%':(d.heat?'WŁ':'WYŁ'))+(d.tune?' · strojenie PID '+d.tune.n+'/'+d.tune.need:'')+(d.prog?' · '+d.prog.nm+': etap '+(d.prog.i+1)+'/'+d.prog.n+' '+d.prog.st[d.prog.i].nm:'')+(d.bat?' · akumulator '+d.bat.pct+'% ('+d.bat.v.toFixed(2)+' V)':'');
let h='<div class="c"><div class="m">Komora (zadana '+d.k.set+' °C)</div><div class="t">'+f(d.k.t)+'</div></div>';
d.p.forEach((p,i)=>{h+='<div class="c"><div class="m">'+N[i]+' (cel '+(p.tg>0?p.tg+' °C':'—')+')</div><div class="t">'+f(p.t)+'</div></div>'});
document.getElementById('g').innerHTML=h;}catch(e){document.getElementById('s').textContent='Brak połączenia'}}
u();setInterval(u,2000);
</script></body></html>)HTML";

static void handleHome() {
  server.send(200, "text/html; charset=utf-8", PAGE_HOME);
}

static String htmlEsc(const String &s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '<') o += "&lt;"; else if (c == '>') o += "&gt;"; else if (c == '&') o += "&amp;";
    else if (c == '"') o += "&quot;"; else o += c;
  }
  return o;
}

static void handleWifiPage() {
  String h = F("<!doctype html><html lang='pl'><head><meta charset='utf-8'>"
               "<meta name='viewport' content='width=device-width,initial-scale=1'><title>WiFi – Wędzarnia</title>"
               "<style>body{font:16px system-ui,sans-serif;margin:0;padding:16px;background:#0d121b;color:#e7ebf2}"
               "input,select,button{font:inherit;width:100%;padding:10px;margin:6px 0 14px;border-radius:8px;border:1px solid #253044;background:#151c29;color:#e7ebf2;box-sizing:border-box}"
               "button{background:#f0a53a;color:#131926;border:0;font-weight:600}.m{color:#93a0b6;font-size:13px}</style></head><body>"
               "<h1 style='font-size:20px'>WiFi wędzarni</h1>");
  if (st == ST_RUN) {
    h += F("<p>Zmiana WiFi jest zablokowana w trakcie wędzenia (wymaga restartu ESP32).</p></body></html>");
    server.send(200, "text/html; charset=utf-8", h);
    return;
  }
  h += "<p class='m'>Obecnie: ";
  h += staOk ? ("połączono z „" + htmlEsc(wifiSsid) + "”, IP " + WiFi.localIP().toString()) : String("brak połączenia z domowym WiFi");
  h += F("</p><form method='post' action='/wifi'><label>Sieć</label><select name='s' onchange=\"document.getElementById('o').value=this.value\">");
  feedLoopWDT();
  int n = WiFi.scanNetworks(false, false, false, 150);
  feedLoopWDT();
  for (int i = 0; i < n && i < 20; i++) {
    String s = htmlEsc(WiFi.SSID(i));
    h += "<option value=\"" + s + "\">" + s + " (" + String(WiFi.RSSI(i)) + " dBm)</option>";
  }
  WiFi.scanDelete();
  h += F("</select><label>…albo wpisz nazwę</label><input id='o' name='ssid' value='");
  h += htmlEsc(n > 0 ? WiFi.SSID(0) : wifiSsid);
  h += F("'><label>Hasło</label><input name='pass' type='password'>");
  if (pin.length()) h += F("<label>PIN sterownika</label><input name='pin' type='password' inputmode='numeric'>");
  h += F(""
         "<button>Zapisz i uruchom ponownie</button></form>"
         "<p class='m'>Po restarcie ESP32 połączy się z wybraną siecią. Jeśli się nie uda, znów pojawi się sieć "
         "„Wedzarnia-ESP32” (hasło: wedzarnia), a ta strona będzie pod adresem 192.168.4.1/wifi.</p></body></html>");
  server.send(200, "text/html; charset=utf-8", h);
}

static void handleWifiSave() {
  if (pinCheck()) { server.send(403, "text/plain; charset=utf-8", "Błędny PIN"); return; }
  if (st == ST_RUN) { server.send(409, "text/plain; charset=utf-8", "W trakcie wędzenia nie można zmienić WiFi"); return; }
  String s = server.arg("ssid");
  if (s.length() == 0) s = server.arg("s");
  s.trim();
  if (s.length() == 0) { server.send(400, "text/plain; charset=utf-8", "Podaj nazwę sieci"); return; }
  prefs.begin("wifi", false);
  prefs.putString("ssid", s);
  prefs.putString("pass", server.arg("pass"));
  prefs.end();
  server.send(200, "text/html; charset=utf-8",
              "<meta charset='utf-8'><body style='font:16px sans-serif;background:#0d121b;color:#e7ebf2;padding:16px'>"
              "Zapisano. ESP32 uruchamia się ponownie i łączy z „" + htmlEsc(s) + "”…</body>");
  delay(800);
  ESP.restart();
}

static void handleNotFound() {
  if (server.method() == HTTP_OPTIONS) { cors(); server.send(204); return; }
  cors();
  server.send(404, "text/plain; charset=utf-8", "Nie ma takiej strony");
}

// ================== WIFI ==================
static void startAP() {
  if (apOn) return;
  WiFi.mode(wifiSsid.length() ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  apOn = true;
  Serial.printf("Sieć konfiguracyjna „%s” (hasło %s), adres %s\n", AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
}

static void stopAP() {
  if (!apOn) return;
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  apOn = false;
  Serial.println("Sieć konfiguracyjna wyłączona (jest połączenie z domowym WiFi)");
}

static void wifiBegin() {
  prefs.begin("wifi", true);
  wifiSsid = prefs.getString("ssid", "");
  wifiPass = prefs.getString("pass", "");
  prefs.end();
  WiFi.persistent(false);
  WiFi.setHostname(HOSTNAME);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  staLostMs = millis();
  if (wifiSsid.length()) {
    Serial.printf("Łączę z WiFi „%s”…\n", wifiSsid.c_str());
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  } else {
    startAP();
  }
}

static void wifiLoop() {
  bool c = wifiSsid.length() && WiFi.status() == WL_CONNECTED;
  if (c && !staOk) {
    staOk = true;
    Serial.printf("WiFi OK, IP %s, http://%s.local\n", WiFi.localIP().toString().c_str(), HOSTNAME);
    MDNS.end();
    if (MDNS.begin(HOSTNAME)) {
      MDNS.addService("http", "tcp", 80);
      MDNS.addServiceTxt("http", "tcp", "app", "wedzarnia");
    }
    apOffAtMs = millis() + 60000UL;
    configTime(0, 0, "pool.ntp.org", "time.google.com");
  } else if (!c && staOk) {
    staOk = false;
    staLostMs = millis();
    Serial.println("Utracono WiFi – sterowanie działa dalej, ponawiam połączenie");
  }
  if (staOk && apOn && (int32_t)(millis() - apOffAtMs) > 0 && WiFi.softAPgetStationNum() == 0) stopAP();
  if (!staOk && !apOn && millis() - staLostMs > 30000UL) startAP();   // własna sieć jako zapas
}

// ================== SETUP / LOOP ==================
void setup() {
  pinMode(PIN_HEATER, OUTPUT);
  digitalWrite(PIN_HEATER, LOW);   // grzałka wyłączona od pierwszej chwili
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_WLED, OUTPUT);
  digitalWrite(PIN_WLED, LOW);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Wędzarnia ESP32 ===");

  loadCfg();
  fsBegin();
  for (int i = 0; i < 6; i++) { readProbes(); delay(20); }
  readBattery();
  histClear();
  lastHistMs = millis();
  histPush();
  snprintf(evTxt, sizeof(evTxt), "Sterownik uruchomiony");
  Serial.println("Program " FW_VERSION);
  otaCheckBoot();

  wifiBegin();

  server.on("/", HTTP_GET, handleHome);
  server.on("/api/state", HTTP_ANY, handleState);
  server.on("/api/history", HTTP_ANY, handleHistory);
  server.on("/api/cmd", HTTP_ANY, handleCmd);
  server.on("/api/set", HTTP_ANY, handleSet);
  server.on("/api/cal", HTTP_ANY, handleCal);
  server.on("/api/rec", HTTP_ANY, handleRec);
  server.on("/api/batches", HTTP_ANY, handleBatches);
  server.on("/api/batch", HTTP_ANY, handleBatch);
  server.on("/wifi", HTTP_GET, handleWifiPage);
  server.on("/wifi", HTTP_POST, handleWifiSave);
  server.on("/update", HTTP_GET, handleUpdatePage);
  server.on("/api/ota", HTTP_OPTIONS, handleOtaOptions);
  server.on("/api/ota", HTTP_POST, otaDone, otaUpload);
  server.onNotFound(handleNotFound);
  server.begin();

  enableLoopWDT();   // zawieszony program = restart ESP32 (a po restarcie grzałka jest wyłączona)
}

void loop() {
  static uint32_t tRead = 0, tCtl = 0, tLog = 0, bootDown = 0;
  uint32_t now = millis();

  server.handleClient();

  if (now - tRead >= 500) { tRead = now; readProbes(); }
  if (now - tCtl >= 1000) { tCtl = now; control1s(); readBattery(); wifiLoop(); otaLoop(); }
  heaterTick();

  // dioda: grzałka ON = świeci, brak WiFi = miga
  if (heater) digitalWrite(PIN_LED, HIGH);
  else if (!staOk) digitalWrite(PIN_LED, ((now / (apOn ? 150 : 500)) & 1) ? HIGH : LOW);
  else digitalWrite(PIN_LED, LOW);
  // dioda WiFi na obudowie
  digitalWrite(PIN_WLED, staOk ? HIGH : (((now / (apOn ? 150 : 500)) & 1) ? HIGH : LOW));

  // BOOT przytrzymany 5 s (poza wędzeniem) = kasowanie WiFi i sieć konfiguracyjna
  if (digitalRead(PIN_BOOT) == LOW) {
    if (!bootDown) bootDown = now;
    if (now - bootDown > 5000 && st != ST_RUN) {
      prefs.begin("wifi", false);
      prefs.clear();
      prefs.end();
      prefs.begin("sec", false);   // PIN też – fizyczny dostęp do sterownika = właściciel
      prefs.clear();
      prefs.end();
      Serial.println("WiFi i PIN skasowane – restart do trybu konfiguracji");
      delay(300);
      ESP.restart();
    }
  } else {
    bootDown = 0;
  }

  if (now - tLog >= 5000) {
    tLog = now;
    Serial.printf("[%s] K=%.1f (zad. %.0f) S1=%.1f S2=%.1f S3=%.1f S4=%.1f grzałka=%s",
                  STATE_NAME[st], pr[KI].t, kTarget(), pr[0].t, pr[1].t, pr[2].t, pr[3].t, heater ? "WŁ" : "WYŁ");
    if (isnan(batV)) Serial.println();
    else Serial.printf(" akumulator=%.2f V (%u%%)\n", batV, batPct);
  }
}
