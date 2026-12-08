/*
 * ======================================================================
 *  SMART AIR QUALITY MONITORING SYSTEM  (ESP32 + PMS5003 + 16x2 I2C LCD
 *  + Telegram bot)
 * ======================================================================
 *  System ID of this unit : AQ001
 *
 *  Libraries (Arduino Library Manager):
 *    - UniversalTelegramBot 1.3.0 (Brian Lough)
 *    - ArduinoJson 6.x   (NOT v7, UniversalTelegramBot 1.3.0 needs v6)
 *    - LiquidCrystal_I2C (Frank de Brabander)
 *    - WiFi, WiFiClientSecure, Wire, Preferences: included in ESP32 core
 *
 *  Wiring (unchanged):
 *    PMS5003 TX  -> ESP32 GPIO16 (RX2)      PMS5003 VCC -> 5V
 *    PMS5003 RX  -> ESP32 GPIO17 (TX2)      PMS5003 GND -> GND
 *    LCD SDA     -> GPIO21                  LCD SCL     -> GPIO22
 *
 *  AQI (PM-only)  =  PM-based indicative index
 *  -------------------------
 *  PM2.5 and PM10 sub-indices are calculated with the CPCB National AQI
 *  breakpoints and the linear interpolation formula
 *      Ip = [(Ihigh - Ilow) / (BPhigh - BPlow)] * (Cp - BPlow) + Ilow
 *  The higher of the two sub-indices is reported as "AQI (PM-only)".
 *  This is NOT the official overall CPCB AQI: the official AQI
 *  needs at least three pollutants (including PM2.5 or PM10), prescribed
 *  averaging periods and data sufficiency. This device only measures PM.
 *
 *  DATA LAYERS (bounded memory, no raw reading storage)
 *  ----------------------------------------------------
 *   1. Latest valid frame        : PM1.0 / PM2.5 / PM10 and its timestamp
 *   2. Rolling "current" average : last ~5 min, in 30-second buckets
 *   3. 30-second blocks          : used for sudden-pollution alert filtering
 *   4. Reporting period stats    : running sum, count, min, max since the
 *                                  last scheduled report (4 h by default)
 *   5. Previous scheduled report : snapshot kept for comparison/retry
 * ======================================================================
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <time.h>
#include <stdarg.h>
#include <ctype.h>
#include <string.h>

// ======================================================================
//  USER CONFIGURATION  (edit this section)
// ======================================================================

const char* WIFI_SSID     = "WIFI_NAME";
const char* WIFI_PASSWORD = "wIFI_PASSWORD";
#define BOT_TOKEN           "TELEGRAM_BOT_TOKEN"

// 1 = validate api.telegram.org's certificate (recommended for production).
// 0 = skip validation (setInsecure): only for quick testing.
#define USE_CERT_VALIDATION 1

// Time zone for timestamps (India: +5:30)
const long  GMT_OFFSET_SEC = 19800;
const char* TZ_LABEL       = "IST";

// ---- Scheduled complete report ----------------------------------------
// Every subscribed chat gets a complete report at this interval.
const unsigned long REPORT_INTERVAL_MS = 14400000UL;     // 4 hours

// ---- Sudden pollution alerts ------------------------------------------
// An alert level is active while the AQI (PM-only) is ABOVE
// the matching threshold:  Poor > 200,  Very Poor > 300,  Severe > 400
const int ALERT_THRESHOLDS[3]   = {200, 300, 400};
const int ALERT_CONFIRM_BLOCKS  = 2;    // consecutive 30 s blocks needed to raise/escalate
const int IMPROVE_CONFIRM_BLOCKS = 6;   // consecutive 30 s blocks needed to report improvement
const int IMPROVE_MARGIN        = 10;   // AQI (PM-only) must fall this far below a threshold

// ---- Averaging ---------------------------------------------------------
const unsigned long BLOCK_MS    = 30000;   // bucket / alert block length
#define AVG_WINDOW_BLOCKS       10         // "current" average = 10 x 30 s = 5 min
const unsigned long WARMUP_MS   = 30000;   // PMS5003 stabilisation time
const int      MIN_BLOCK_SAMPLES  = 5;     // min valid frames for a usable block
const uint32_t MIN_CUR_SAMPLES    = 10;    // min frames for a usable current average

// ---- Sensor health -----------------------------------------------------
const unsigned long SENSOR_TIMEOUT_MS = 10000;  // no valid frame -> sensor error
const unsigned long STARTUP_GRACE_MS  = 20000;  // time allowed for the first frame

// ---- Network timing ----------------------------------------------------
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 20000;
const unsigned long WIFI_RETRY_MS           = 15000;
const unsigned long TELEGRAM_POLL_MS        = 3000;
const unsigned long SEND_GAP_MS             = 400;      // min gap between sends
const int           MAX_SEND_ATTEMPTS       = 3;        // normal replies
const int           MAX_IMPORTANT_ATTEMPTS  = 12;       // alerts, reports, sensor notices
const unsigned long STALE_REPLY_MS          = 600000UL; // drop old unsent replies
const unsigned long DELAY_NOTE_MS           = 90000UL;  // add "delivered late" note after this

// ---- Capacity ----------------------------------------------------------
#define MAX_SUBSCRIBERS 20     // chats that can be linked at once
#define OUTBOX_SIZE     64     // queued outgoing messages

// ======================================================================
//  HARDWARE CONSTANTS (unchanged)
// ======================================================================

#define PMS_RX_PIN   16        // ESP32 RX2  <- PMS5003 TX
#define PMS_TX_PIN   17        // ESP32 TX2  -> PMS5003 RX
#define I2C_SDA      21
#define I2C_SCL      22
#define LCD_ADDR     0x27
const unsigned long LCD_INTERVAL_MS = 2500;

// ======================================================================
//  TYPES  (all types are declared before any function)
// ======================================================================

#define CHAT_ID_LEN   24
#define NUM_BUCKETS   (AVG_WINDOW_BLOCKS + 1)   // closed blocks + the active one
#define HIST_LEN      24                        // recent "current index" values (12 min)
#define TREND_MIN_ENTRIES 12                    // need ~6 min of history for a trend
#define MSG_BUF_SIZE  3800                      // Telegram limit is 4096 characters

struct SystemDef {
  const char* id;              // SECRET key users must type. Never sent in any message.
  const char* name;            // public label shown in messages (safe to display)
  bool        local;           // true = measured by THIS ESP32
};
const SystemDef SYSTEM_DEFS[] = {
  { "AQ001", "AQ001", true }
  // { "AQ002", "AQ002", false },       // example: a second unit (needs its own data source)
};
const int NUM_SYSTEMS = sizeof(SYSTEM_DEFS) / sizeof(SYSTEM_DEFS[0]);

enum SensorStateEnum : uint8_t { SENSOR_STARTING = 0, SENSOR_OK, SENSOR_ERROR };

struct Bucket {                // one 30-second block of valid frames
  uint32_t s1, s25, s10;
  uint16_t n;
};

struct PeriodStats {           // statistics since the last scheduled report
  uint32_t n;
  uint32_t sum1, sum25, sum10;
  uint16_t min1, max1, min25, max25, min10, max10;
  unsigned long startMs;
};

struct CurStats {              // rolling current average
  uint32_t n;
  float a1, a25, a10;
  int sub25, sub10, index;
};

// A complete analysis at one moment. Used for the initial report, /status
// (fresh each time) and for the scheduled report (kept as "previous report").
struct Snapshot {
  bool     built;
  uint8_t  sensorState;
  unsigned long atMs;
  time_t   atEpoch;

  bool     haveLatest;       // latest valid frame
  uint16_t l1, l25, l10;
  unsigned long latestAgeS;
  time_t   latestEpoch;

  bool     haveCur;          // rolling current average (~5 min)
  uint32_t cN;
  float    c1, c25, c10;
  int      cSub25, cSub10, cIndex;
  bool     trendKnown;
  int      trend;            // -1 decreasing, 0 stable, +1 increasing

  bool     havePeriod;       // reporting-period statistics
  uint32_t pN;
  float    p1, p25, p10;
  uint16_t min1, max1, min25, max25, min10, max10;
  int      pSub25, pSub10, pIndex;
  unsigned long pDurationS;
  time_t   pStartEpoch;

  bool     havePrev;         // previous scheduled report
  int      prevIndex;
  time_t   prevEpoch;
};

struct SystemState {
  uint8_t       sensorState;
  bool          everValid;
  unsigned long lastValidMs;
  time_t        lastValidEpoch;
  unsigned long warmupUntil;
  unsigned long blockStart;

  // latest valid frame: atmospheric (reporting) and CF=1 (Serial only)
  uint16_t pm1, pm25, pm10;
  uint16_t cf1_pm1, cf1_pm25, cf1_pm10;

  // rolling buckets
  Bucket  bk[NUM_BUCKETS];
  uint8_t bkHead;

  // history of the "current index" for the trend
  int     hist[HIST_LEN];
  uint8_t histIndex, histCount;

  // sudden-alert state
  uint8_t confirmedLevel;    // 0 normal, 1 Poor, 2 Very Poor, 3 Severe
  uint8_t pendingLevel;
  int8_t  pendingDir;
  uint8_t pendingCount;

  // reporting period + schedule
  PeriodStats   per;
  Snapshot      lastReport;
  bool          haveLastReport;
  unsigned long nextReportAt;
};

struct Subscriber {
  char    chat[CHAT_ID_LEN];   // Telegram chat ID as text ("" = free slot)
  uint8_t sysIdx;              // selected system (index in SYSTEM_DEFS)
  uint8_t pending;             // 1 = send first full report when data is ready
};

#define STORE_MAGIC 0xA0510001UL
struct SubStore {
  uint32_t   magic;
  Subscriber subs[MAX_SUBSCRIBERS];
};

enum JobKind : uint8_t {
  JOB_WELCOME = 0,
  JOB_ASK_ID,
  JOB_INVALID_ID,
  JOB_NEED_ID,
  JOB_HELP,
  JOB_STOPPED,
  JOB_CAPACITY,
  JOB_WARMING_UP,
  JOB_FULL_REPORT,        // initial report after a valid System ID
  JOB_STATUS,             // /status: fresh analysis
  JOB_SCHEDULED_REPORT,   // complete report every REPORT_INTERVAL_MS
  JOB_ALERT,              // sudden pollution alert
  JOB_IMPROVED,           // improvement notification
  JOB_SENSOR_OFFLINE,
  JOB_SENSOR_RESTORED
};

struct AlertInfo {            // data captured when an event is detected
  unsigned long createdMs;
  time_t   createdEpoch;
  int16_t  idx, sub25, sub10;
  uint16_t pm25x10, pm10x10;
  uint8_t  level, prevLevel;
};

struct Job {
  char      chat[CHAT_ID_LEN];
  uint8_t   kind;
  uint8_t   sysIdx;
  uint8_t   attempts;
  uint8_t   aux;              // previous System ID index + 1 (when a chat switched ID)
  AlertInfo ai;
};

struct Breakpoint {
  float lo, hi;
  int   iLo, iHi;
};

// ======================================================================
//  GLOBALS
// ======================================================================

WiFiClientSecure   secureClient;
UniversalTelegramBot bot(BOT_TOKEN, secureClient);
Preferences        prefs;
LiquidCrystal_I2C  lcd(LCD_ADDR, 16, 2);

SystemState systems[NUM_SYSTEMS];
Subscriber  subs[MAX_SUBSCRIBERS];

Job outbox[OUTBOX_SIZE];
int outHead = 0, outCount = 0;
unsigned long nextSendAt = 0;

char msgBuf[MSG_BUF_SIZE];

int  localIdx = 0;                 // index of the system measured by this ESP32
bool lcdFound = false;
bool wifiWasConnected = false;
bool ntpStarted = false;
bool timeLogged = false;
bool tgConnected = false;
int  tgFailStreak = 0;
bool tlsHintShown = false;

uint32_t pmsBytes = 0, pmsBadFrames = 0, pmsGoodFrames = 0;
unsigned long bootMs = 0;

// ---- CPCB National AQI breakpoints (concentration in ug/m3) -------------
// Concentrations are rounded to whole ug/m3 (CPCB convention), so each band
// starts at the integer after the previous band's upper limit.
// The CPCB top band ("Above 250" / "Above 430") has no upper limit; for the
// interpolation it is capped at 380 / 510 ug/m3 (common convention), and any
// higher concentration is reported as index 500.
const Breakpoint PM25_BP[6] = {
  {0,   30,  0,   50},
  {31,  60,  51,  100},
  {61,  90,  101, 200},
  {91,  120, 201, 300},
  {121, 250, 301, 400},
  {251, 380, 401, 500}
};
const Breakpoint PM10_BP[6] = {
  {0,   50,  0,   50},
  {51,  100, 51,  100},
  {101, 250, 101, 200},
  {251, 350, 201, 300},
  {351, 430, 301, 400},
  {431, 510, 401, 500}
};

const char* const CAT_NAME[6]  = {"Good", "Satisfactory", "Moderate", "Poor", "Very Poor", "Severe"};
const char* const CAT_EMOJI[6] = {"🟢", "🟡", "🟠", "🔴", "🟣", "🟤"};
const char* const LEVEL_NAME[4] = {"Normal", "Poor", "Very Poor", "Severe"};

const char* const HEALTH_TEXT[6] = {
  "Little or no health effect is expected for most people.",
  "People who are unusually sensitive may notice minor breathing discomfort.",
  "People with lung conditions such as asthma, people with heart conditions, children and older adults may experience breathing discomfort.",
  "Many people may feel breathing discomfort or irritation, particularly after prolonged exposure. People with heart or lung conditions are at higher risk.",
  "Prolonged exposure may affect breathing for most people, and effects may be stronger in those with heart or lung disease.",
  "Exposure at this level may affect healthy people and can seriously affect those with existing heart or lung conditions."
};

// ======================================================================
//  SMALL HELPERS
// ======================================================================

static inline bool due(unsigned long t) { return (long)(millis() - t) >= 0; }

bool timeValid() { return time(nullptr) > 1700000000L; }

// Append formatted text to the shared message buffer (no heap use)
void addf(const char* fmt, ...) {
  size_t len = strlen(msgBuf);
  if (len >= MSG_BUF_SIZE - 1) return;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(msgBuf + len, MSG_BUF_SIZE - len, fmt, ap);
  va_end(ap);
}

void addTime(time_t t) {
  struct tm ti;
  localtime_r(&t, &ti);
  char b[32];
  strftime(b, sizeof(b), "%d %b %Y, %H:%M:%S", &ti);
  addf("%s %s", b, TZ_LABEL);
}

void addAge(unsigned long sec) {
  if (sec < 60)        addf("%lu s", sec);
  else if (sec < 3600) addf("%lu min %lu s", sec / 60, sec % 60);
  else                 addf("%lu h %lu min", sec / 3600, (sec % 3600) / 60);
}

void addInterval(unsigned long ms) {
  unsigned long m = ms / 60000UL;
  if (m >= 60 && m % 60 == 0) addf("%lu hour%s", m / 60, (m / 60 == 1) ? "" : "s");
  else                        addf("%lu min", m);
}

bool isImportant(uint8_t kind) {
  return kind == JOB_ALERT || kind == JOB_IMPROVED || kind == JOB_SCHEDULED_REPORT ||
         kind == JOB_SENSOR_OFFLINE || kind == JOB_SENSOR_RESTORED;
}

// ======================================================================
//  CPCB SUB-INDICES AND INDICATIVE INDEX
// ======================================================================

// Ip = [(Ihigh - Ilow) / (BPhigh - BPlow)] * (Cp - BPlow) + Ilow
int subIndex(float conc, const Breakpoint* t) {
  if (conc < 0) conc = 0;
  float cp = roundf(conc);                       // whole ug/m3
  for (int i = 0; i < 6; i++) {
    if (cp <= t[i].hi) {
      float ip = ((float)(t[i].iHi - t[i].iLo) / (t[i].hi - t[i].lo)) * (cp - t[i].lo) + t[i].iLo;
      return (int)roundf(ip);
    }
  }
  return 500;
}

int categoryOf(int index) {
  if (index <= 50)  return 0;
  if (index <= 100) return 1;
  if (index <= 200) return 2;
  if (index <= 300) return 3;
  if (index <= 400) return 4;
  return 5;
}

// 0 normal, 1 Poor (>200), 2 Very Poor (>300), 3 Severe (>400)
int levelFor(int index) {
  int l = 0;
  for (int i = 0; i < 3; i++) if (index > ALERT_THRESHOLDS[i]) l = i + 1;
  return l;
}

// Rolling "current" average over all valid frames in the bucket ring
bool computeCurrent(const SystemState& s, CurStats& c) {
  uint32_t n = 0, t1 = 0, t25 = 0, t10 = 0;
  for (int i = 0; i < NUM_BUCKETS; i++) {
    n   += s.bk[i].n;
    t1  += s.bk[i].s1;
    t25 += s.bk[i].s25;
    t10 += s.bk[i].s10;
  }
  c.n = n;
  if (n < MIN_CUR_SAMPLES) return false;
  c.a1  = (float)t1  / n;
  c.a25 = (float)t25 / n;
  c.a10 = (float)t10 / n;
  c.sub25 = subIndex(c.a25, PM25_BP);
  c.sub10 = subIndex(c.a10, PM10_BP);
  c.index = (c.sub25 >= c.sub10) ? c.sub25 : c.sub10;
  return true;
}

bool dataReady(const SystemState& s) {
  CurStats c;
  return s.sensorState == SENSOR_OK && computeCurrent(s, c);
}

// +1 increasing, -1 decreasing, 0 stable. known=false if not enough history.
int trendOf(const SystemState& s, int curIndex, bool& known) {
  known = false;
  if (s.histCount < TREND_MIN_ENTRIES) return 0;
  known = true;
  int oldest = s.hist[(s.histIndex + HIST_LEN - s.histCount) % HIST_LEN];
  int delta  = curIndex - oldest;
  int thr    = oldest / 10;
  if (thr < 10) thr = 10;
  if (delta <= -thr) return -1;
  if (delta >=  thr) return  1;
  return 0;
}

// Build a fresh analysis of system idx at this moment. Does NOT modify any
// statistics, so /status can call it as often as needed.
void makeSnapshot(int idx, Snapshot& sn) {
  const SystemState& s = systems[idx];
  memset(&sn, 0, sizeof(sn));
  sn.built = true;
  sn.sensorState = s.sensorState;
  sn.atMs = millis();
  sn.atEpoch = timeValid() ? time(nullptr) : 0;

  if (s.everValid) {
    sn.haveLatest = true;
    sn.l1 = s.pm1; sn.l25 = s.pm25; sn.l10 = s.pm10;
    sn.latestAgeS = (millis() - s.lastValidMs) / 1000UL;
    sn.latestEpoch = s.lastValidEpoch;
  }

  CurStats cs;
  if (s.sensorState == SENSOR_OK && computeCurrent(s, cs)) {
    sn.haveCur = true;
    sn.cN = cs.n;
    sn.c1 = cs.a1; sn.c25 = cs.a25; sn.c10 = cs.a10;
    sn.cSub25 = cs.sub25; sn.cSub10 = cs.sub10; sn.cIndex = cs.index;
    sn.trend = trendOf(s, cs.index, sn.trendKnown);
  }

  const PeriodStats& p = s.per;
  sn.pDurationS = (millis() - p.startMs) / 1000UL;
  if (sn.atEpoch > 0) sn.pStartEpoch = sn.atEpoch - (time_t)sn.pDurationS;
  if (p.n > 0) {
    sn.havePeriod = true;
    sn.pN = p.n;
    sn.p1  = (float)p.sum1  / p.n;
    sn.p25 = (float)p.sum25 / p.n;
    sn.p10 = (float)p.sum10 / p.n;
    sn.min1 = p.min1; sn.max1 = p.max1;
    sn.min25 = p.min25; sn.max25 = p.max25;
    sn.min10 = p.min10; sn.max10 = p.max10;
    sn.pSub25 = subIndex(sn.p25, PM25_BP);
    sn.pSub10 = subIndex(sn.p10, PM10_BP);
    sn.pIndex = (sn.pSub25 >= sn.pSub10) ? sn.pSub25 : sn.pSub10;
  }

  if (s.haveLastReport && s.lastReport.havePeriod) {
    sn.havePrev = true;
    sn.prevIndex = s.lastReport.pIndex;
    sn.prevEpoch = s.lastReport.atEpoch;
  }
}

// ======================================================================
//  SUBSCRIBERS + PERSISTENCE (NVS flash)
// ======================================================================

int findSub(const char* chat) {
  for (int i = 0; i < MAX_SUBSCRIBERS; i++) {
    if (subs[i].chat[0] && strcmp(subs[i].chat, chat) == 0) return i;
  }
  return -1;
}

int freeSlot() {
  for (int i = 0; i < MAX_SUBSCRIBERS; i++) {
    if (subs[i].chat[0] == 0) return i;
  }
  return -1;
}

int countSubscribers() {
  int n = 0;
  for (int i = 0; i < MAX_SUBSCRIBERS; i++) if (subs[i].chat[0]) n++;
  return n;
}

void saveSubscribers() {
  SubStore st;
  st.magic = STORE_MAGIC;
  memcpy(st.subs, subs, sizeof(subs));
  size_t n = prefs.putBytes("subs", &st, sizeof(st));
  if (n != sizeof(st)) Serial.println("[NVS] ERROR: could not save subscribers");
  else Serial.println("[NVS] Subscribers saved");
}

void loadSubscribers() {
  memset(subs, 0, sizeof(subs));
  if (prefs.getBytesLength("subs") != sizeof(SubStore)) {
    Serial.println("[NVS] No saved subscribers");
    return;
  }
  SubStore st;
  prefs.getBytes("subs", &st, sizeof(st));
  if (st.magic != STORE_MAGIC) {
    Serial.println("[NVS] Saved data has wrong format, ignoring");
    return;
  }
  int n = 0;
  for (int i = 0; i < MAX_SUBSCRIBERS; i++) {
    subs[i] = st.subs[i];
    subs[i].chat[CHAT_ID_LEN - 1] = 0;
    subs[i].pending = 0;
    if (subs[i].chat[0] && subs[i].sysIdx >= NUM_SYSTEMS) subs[i].chat[0] = 0;
    if (subs[i].chat[0]) n++;
  }
  Serial.printf("[NVS] Loaded %d subscriber(s)\n", n);
}

// ======================================================================
//  OUTGOING MESSAGE QUEUE
// ======================================================================

// Returns the queued job (so callers can fill extra fields), or an existing
// identical job for /status and scheduled reports (no duplicates), or null.
Job* enqueueJob(const char* chat, uint8_t kind, uint8_t sysIdx) {
  if (kind == JOB_STATUS || kind == JOB_SCHEDULED_REPORT) {
    for (int i = 0; i < outCount; i++) {
      Job& q = outbox[(outHead + i) % OUTBOX_SIZE];
      if (q.kind == kind && q.sysIdx == sysIdx && strcmp(q.chat, chat) == 0) return &q;
    }
  }
  if (outCount >= OUTBOX_SIZE) {
    Serial.println("[QUEUE] Full, message dropped");
    return nullptr;
  }
  Job& j = outbox[(outHead + outCount) % OUTBOX_SIZE];
  memset(&j, 0, sizeof(j));
  snprintf(j.chat, CHAT_ID_LEN, "%s", chat);
  j.kind = kind;
  j.sysIdx = sysIdx;
  j.ai.createdMs = millis();
  j.ai.createdEpoch = timeValid() ? time(nullptr) : 0;
  outCount++;
  return &j;
}

bool enqueue(const char* chat, uint8_t kind, uint8_t sysIdx) {
  return enqueueJob(chat, kind, sysIdx) != nullptr;
}

// One message for every chat subscribed to a system
int queueForSystem(uint8_t kind, uint8_t sysIdx) {
  int n = 0;
  for (int i = 0; i < MAX_SUBSCRIBERS; i++) {
    if (subs[i].chat[0] == 0 || subs[i].sysIdx != sysIdx) continue;
    if (enqueue(subs[i].chat, kind, sysIdx)) n++;
  }
  return n;
}

// Alert / improvement message carrying the values captured at detection time
int queueAlert(uint8_t kind, uint8_t sysIdx, const AlertInfo& ai) {
  int n = 0;
  for (int i = 0; i < MAX_SUBSCRIBERS; i++) {
    if (subs[i].chat[0] == 0 || subs[i].sysIdx != sysIdx) continue;
    Job* j = enqueueJob(subs[i].chat, kind, sysIdx);
    if (j) { j->ai = ai; n++; }
  }
  return n;
}

// ======================================================================
//  MESSAGE TEXT BUILDERS (write into msgBuf)
// ======================================================================

// Dynamic advice from the category, both sub-indices and the trend
void appendMitigation(int cat, int sub25, int sub10, float pm25, float pm10,
                      bool trendKnown, int trend) {
  switch (cat) {
    case 0:
      addf("• Air is good. Normal ventilation is fine when outdoor air is also clean.\n");
      break;
    case 1:
      addf("• Acceptable for most people. Unusually sensitive individuals may prefer to limit prolonged heavy exertion outdoors.\n"
           "• Avoid adding indoor sources such as smoking, incense, candles and mosquito coils.\n");
      break;
    case 2:
      addf("• Sensitive people (asthma, heart or lung conditions, children, older adults): reduce prolonged or heavy exertion.\n"
           "• Consider running an indoor air purifier and avoid indoor smoke sources.\n");
      break;
    case 3:
      addf("• Poor: limit prolonged or heavy outdoor exertion, especially for children, older adults and people with heart or lung conditions.\n"
           "• Run a HEPA air purifier near where you spend most time.\n"
           "• Keep windows closed if outdoor air is also polluted; wear a well-fitted N95/FFP2 mask if you must go out.\n");
      break;
    case 4:
      addf("• Very Poor: minimise outdoor exposure, especially for sensitive individuals (children, older adults, pregnant women, people with heart or lung conditions).\n"
           "• Keep windows closed, run purifiers on high, and avoid cooking smoke, incense and smoking indoors.\n"
           "• Wear an N95/FFP2 mask outdoors. Seek medical advice if you have breathing difficulty, chest tightness or a persistent cough.\n");
      break;
    default:
      addf("• Severe: follow local health advisories and avoid unnecessary outdoor exposure. Vulnerable people should stay indoors.\n"
           "• Run purifiers on high, seal gaps and keep windows closed.\n"
           "• Seek medical care if you experience breathlessness or chest pain.\n");
      break;
  }

  // pollutant-specific advice
  if (sub25 > 100) {
    addf("• Elevated PM2.5 (fine particles): reduce exposure, use a HEPA purifier sized for the room, and cut smoke sources such as cooking fumes, incense and smoking.\n");
  }
  if (sub10 > 100) {
    addf("• Elevated PM10 (coarse dust): reduce dust exposure, avoid dusty areas and construction, wet-mop instead of dry sweeping, and keep dusty windows closed.\n");
  }
  if (cat >= 2 && pm10 > 0.0f) {
    float ratio = pm25 / pm10;
    if (ratio >= 0.7f)      addf("• Likely source: combustion or smoke (mostly fine particles).\n");
    else if (ratio <= 0.4f) addf("• Likely source: dust (mostly coarse particles).\n");
  }

  if (trendKnown) {
    if (trend < 0)      addf("📉 Conditions are improving. Continue monitoring and keep precautions until the level stays lower.\n");
    else if (trend > 0) addf("📈 Pollution is increasing. Take precautions now and keep monitoring.\n");
  }
}

void appendSystemStatus(const SystemState& s) {
  unsigned long sec = millis() / 1000UL;
  unsigned long d = sec / 86400UL, h = (sec % 86400UL) / 3600UL, m = (sec % 3600UL) / 60UL;

  addf("\n🖥 System status (now):\n");
  addf("• ESP32: online (uptime %lud %luh %lum, Wi-Fi %d dBm)\n", d, h, m, WiFi.RSSI());

  if (s.sensorState == SENSOR_OK)            addf("• Sensor: working\n");
  else if (s.sensorState == SENSOR_STARTING) addf("• Sensor: starting up\n");
  else                                       addf("• Sensor: ERROR (no valid data)\n");

  if (s.everValid) {
    addf("• Last valid sensor reading: ");
    if (s.lastValidEpoch > 0) { addTime(s.lastValidEpoch); addf(" ("); }
    else addf("(");
    addAge((millis() - s.lastValidMs) / 1000UL);
    addf(" ago)\n");
  } else {
    addf("• Last valid sensor reading: none yet\n");
  }

  long rem = (long)(s.nextReportAt - millis());
  if (rem < 0) rem = 0;
  addf("• Next scheduled report in about ");
  addAge((unsigned long)rem / 1000UL);
  addf("\n");
}

void appendDelayNote(unsigned long createdMs, time_t createdEpoch) {
  unsigned long ago = millis() - createdMs;
  if (ago < DELAY_NOTE_MS) return;
  addf("\n⏱ Detected ");
  if (createdEpoch > 0) { addTime(createdEpoch); addf(" ("); } else addf("(");
  addAge(ago / 1000UL);
  addf(" ago). Delivery was delayed because the Wi-Fi/Telegram connection was unavailable; the ESP32 itself kept measuring.\n");
}

void appendDisclaimer() {
  addf("\nℹ️ The AQI (PM-only) is calculated by this device from PM2.5 and PM10 only, using CPCB breakpoints and short averaging periods. "
       "It is not the official overall CPCB AQI, because this hardware currently measures only particulate matter; the official index needs at least three pollutants (including PM2.5 or PM10), prescribed averaging periods and data sufficiency. "
       "General information only, not medical advice.");
}

void appendSnapshotBody(const Snapshot& sn, const SystemState& s, uint8_t kind) {
  // ---- sensor banner ----
  if (sn.sensorState == SENSOR_ERROR) {
    addf("\n⚠️ SENSOR NOT REPORTING. Anything marked \"last valid\" is old and is NOT a current reading.\n");
  } else if (sn.sensorState == SENSOR_STARTING) {
    addf("\n⏳ The sensor is starting up; no current readings yet.\n");
  }

  // ---- latest valid reading ----
  if (sn.haveLatest) {
    if (sn.sensorState == SENSOR_OK) {
      addf("\n🌫 Latest reading (%lu s old):\n", sn.latestAgeS);
    } else {
      addf("\n🌫 Last valid reading (");
      if (sn.latestEpoch > 0) { addTime(sn.latestEpoch); addf(", "); }
      addAge(sn.latestAgeS);
      addf(" old):\n");
    }
    addf("• PM1.0: %u  • PM2.5: %u  • PM10: %u µg/m³\n", sn.l1, sn.l25, sn.l10);
  } else {
    addf("\nNo valid sensor reading has been received yet.\n");
  }

  // ---- current (short rolling average) ----
  int cat = -1, sub25 = 0, sub10 = 0;
  float pm25 = 0, pm10 = 0;
  bool trendKnown = false;
  int trend = 0;

  if (sn.haveCur) {
    cat = categoryOf(sn.cIndex);
    sub25 = sn.cSub25; sub10 = sn.cSub10; pm25 = sn.c25; pm10 = sn.c10;
    trendKnown = sn.trendKnown; trend = sn.trend;

    addf("\n📈 Current (average of the last ~%lu min, %lu readings):\n",
         (unsigned long)(AVG_WINDOW_BLOCKS * BLOCK_MS / 60000UL), (unsigned long)sn.cN);
    addf("• PM1.0: %.1f  • PM2.5: %.1f  • PM10: %.1f µg/m³\n", sn.c1, sn.c25, sn.c10);
    addf("• PM2.5 sub-index: %d  • PM10 sub-index: %d\n", sn.cSub25, sn.cSub10);
    addf("%s AQI (PM-only): %d - %s\n", CAT_EMOJI[cat], sn.cIndex, CAT_NAME[cat]);

    if (sn.trendKnown) {
      if (sn.trend < 0)      addf("📉 Trend (last ~10 min): decreasing\n");
      else if (sn.trend > 0) addf("📈 Trend (last ~10 min): increasing\n");
      else                   addf("➡️ Trend (last ~10 min): stable\n");
    } else {
      addf("Trend: not enough history yet (needs about 6 minutes of data)\n");
    }
  } else if (sn.sensorState == SENSOR_OK) {
    addf("\n📈 Current averages are still being collected.\n");
  }

  // ---- reporting period statistics ----
  if (sn.havePeriod) {
    int pcat = categoryOf(sn.pIndex);
    addf("\n🕓 Reporting period (");
    if (sn.pStartEpoch > 0) { addf("since "); addTime(sn.pStartEpoch); addf(", "); }
    addAge(sn.pDurationS);
    addf(", %lu readings):\n", (unsigned long)sn.pN);
    addf("• PM1.0 min/avg/max: %u / %.1f / %u\n", sn.min1, sn.p1, sn.max1);
    addf("• PM2.5 min/avg/max: %u / %.1f / %u\n", sn.min25, sn.p25, sn.max25);
    addf("• PM10 min/avg/max: %u / %.1f / %u\n", sn.min10, sn.p10, sn.max10);
    addf("• Period-average sub-indices: PM2.5 %d, PM10 %d\n", sn.pSub25, sn.pSub10);
    addf("%s Period-average AQI (PM-only): %d - %s\n", CAT_EMOJI[pcat], sn.pIndex, CAT_NAME[pcat]);

    if (sn.havePrev) {
      int diff = sn.pIndex - sn.prevIndex;
      addf("• Previous scheduled report");
      if (sn.prevEpoch > 0) { addf(" ("); addTime(sn.prevEpoch); addf(")"); }
      addf(": AQI (PM-only) %d (%s)", sn.prevIndex, CAT_NAME[categoryOf(sn.prevIndex)]);
      if (diff >= 10)       addf(", now higher\n");
      else if (diff <= -10) addf(", now lower\n");
      else                  addf(", about the same\n");
    }
    if (cat < 0) {                      // no current data: advise from the period average
      cat = pcat; sub25 = sn.pSub25; sub10 = sn.pSub10; pm25 = sn.p25; pm10 = sn.p10;
    }
  } else {
    addf("\n🕓 Reporting period: no valid readings collected yet.\n");
  }

  // ---- health + mitigation ----
  if (cat >= 0) {
    addf("\n🩺 Possible health impact:\n%s\n", HEALTH_TEXT[cat]);
    addf("\n✅ What you can do:\n");
    appendMitigation(cat, sub25, sub10, pm25, pm10, trendKnown, trend);
  } else {
    addf("\nHealth information and advice will be provided as soon as valid readings are available.\n");
  }

  appendSystemStatus(s);
  appendDisclaimer();
}

void buildReport(const Job& j) {
  const SystemState& s = systems[j.sysIdx];
  const char* sid = SYSTEM_DEFS[j.sysIdx].name;
  Snapshot fresh;
  const Snapshot* sn = &fresh;

  if (j.kind == JOB_SCHEDULED_REPORT && s.haveLastReport) {
    sn = &s.lastReport;                          // snapshot taken at the end of the period
  } else {
    makeSnapshot(j.sysIdx, fresh);               // initial report and /status: always fresh
  }

  switch (j.kind) {
    case JOB_FULL_REPORT:
      addf("✅ %s is now linked to this chat.", sid);
      if (j.aux > 0) addf(" You have been unsubscribed from %s.", SYSTEM_DEFS[j.aux - 1].name);
      addf("\n\n");
      break;
    case JOB_STATUS:
      addf("📋 FRESH STATUS - %s\n\n", sid);
      break;
    case JOB_SCHEDULED_REPORT:
      addf("🕓 SCHEDULED REPORT (every ");
      addInterval(REPORT_INTERVAL_MS);
      addf(") - %s\n\n", sid);
      break;
    default: break;
  }

  addf("📊 AIR QUALITY REPORT (AQI, PM-only) - %s\n", sid);
  addf("Analysed: ");
  if (sn->atEpoch > 0) addTime(sn->atEpoch);
  else { addf("uptime "); addAge(sn->atMs / 1000UL); }
  addf("\n");

  appendSnapshotBody(*sn, s, j.kind);
}

void buildAlert(const Job& j) {
  const AlertInfo& a = j.ai;
  const char* sid = SYSTEM_DEFS[j.sysIdx].name;
  int cat = categoryOf(a.idx);
  int lvl = (a.level >= 1 && a.level <= 3) ? a.level : 1;

  addf("🚨 SUDDEN POLLUTION ALERT - %s\n\n", sid);
  addf("%s Alert level: %s - AQI (PM-only) above %d\n", CAT_EMOJI[cat], LEVEL_NAME[lvl], ALERT_THRESHOLDS[lvl - 1]);
  addf("Previous level: %s\n\n", LEVEL_NAME[a.prevLevel > 3 ? 0 : a.prevLevel]);
  addf("AQI (PM-only): %d - %s\n", a.idx, CAT_NAME[cat]);
  addf("• PM2.5: %.1f µg/m³ (sub-index %d)\n", a.pm25x10 / 10.0f, a.sub25);
  addf("• PM10: %.1f µg/m³ (sub-index %d)\n", a.pm10x10 / 10.0f, a.sub10);
  addf("(30-second average, confirmed over %d consecutive checks)\n", ALERT_CONFIRM_BLOCKS);

  appendDelayNote(a.createdMs, a.createdEpoch);

  addf("\n🩺 Possible health impact:\n%s\n", HEALTH_TEXT[cat]);
  addf("\n✅ What you can do:\n");
  appendMitigation(cat, a.sub25, a.sub10, a.pm25x10 / 10.0f, a.pm10x10 / 10.0f, false, 0);

  addf("\nSend /status for a fresh analysis. You will get one message when conditions improve.\n");
  addf("\nℹ️ AQI (PM-only) is calculated from PM2.5/PM10 only; it is not the official overall CPCB AQI.");
}

void buildImproved(const Job& j) {
  const AlertInfo& a = j.ai;
  const char* sid = SYSTEM_DEFS[j.sysIdx].name;
  int cat = categoryOf(a.idx);
  int newLvl = a.level > 3 ? 0 : a.level;
  int oldLvl = a.prevLevel > 3 ? 0 : a.prevLevel;

  addf("📉 AIR QUALITY IMPROVING - %s\n\n", sid);
  if (newLvl == 0) {
    addf("The AQI (PM-only) is back below the Poor alert threshold (%d).\n", ALERT_THRESHOLDS[0]);
  } else {
    addf("Alert level eased from %s to %s.\n", LEVEL_NAME[oldLvl], LEVEL_NAME[newLvl]);
  }
  addf("%s AQI (PM-only): %d - %s\n", CAT_EMOJI[cat], a.idx, CAT_NAME[cat]);
  addf("• PM2.5: %.1f µg/m³ (sub-index %d)\n", a.pm25x10 / 10.0f, a.sub25);
  addf("• PM10: %.1f µg/m³ (sub-index %d)\n", a.pm10x10 / 10.0f, a.sub10);

  appendDelayNote(a.createdMs, a.createdEpoch);

  addf("\n✅ What you can do:\n");
  appendMitigation(cat, a.sub25, a.sub10, a.pm25x10 / 10.0f, a.pm10x10 / 10.0f, true, -1);
  addf("• Continue monitoring; keep precautions until the level stays lower.\n");

  addf("\nℹ️ AQI (PM-only) is calculated from PM2.5/PM10 only; it is not the official overall CPCB AQI.");
}

void buildMessage(const Job& j) {
  msgBuf[0] = 0;
  const char* sid = SYSTEM_DEFS[j.sysIdx].name;

  switch (j.kind) {
    case JOB_WELCOME:
      addf("Welcome to Smart Air Quality Monitoring System. Please enter your System ID to access your monitoring data.");
      break;

    case JOB_ASK_ID: {
      int si = findSub(j.chat);
      addf("Please enter your System ID.");
      if (si >= 0) {
        addf("\nCurrent monitor for this chat: %s. Entering a different valid ID will switch this chat to it "
             "and unsubscribe it from the previous one.", SYSTEM_DEFS[subs[si].sysIdx].name);
      }
      break;
    }

    case JOB_INVALID_ID:
      addf("That System ID is not registered. Please enter a valid System ID.");
      break;

    case JOB_NEED_ID:
      addf("No System ID is selected for this chat yet. Send /start, then enter your System ID.");
      break;

    case JOB_HELP:
      addf("Smart Air Quality Monitoring System\n\n"
           "1. Send /start, then type the System ID provided with your device.\n"
           "2. You immediately get a full report: latest readings, AQI (PM-only), category, health impact, advice and system status.\n"
           "3. A complete report is sent automatically every ");
      addInterval(REPORT_INTERVAL_MS);
      addf(".\n"
           "4. Instant alerts are sent when the AQI (PM-only) goes above %d (Poor), %d (Very Poor) or %d (Severe), and when it improves.\n\n"
           "Commands:\n"
           "/start - start monitoring and enter System ID\n"
           "/systemid - change monitoring System ID\n"
           "/status - fresh air quality analysis and system status\n"
           "/stop - stop automatic reports for this chat\n"
           "/help - show this message",
           ALERT_THRESHOLDS[0], ALERT_THRESHOLDS[1], ALERT_THRESHOLDS[2]);
      break;

    case JOB_STOPPED:
      addf("You will no longer receive updates. Send /start any time to link a System ID again.");
      break;

    case JOB_CAPACITY:
      addf("Sorry, this monitor has reached its limit of %d linked chats. Please try again later.", MAX_SUBSCRIBERS);
      break;

    case JOB_WARMING_UP:
      addf("✅ %s is now linked to this chat.", sid);
      if (j.aux > 0) addf(" You have been unsubscribed from %s.", SYSTEM_DEFS[j.aux - 1].name);
      addf("\n\nThe sensor is still warming up and collecting its first readings. "
           "Your full report will be sent automatically in about a minute.");
      break;

    case JOB_FULL_REPORT:
    case JOB_STATUS:
    case JOB_SCHEDULED_REPORT:
      buildReport(j);
      break;

    case JOB_ALERT:
      buildAlert(j);
      break;

    case JOB_IMPROVED:
      buildImproved(j);
      break;

    case JOB_SENSOR_OFFLINE:
      addf("⚠️ %s: the particulate sensor is not responding. Readings are paused so you are not shown "
           "stale or invalid values. You will be notified when it is working again.", sid);
      appendDelayNote(j.ai.createdMs, j.ai.createdEpoch);
      break;

    case JOB_SENSOR_RESTORED:
      addf("✅ %s: the sensor is working again. Readings resume after a short warm-up.", sid);
      appendDelayNote(j.ai.createdMs, j.ai.createdEpoch);
      break;


    default:
      addf("Unknown message.");
      break;
  }
}

// ======================================================================
//  PMS5003  (non-blocking byte parser with checksum validation)
// ======================================================================

static inline uint16_t w16(const uint8_t* f, int i) {
  return ((uint16_t)f[i] << 8) | f[i + 1];
}

void resetPeriod(SystemState& s) {
  memset(&s.per, 0, sizeof(s.per));
  s.per.min1 = s.per.min25 = s.per.min10 = 0xFFFF;
  s.per.startMs = millis();
}

// Entry point for new valid readings (atmospheric values, ug/m3).
// A future second unit would call this with its own system index.
void ingestSample(int idx, uint16_t a1, uint16_t a25, uint16_t a10) {
  SystemState& s = systems[idx];

  // latest valid reading (kept even if the sensor later fails, with its age)
  s.pm1 = a1; s.pm25 = a25; s.pm10 = a10;
  s.lastValidMs = millis();
  s.lastValidEpoch = timeValid() ? time(nullptr) : 0;
  s.everValid = true;

  // statistics only from a warmed-up, healthy sensor
  if (s.sensorState == SENSOR_OK && due(s.warmupUntil)) {
    Bucket& b = s.bk[s.bkHead];
    b.s1 += a1; b.s25 += a25; b.s10 += a10; b.n++;

    PeriodStats& p = s.per;
    p.n++;
    p.sum1 += a1; p.sum25 += a25; p.sum10 += a10;
    if (a1  < p.min1)  p.min1  = a1;   if (a1  > p.max1)  p.max1  = a1;
    if (a25 < p.min25) p.min25 = a25;  if (a25 > p.max25) p.max25 = a25;
    if (a10 < p.min10) p.min10 = a10;  if (a10 > p.max10) p.max10 = a10;
  }
}

void handleFrame(const uint8_t* f) {
  if (w16(f, 2) != 28) { pmsBadFrames++; return; }          // frame length

  uint16_t sum = 0;
  for (int i = 0; i < 30; i++) sum += f[i];
  if (sum != w16(f, 30)) { pmsBadFrames++; return; }        // checksum

  // Bytes 4-9  : CF=1 "standard particle" values (factory calibration)
  // Bytes 10-15: atmospheric environment values (used for air-quality reporting)
  uint16_t c1 = w16(f, 4),  c25 = w16(f, 6),  c10 = w16(f, 8);
  uint16_t a1 = w16(f, 10), a25 = w16(f, 12), a10 = w16(f, 14);

  if (a1 > 1500 || a25 > 1500 || a10 > 1500) { pmsBadFrames++; return; }  // implausible

  pmsGoodFrames++;
  SystemState& s = systems[localIdx];
  s.cf1_pm1 = c1; s.cf1_pm25 = c25; s.cf1_pm10 = c10;
  ingestSample(localIdx, a1, a25, a10);
}

void pollPMS() {
  static uint8_t frame[32];
  static uint8_t idx = 0;

  while (Serial2.available()) {
    uint8_t b = (uint8_t)Serial2.read();
    pmsBytes++;

    if (idx == 0) {
      if (b == 0x42) frame[idx++] = b;
      continue;
    }
    if (idx == 1) {
      if (b == 0x4D) frame[idx++] = b;
      else if (b != 0x42) idx = 0;          // 0x42 again: keep waiting for 0x4D
      continue;
    }
    frame[idx++] = b;
    if (idx == 32) {
      idx = 0;
      handleFrame(frame);
    }
  }
}

// ======================================================================
//  PER-SYSTEM PROCESSING
// ======================================================================

// Clears the short-term averaging layers. The reporting-period statistics and
// the previous scheduled report are NOT touched.
void resetAveraging(SystemState& s) {
  memset(s.bk, 0, sizeof(s.bk));
  s.bkHead = 0;
  memset(s.hist, 0, sizeof(s.hist));
  s.histIndex = 0; s.histCount = 0;
  s.confirmedLevel = 0; s.pendingLevel = 0; s.pendingDir = 0; s.pendingCount = 0;
}

void initSystems() {
  memset(systems, 0, sizeof(systems));
  for (int i = 0; i < NUM_SYSTEMS; i++) {
    resetAveraging(systems[i]);
    resetPeriod(systems[i]);
    systems[i].sensorState = SENSOR_STARTING;
    systems[i].nextReportAt = millis() + REPORT_INTERVAL_MS;
    if (SYSTEM_DEFS[i].local) localIdx = i;
  }
}

void updateSensorState(int idx) {
  SystemState& s = systems[idx];
  unsigned long now = millis();
  bool fresh = s.everValid && (now - s.lastValidMs) <= SENSOR_TIMEOUT_MS;

  if (fresh) {
    if (s.sensorState != SENSOR_OK) {
      bool wasError = (s.sensorState == SENSOR_ERROR);
      s.sensorState = SENSOR_OK;
      resetAveraging(s);
      s.warmupUntil = now + WARMUP_MS;
      s.blockStart = s.warmupUntil;
      Serial.printf("[PMS] %s sensor OK, warming up for %lu s\n", SYSTEM_DEFS[idx].name, WARMUP_MS / 1000UL);
      if (wasError) queueForSystem(JOB_SENSOR_RESTORED, idx);
    }
  } else {
    bool timedOut = s.everValid ? true : ((now - bootMs) > STARTUP_GRACE_MS);
    if (timedOut && s.sensorState != SENSOR_ERROR) {
      s.sensorState = SENSOR_ERROR;
      resetAveraging(s);                       // never keep stale short-term averages
      if (pmsBytes == 0) {
        Serial.println("[PMS] ERROR: no serial data at all. Check PMS TX -> GPIO16, 5V power and GND.");
      } else {
        Serial.printf("[PMS] ERROR: no valid frames (bad frames: %lu). Check wiring/baud (9600).\n",
                      (unsigned long)pmsBadFrames);
      }
      queueForSystem(JOB_SENSOR_OFFLINE, idx);
    }
  }
}

// Called once per valid 30-second block. A level change must persist over
// several consecutive blocks, so single noisy readings cannot trigger alerts.
void evaluateAlerts(int idx, int index, int sub25, int sub10, float a25, float a10) {
  SystemState& s = systems[idx];

  int up   = levelFor(index);
  int down = levelFor(index + IMPROVE_MARGIN);       // must be clearly below a threshold
  int conf = s.confirmedLevel;
  int target = conf;
  if (up > conf)        target = up;
  else if (down < conf) target = down;

  if (target == conf) {
    s.pendingCount = 0;
    return;
  }

  int dir = (target > conf) ? 1 : -1;
  if (s.pendingCount > 0 && s.pendingDir == dir) {
    // keep the most conservative level that held for every consecutive block
    if (dir > 0) s.pendingLevel = (target < s.pendingLevel) ? target : s.pendingLevel;
    else         s.pendingLevel = (target > s.pendingLevel) ? target : s.pendingLevel;
    s.pendingCount++;
  } else {
    s.pendingDir = dir;
    s.pendingLevel = target;
    s.pendingCount = 1;
  }

  int need = (dir > 0) ? ALERT_CONFIRM_BLOCKS : IMPROVE_CONFIRM_BLOCKS;
  if (s.pendingCount < need) return;

  int newLevel = s.pendingLevel;
  s.confirmedLevel = newLevel;
  s.pendingCount = 0;

  AlertInfo ai;
  memset(&ai, 0, sizeof(ai));
  ai.createdMs = millis();
  ai.createdEpoch = timeValid() ? time(nullptr) : 0;
  ai.idx = index; ai.sub25 = sub25; ai.sub10 = sub10;
  ai.pm25x10 = (uint16_t)(a25 * 10.0f + 0.5f);
  ai.pm10x10 = (uint16_t)(a10 * 10.0f + 0.5f);
  ai.level = newLevel;
  ai.prevLevel = conf;

  if (dir > 0) {
    Serial.printf("[ALERT] %s level %s -> %s, AQI (PM-only) %d\n", SYSTEM_DEFS[idx].name,
                  LEVEL_NAME[conf], LEVEL_NAME[newLevel], index);
    queueAlert(JOB_ALERT, idx, ai);
  } else {
    Serial.printf("[ALERT] %s improved %s -> %s, AQI (PM-only) %d\n", SYSTEM_DEFS[idx].name,
                  LEVEL_NAME[conf], LEVEL_NAME[newLevel], index);
    queueAlert(JOB_IMPROVED, idx, ai);
  }
}

void closeBlock(int idx) {
  SystemState& s = systems[idx];
  Bucket& b = s.bk[s.bkHead];

  if (b.n >= MIN_BLOCK_SAMPLES) {
    float a1  = (float)b.s1  / b.n;
    float a25 = (float)b.s25 / b.n;
    float a10 = (float)b.s10 / b.n;
    int sub25 = subIndex(a25, PM25_BP);
    int sub10 = subIndex(a10, PM10_BP);
    int index = (sub25 >= sub10) ? sub25 : sub10;

    Serial.println("----------------------------------------");
    Serial.printf("[BLOCK] %s 30 s avg  PM1.0 %.1f  PM2.5 %.1f  PM10 %.1f ug/m3 (%u frames)\n",
                  SYSTEM_DEFS[idx].name, a1, a25, a10, (unsigned)b.n);
    Serial.printf("[BLOCK] AQI (PM-only) %d (PM2.5 sub %d, PM10 sub %d) alert level %s\n",
                  index, sub25, sub10, LEVEL_NAME[s.confirmedLevel]);

    evaluateAlerts(idx, index, sub25, sub10, a25, a10);
  } else {
    s.pendingCount = 0;                    // not enough valid frames: break the consecutive chain
    Serial.println("[BLOCK] Too few valid frames in this block, skipped");
  }

  CurStats cs;
  if (computeCurrent(s, cs)) {
    s.hist[s.histIndex] = cs.index;
    s.histIndex = (s.histIndex + 1) % HIST_LEN;
    if (s.histCount < HIST_LEN) s.histCount++;
    Serial.printf("[CURRENT] %s %lu-frame avg  PM2.5 %.1f  PM10 %.1f -> AQI (PM-only) %d (%s)\n",
                  SYSTEM_DEFS[idx].name, (unsigned long)cs.n, cs.a25, cs.a10, cs.index,
                  CAT_NAME[categoryOf(cs.index)]);
  }

  // advance the ring: the next block starts empty (oldest block is discarded)
  s.bkHead = (s.bkHead + 1) % NUM_BUCKETS;
  memset(&s.bk[s.bkHead], 0, sizeof(Bucket));
}

// Scheduled report: snapshot the finished period, start a new one, notify all
// subscribers of this system. Newly linked users never touch this schedule.
void serviceSchedule(int idx) {
  SystemState& s = systems[idx];
  if (!due(s.nextReportAt)) return;

  Snapshot snap;
  makeSnapshot(idx, snap);                 // uses the finished period + previous report
  s.lastReport = snap;
  s.haveLastReport = true;

  resetPeriod(s);                          // new period; readings after this go into it
  s.nextReportAt += REPORT_INTERVAL_MS;    // fixed cadence, no drift
  if (due(s.nextReportAt)) s.nextReportAt = millis() + REPORT_INTERVAL_MS;

  int n = 0;
  for (int i = 0; i < MAX_SUBSCRIBERS; i++) {
    if (subs[i].chat[0] == 0 || subs[i].sysIdx != idx) continue;
    if (enqueue(subs[i].chat, JOB_SCHEDULED_REPORT, idx)) n++;
  }
  Serial.printf("[SCHEDULE] %s scheduled report created, queued for %d chat(s); new period started\n",
                SYSTEM_DEFS[idx].name, n);
}

void serviceSystem(int idx) {
  SystemState& s = systems[idx];
  if (SYSTEM_DEFS[idx].local) updateSensorState(idx);

  if (s.sensorState == SENSOR_OK && due(s.warmupUntil) &&
      (long)(millis() - (s.blockStart + BLOCK_MS)) >= 0) {
    s.blockStart = millis();
    closeBlock(idx);
  }

  serviceSchedule(idx);
}

// ======================================================================
//  WI-FI / TIME / TLS
// ======================================================================

void startNtp() {
  if (ntpStarted) return;
  configTime(GMT_OFFSET_SEC, 0, "pool.ntp.org", "time.google.com", "time.nist.gov");
  ntpStarted = true;
  Serial.println("[TIME] NTP sync started");
}

void lcdLine(uint8_t row, const char* text) {
  if (!lcdFound) return;
  char b[17];
  snprintf(b, sizeof(b), "%-16s", text);
  lcd.setCursor(0, row);
  lcd.print(b);
}

void connectWiFiAtBoot() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("[WIFI] Connecting");
  lcdLine(0, "Connecting WiFi");
  lcdLine(1, "");

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_CONNECT_TIMEOUT_MS) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WIFI] Connected. IP address: ");
    Serial.println(WiFi.localIP());
    startNtp();
    wifiWasConnected = true;
    lcdLine(0, "WiFi Connected");
    lcdLine(1, "");
  } else {
    Serial.println("[WIFI] Not connected yet. Will keep retrying in the background.");
    lcdLine(0, "WiFi failed");
    lcdLine(1, "Retrying...");
  }
  delay(1000);
}

void maintainWiFi() {
  static unsigned long nextTry = 0;
  bool connected = (WiFi.status() == WL_CONNECTED);

  if (connected && !wifiWasConnected) {
    Serial.print("[WIFI] Connected. IP address: ");
    Serial.println(WiFi.localIP());
    startNtp();
  }
  if (!connected && wifiWasConnected) {
    Serial.println("[WIFI] Connection lost. Measuring continues; notifications are queued.");
    tgConnected = false;
  }
  wifiWasConnected = connected;

  if (!connected && due(nextTry)) {
    nextTry = millis() + WIFI_RETRY_MS;
    Serial.println("[WIFI] Reconnecting...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }

  if (!timeLogged && timeValid()) {
    timeLogged = true;
    time_t now = time(nullptr);
    struct tm ti;
    localtime_r(&now, &ti);
    char b[32];
    strftime(b, sizeof(b), "%d %b %Y, %H:%M:%S", &ti);
    Serial.printf("[TIME] Clock synced: %s %s\n", b, TZ_LABEL);
  }
}

// ======================================================================
//  TELEGRAM
// ======================================================================

bool telegramReady() {
  if (WiFi.status() != WL_CONNECTED) return false;
#if USE_CERT_VALIDATION
  if (!timeValid()) return false;      // certificate check needs a valid clock
#endif
  return true;
}

void maintainTelegramLink() {
  static unsigned long nextTry = 0;
  static unsigned long backoff = 5000;

  if (tgConnected || !telegramReady() || !due(nextTry)) return;

  Serial.println("[TG] Checking bot connection (getMe)...");
  if (bot.getMe()) {
    tgConnected = true;
    tgFailStreak = 0;
    backoff = 5000;
    Serial.printf("[TG] Connected as @%s\n", bot.userName.c_str());
    if (outCount > 0) Serial.printf("[TG] %d queued message(s) will now be delivered\n", outCount);
  } else {
    Serial.println("[TG] getMe failed. Check the bot token, internet access and system time.");
#if USE_CERT_VALIDATION
    if (!tlsHintShown) {
      tlsHintShown = true;
      Serial.println("[TG] Hint: if the token is correct, the stored root certificate may not match. "
                     "Temporarily set USE_CERT_VALIDATION to 0 to test.");
    }
#endif
    nextTry = millis() + backoff;
    backoff = (backoff * 2 > 60000UL) ? 60000UL : backoff * 2;
  }
}

void dropHeadJob() {
  outHead = (outHead + 1) % OUTBOX_SIZE;
  outCount--;
}

bool isSystemMessage(uint8_t kind) {
  return kind == JOB_WARMING_UP || kind == JOB_FULL_REPORT ||
         kind == JOB_STATUS || kind == JOB_SCHEDULED_REPORT ||
         kind == JOB_ALERT || kind == JOB_IMPROVED ||
         kind == JOB_SENSOR_OFFLINE || kind == JOB_SENSOR_RESTORED;
}

void processOutbox() {
  if (outCount == 0 || !tgConnected || !due(nextSendAt)) return;

  Job& j = outbox[outHead];

  // Jobs invalidated by /start or /stop are marked with an empty chat ID.
  if (j.chat[0] == 0) {
    dropHeadJob();
    return;
  }

  // Never deliver monitoring data/events unless this chat has currently
  // verified and selected the same System ID.
  if (isSystemMessage(j.kind)) {
    int linked = findSub(j.chat);
    if (linked < 0 || subs[linked].sysIdx != j.sysIdx) {
      Serial.println("[TG] Suppressed system message: chat has not selected this System ID");
      dropHeadJob();
      return;
    }
  }

  // old unsent replies to users are no longer useful; alerts and reports are kept
  if (!isImportant(j.kind) && (millis() - j.ai.createdMs) > STALE_REPLY_MS) {
    Serial.println("[TG] Dropping stale reply");
    dropHeadJob();
    return;
  }

  buildMessage(j);
  bool ok = bot.sendMessage(String(j.chat), String(msgBuf), "");

  if (ok) {
    Serial.printf("[TG] Sent message type %u to chat %s\n", (unsigned)j.kind, j.chat);
    tgFailStreak = 0;
    dropHeadJob();
    nextSendAt = millis() + SEND_GAP_MS;
    return;
  }

  j.attempts++;
  tgFailStreak++;
  int limit = isImportant(j.kind) ? MAX_IMPORTANT_ATTEMPTS : MAX_SEND_ATTEMPTS;
  Serial.printf("[TG] Send FAILED (chat %s, attempt %u/%d)\n", j.chat, (unsigned)j.attempts, limit);

  if (j.attempts >= limit) {
    Serial.println("[TG] Giving up on this message");
    dropHeadJob();
  } else if (outCount > 1) {
    Job tmp = j;                              // retry later, do not block other chats
    dropHeadJob();
    outbox[(outHead + outCount) % OUTBOX_SIZE] = tmp;
    outCount++;
  }

  nextSendAt = millis() + 3000UL * (tgFailStreak > 5 ? 5 : tgFailStreak);
  if (tgFailStreak >= 3) {
    tgConnected = false;                      // re-verify the link with getMe
    Serial.println("[TG] Too many failures, re-checking connection");
  }
}

int findSystemIndex(const char* text) {
  for (int i = 0; i < NUM_SYSTEMS; i++) {
    if (strcasecmp(text, SYSTEM_DEFS[i].id) == 0) return i;
  }
  return -1;
}

// Each chat has exactly one selected System ID, so choosing a new one
// automatically unsubscribes it from the previous one.
void linkChatToSystem(const char* chat, int sysIdx) {
  bool changed = false;
  int prev = -1;
  int si = findSub(chat);
  if (si < 0) {
    si = freeSlot();
    if (si < 0) {
      enqueue(chat, JOB_CAPACITY, 0);
      return;
    }
    snprintf(subs[si].chat, CHAT_ID_LEN, "%s", chat);
    changed = true;
  } else {
    prev = subs[si].sysIdx;
  }
  if (subs[si].sysIdx != sysIdx) changed = true;

  subs[si].sysIdx = sysIdx;
  subs[si].pending = 0;
  if (changed) saveSubscribers();

  Serial.printf("[TG] Chat %s linked to %s\n", chat, SYSTEM_DEFS[sysIdx].name);

  const SystemState& s = systems[sysIdx];
  Job* j;
  if (dataReady(s) || s.sensorState == SENSOR_ERROR) {
    j = enqueueJob(chat, JOB_FULL_REPORT, sysIdx);     // immediate full report
  } else {
    subs[si].pending = 1;                              // send as soon as data is ready
    j = enqueueJob(chat, JOB_WARMING_UP, sysIdx);
  }
  if (j && prev >= 0 && prev != sysIdx) j->aux = prev + 1;
}

void handleCommand(const char* chat, const char* text) {
  char cmd[24];
  size_t k = 0;
  while (text[k] && text[k] != ' ' && text[k] != '@' && k < sizeof(cmd) - 1) {
    cmd[k] = (char)tolower((unsigned char)text[k]);
    k++;
  }
  cmd[k] = 0;

  if (strcmp(cmd, "/start") == 0) {
    // /start begins a fresh ID-verification flow. Remove any previous link
    // for this chat so sensor events/reports cannot arrive before a new ID.
    int oldSub = findSub(chat);
    if (oldSub >= 0) {
      subs[oldSub].chat[0] = 0;
      subs[oldSub].pending = 0;
      saveSubscribers();
      Serial.printf("[TG] Chat %s unlinked; waiting for System ID\n", chat);
    }

    // Invalidate already-queued monitoring messages for this chat too.
    for (int i = 0; i < outCount; i++) {
      Job& queued = outbox[(outHead + i) % OUTBOX_SIZE];
      if (strcmp(queued.chat, chat) == 0 && isSystemMessage(queued.kind)) {
        queued.chat[0] = 0;
      }
    }

    enqueue(chat, JOB_WELCOME, 0);
  } else if (strcmp(cmd, "/systemid") == 0) {
    enqueue(chat, JOB_ASK_ID, 0);
  } else if (strcmp(cmd, "/status") == 0) {
    int si = findSub(chat);
    if (si < 0) enqueue(chat, JOB_NEED_ID, 0);
    else        enqueue(chat, JOB_STATUS, subs[si].sysIdx);   // fresh analysis, no statistics reset
  } else if (strcmp(cmd, "/stop") == 0) {
    int si = findSub(chat);
    if (si >= 0) {
      subs[si].chat[0] = 0;
      saveSubscribers();
      Serial.printf("[TG] Chat %s unsubscribed\n", chat);
    }
    enqueue(chat, JOB_STOPPED, 0);
  } else {
    enqueue(chat, JOB_HELP, 0);                    // /help and unknown commands
  }
}

void handleIncoming(const char* chat, const char* raw, const char* fromName) {
  Serial.printf("[TG] Received from chat %s (%s): %s\n", chat, fromName, raw);
  if (chat[0] == 0) return;

  while (*raw == ' ' || *raw == '\n' || *raw == '\t' || *raw == '\r') raw++;
  char text[48];
  strncpy(text, raw, sizeof(text) - 1);
  text[sizeof(text) - 1] = 0;
  for (int k = (int)strlen(text) - 1; k >= 0 && isspace((unsigned char)text[k]); k--) text[k] = 0;
  if (text[0] == 0) return;

  if (text[0] == '/') {
    handleCommand(chat, text);
    return;
  }

  int si = findSystemIndex(text);
  if (si < 0) {
    enqueue(chat, JOB_INVALID_ID, 0);
    return;
  }
  linkChatToSystem(chat, si);
}

void pollTelegram() {
  static unsigned long nextPoll = 0;
  if (!tgConnected || !due(nextPoll)) return;
  nextPoll = millis() + TELEGRAM_POLL_MS;

  // The library keeps last_message_received, so each update is delivered once
  int n = bot.getUpdates(bot.last_message_received + 1);
  int rounds = 0;
  while (n > 0 && rounds < 5) {
    for (int i = 0; i < n; i++) {
      handleIncoming(bot.messages[i].chat_id.c_str(),
                     bot.messages[i].text.c_str(),
                     bot.messages[i].from_name.c_str());
    }
    rounds++;
    pollPMS();                                      // keep the sensor buffer drained
    n = bot.getUpdates(bot.last_message_received + 1);
  }
}

// First full report for chats that linked while the sensor was warming up
void servicePending() {
  for (int i = 0; i < MAX_SUBSCRIBERS; i++) {
    if (subs[i].chat[0] == 0 || !subs[i].pending) continue;
    const SystemState& s = systems[subs[i].sysIdx];
    if (dataReady(s) || s.sensorState == SENSOR_ERROR) {
      subs[i].pending = 0;
      enqueue(subs[i].chat, JOB_FULL_REPORT, subs[i].sysIdx);
    }
  }
}

// ======================================================================
//  LCD (non-blocking, rotating screens)
// ======================================================================

void updateLCD() {
  static unsigned long nextLcd = 0;
  static uint8_t screen = 0;
  if (!lcdFound || !due(nextLcd)) return;
  nextLcd = millis() + LCD_INTERVAL_MS;

  const SystemState& s = systems[localIdx];
  char a[24], b[24];
  a[0] = b[0] = 0;
  bool statusScreen = false;

  CurStats cs;
  bool haveCur = (s.sensorState == SENSOR_OK) && computeCurrent(s, cs);

  if (s.sensorState == SENSOR_STARTING) {
    snprintf(a, sizeof(a), "Smart AQ Monitor");
    snprintf(b, sizeof(b), "Starting...");
  } else if (s.sensorState == SENSOR_ERROR) {
    if (screen % 2 == 0) {
      snprintf(a, sizeof(a), "SENSOR ERROR");
      snprintf(b, sizeof(b), "Check wiring");
    } else {
      statusScreen = true;
    }
  } else {
    switch (screen % 4) {
      case 0:   // live PM1.0 and PM2.5
        snprintf(a, sizeof(a), "PM1.0: %3u ug/m3", s.pm1);
        snprintf(b, sizeof(b), "PM2.5: %3u ug/m3", s.pm25);
        break;
      case 1:   // live PM10
        snprintf(a, sizeof(a), "PM10 : %3u ug/m3", s.pm10);
        snprintf(b, sizeof(b), "Live readings");
        break;
      case 2:   // AQI (PM-only) value and category
        snprintf(a, sizeof(a), "AQI (PM-only)");
        if (haveCur) {
          snprintf(b, sizeof(b), "%3d %s", cs.index, CAT_NAME[categoryOf(cs.index)]);
        } else {
          snprintf(b, sizeof(b), "%s", due(s.warmupUntil) ? "Averaging..." : "Warming up...");
        }
        break;
      default:
        statusScreen = true;
        break;
    }
  }

  if (statusScreen) {
    snprintf(a, sizeof(a), "WiFi:%s  TG:%s", WiFi.status() == WL_CONNECTED ? "OK" : "--",
             tgConnected ? "OK" : "--");
    snprintf(b, sizeof(b), "PMS:%s Users:%d", s.sensorState == SENSOR_OK ? "OK" : "ERR",
             countSubscribers());
  }

  lcdLine(0, a);
  lcdLine(1, b);
  screen++;
}

// ======================================================================
//  SERIAL STATUS
// ======================================================================

void logStatus() {
  static unsigned long nextLog = 0;
  if (!due(nextLog)) return;
  nextLog = millis() + 5000;

  const SystemState& s = systems[localIdx];
  const char* st = (s.sensorState == SENSOR_OK) ? "OK" :
                   (s.sensorState == SENSOR_ERROR) ? "ERROR" : "STARTING";

  Serial.printf("[STATUS] %s WiFi:%s Telegram:%s PMS:%s subs:%d queue:%d\n",
                SYSTEM_DEFS[localIdx].name,
                WiFi.status() == WL_CONNECTED ? "OK" : "DOWN",
                tgConnected ? "OK" : "DOWN", st,
                countSubscribers(), outCount);

  if (s.sensorState == SENSOR_OK) {
    Serial.printf("[LIVE]   Atmospheric  PM1.0 %u  PM2.5 %u  PM10 %u ug/m3\n", s.pm1, s.pm25, s.pm10);
    Serial.printf("[LIVE]   CF=1 (std)   PM1.0 %u  PM2.5 %u  PM10 %u ug/m3 (not used for the index)\n",
                  s.cf1_pm1, s.cf1_pm25, s.cf1_pm10);
    CurStats cs;
    if (computeCurrent(s, cs)) {
      Serial.printf("[LIVE]   AQI (PM-only) %d -> %s  (period: %lu readings)\n",
                    cs.index, CAT_NAME[categoryOf(cs.index)], (unsigned long)s.per.n);
    } else {
      Serial.println("[LIVE]   AQI (PM-only): warming up / averaging");
    }
  }
}

// ======================================================================
//  SETUP / LOOP
// ======================================================================

void setup() {
  Serial.begin(115200);
  delay(200);
  bootMs = millis();
  Serial.println();
  Serial.println("=== Smart Air Quality Monitoring System ===");
  Serial.printf("Monitor: %s\n", SYSTEM_DEFS[0].name);

  initSystems();

  // PMS5003 on Serial2 (9600 baud). Bigger RX buffer so frames are not lost
  // while the ESP32 is busy with HTTPS requests.
  Serial2.setRxBufferSize(512);
  Serial2.begin(9600, SERIAL_8N1, PMS_RX_PIN, PMS_TX_PIN);
  Serial.println("[PMS] Serial2 started at 9600 baud");

  // LCD
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.beginTransmission(LCD_ADDR);
  lcdFound = (Wire.endTransmission() == 0);
  if (lcdFound) {
    lcd.init();
    lcd.backlight();
    lcdLine(0, "AIR QUALITY");
    lcdLine(1, "MONITORING...");
    Serial.println("[LCD] Found at 0x27");
  } else {
    Serial.println("[LCD] NOT found at 0x27 (check wiring or address). Continuing without LCD.");
  }

  // Saved chat -> System ID associations
  prefs.begin("aqmon", false);
  loadSubscribers();

  // TLS configuration for api.telegram.org
#if USE_CERT_VALIDATION
  #ifdef TELEGRAM_CERTIFICATE_ROOT
    secureClient.setCACert(TELEGRAM_CERTIFICATE_ROOT);
    Serial.println("[TLS] Certificate validation ENABLED");
  #else
    #warning "TELEGRAM_CERTIFICATE_ROOT not found in this library version; falling back to insecure TLS"
    secureClient.setInsecure();
    Serial.println("[TLS] WARNING: root certificate not available, using INSECURE TLS");
  #endif
#else
  secureClient.setInsecure();
  Serial.println("[TLS] WARNING: certificate validation DISABLED (testing only)");
#endif

  connectWiFiAtBoot();

  Serial.printf("[SCHEDULE] Scheduled report every %lu ms\n", REPORT_INTERVAL_MS);
}

void loop() {
  maintainWiFi();

  pollPMS();
  for (int i = 0; i < NUM_SYSTEMS; i++) serviceSystem(i);

  maintainTelegramLink();
  pollTelegram();
  pollPMS();

  servicePending();
  processOutbox();
  pollPMS();

  updateLCD();
  logStatus();
}
