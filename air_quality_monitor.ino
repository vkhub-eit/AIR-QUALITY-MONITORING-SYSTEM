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
 *  Wiring:
 *    PMS5003 TX  -> ESP32 GPIO16 (RX2)      PMS5003 VCC -> 5V
 *    PMS5003 RX  -> ESP32 GPIO17 (TX2)      PMS5003 GND -> GND
 *    LCD SDA     -> GPIO21                  LCD SCL     -> GPIO22
 *
 *  AQI method: CPCB (India) PM2.5 and PM10 breakpoints, linear
 *  interpolation, AQI = max(sub-index PM2.5, sub-index PM10).
 *  Only particulate data is available, so the result is reported as a
 *  "PM-based ESTIMATED AQI", not an official CPCB AQI (which needs at
 *  least three pollutants). CPCB uses 24 h averages; this code uses a
 *  short rolling average (AVG_WINDOW_MIN) for faster response.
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

const char* WIFI_SSID     = "Vikrant's phone";
const char* WIFI_PASSWORD = "Vk@wifi00";
#define BOT_TOKEN           "9191127811:AAHIUOcGPUIU6onYkz1PDBO4K3Nt_LB6uEA"

// 1 = validate api.telegram.org's certificate (recommended for production).
// 0 = skip validation (setInsecure): only for quick testing, because anyone
//     on the network path could impersonate Telegram and read/alter traffic.
// Certificate validation needs correct time, so NTP is started after Wi-Fi.
#define USE_CERT_VALIDATION 1

// Time zone for timestamps (India: +5:30)
const long  GMT_OFFSET_SEC = 19800;
const char* TZ_LABEL       = "IST";

// How often every subscribed chat gets a scheduled update
const unsigned long UPDATE_INTERVAL_MS = 5UL * 60UL * 1000UL;   // 5 minutes

// Warning threshold: category index 3 = Poor (0 Good, 1 Satisfactory,
// 2 Moderate, 3 Poor, 4 Very Poor, 5 Severe)
const int WARN_CATEGORY = 3;

// Averaging / alert tuning
#define AVG_WINDOW_MIN          5          // rolling average length (minutes)
const unsigned long WARMUP_MS   = 30000;   // PMS5003 stabilisation time
const unsigned long MINUTE_MS   = 60000;   // one averaged value per minute
const int  MIN_SAMPLES          = 10;      // min valid frames per minute
const int  CONFIRM_MINUTES      = 2;       // category must persist this long
const int  HYSTERESIS_AQI       = 5;       // margin when stepping down

// Sensor health
const unsigned long SENSOR_TIMEOUT_MS = 10000;  // no valid frame -> sensor error
const unsigned long STARTUP_GRACE_MS  = 20000;  // time allowed for first frame

// Network timing
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 20000;
const unsigned long WIFI_RETRY_MS           = 15000;
const unsigned long TELEGRAM_POLL_MS        = 3000;
const unsigned long SEND_GAP_MS             = 400;   // min gap between sends
const int           MAX_SEND_ATTEMPTS       = 3;

// Capacity
#define MAX_SUBSCRIBERS 20     // chats that can be linked at once
#define OUTBOX_SIZE     48     // queued outgoing messages

// ======================================================================
//  HARDWARE CONSTANTS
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
#define HIST_MIN      15
#define MSG_BUF_SIZE  3072     // Telegram limit is 4096 characters

// ---- Registered monitoring units. To add AQ002 later, add a line here
// ---- and feed its readings into ingestSample(); only AQ001 is real now.
struct SystemDef {
  const char* id;
  bool        local;           // true = measured by THIS ESP32
};
const SystemDef SYSTEM_DEFS[] = {
  { "AQ001", true }
  // { "AQ002", false },       // example: a second unit (needs its own data source)
};
const int NUM_SYSTEMS = sizeof(SYSTEM_DEFS) / sizeof(SYSTEM_DEFS[0]);

enum SensorStateEnum : uint8_t { SENSOR_STARTING = 0, SENSOR_OK, SENSOR_ERROR };

struct SystemState {
  uint8_t       sensorState;
  bool          everValid;
  unsigned long lastValidMs;
  time_t        lastValidEpoch;
  unsigned long warmupUntil;
  unsigned long minuteStart;

  // latest live frame: atmospheric (used for reporting) and CF=1 (Serial only)
  uint16_t pm1, pm25, pm10;
  uint16_t cf1_pm1, cf1_pm25, cf1_pm10;

  // one-minute accumulators
  float    sum1, sum25, sum10;
  uint16_t sampleCount;

  // rolling window of per-minute averages
  float   buf1[AVG_WINDOW_MIN], buf25[AVG_WINDOW_MIN], buf10[AVG_WINDOW_MIN];
  uint8_t bufIndex, bufCount;

  // results (aqi = -1 means "not ready yet")
  float avg1, avg25, avg10;
  int   aqi, sub25, sub10;

  // recent AQI history for the trend
  int     hist[HIST_MIN];
  uint8_t histIndex, histCount;

  // alert state
  uint8_t confirmedCat, pendingCat, pendingCount;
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
  JOB_HELP,
  JOB_STOPPED,
  JOB_CAPACITY,
  JOB_WARMING_UP,
  JOB_FULL_REPORT,
  JOB_PERIODIC_REPORT,
  JOB_ALERT_WARN,
  JOB_ALERT_RECOVER,
  JOB_SENSOR_OFFLINE,
  JOB_SENSOR_RESTORED,
  JOB_SYSTEM_ONLINE
};

struct Job {
  char    chat[CHAT_ID_LEN];
  uint8_t kind;
  uint8_t sysIdx;
  uint8_t attempts;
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
unsigned long subLinkedMs[MAX_SUBSCRIBERS];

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
bool bootNoticeSent = false;
int  tgFailStreak = 0;
bool ntpAndTlsHintShown = false;

uint32_t pmsBytes = 0, pmsBadFrames = 0, pmsGoodFrames = 0;
unsigned long bootMs = 0;

// ---- CPCB breakpoints (24 h standard, applied to our rolling average) ----
const Breakpoint PM25_BP[6] = {
  {0.0f,   30.0f,  0,   50},
  {30.1f,  60.0f,  51,  100},
  {60.1f,  90.0f,  101, 200},
  {90.1f,  120.0f, 201, 300},
  {120.1f, 250.0f, 301, 400},
  {250.1f, 380.0f, 401, 500}     // upper limit is a convention (CPCB top band is open)
};
const Breakpoint PM10_BP[6] = {
  {0.0f,   50.0f,  0,   50},
  {50.1f,  100.0f, 51,  100},
  {100.1f, 250.0f, 101, 200},
  {250.1f, 350.0f, 201, 300},
  {350.1f, 430.0f, 301, 400},
  {430.1f, 510.0f, 401, 500}     // upper limit is a convention (CPCB top band is open)
};

const int   CAT_LOW[6]   = {0, 51, 101, 201, 301, 401};
const char* const CAT_NAME[6]  = {"Good", "Satisfactory", "Moderate", "Poor", "Very Poor", "Severe"};
const char* const CAT_EMOJI[6] = {"🟢", "🟡", "🟠", "🔴", "🟣", "🟤"};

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

// ======================================================================
//  AQI CALCULATION
// ======================================================================

int subIndex(float c, const Breakpoint* t) {
  if (c < 0) c = 0;
  c = roundf(c * 10.0f) / 10.0f;               // 1 decimal avoids gaps between bands
  for (int i = 0; i < 6; i++) {
    if (c <= t[i].hi) {
      return (int)roundf(t[i].iLo +
             (float)(t[i].iHi - t[i].iLo) * (c - t[i].lo) / (t[i].hi - t[i].lo));
    }
  }
  return 500;
}

int categoryOf(int aqi) {
  if (aqi <= 50)  return 0;
  if (aqi <= 100) return 1;
  if (aqi <= 200) return 2;
  if (aqi <= 300) return 3;
  if (aqi <= 400) return 4;
  return 5;
}

bool dataReady(const SystemState& s) {
  return s.sensorState == SENSOR_OK && s.aqi >= 0;
}

// -1 improving, 0 steady, +1 worsening (needs >= 6 minutes of history)
int trendOf(const SystemState& s) {
  if (s.histCount < 6) return 0;
  int newest = s.hist[(s.histIndex + HIST_MIN - 1) % HIST_MIN];
  int oldest = s.hist[(s.histIndex + HIST_MIN - s.histCount) % HIST_MIN];
  int delta  = newest - oldest;
  int thr    = oldest / 10;
  if (thr < 10) thr = 10;
  if (delta <= -thr) return -1;
  if (delta >=  thr) return  1;
  return 0;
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
  memset(subLinkedMs, 0, sizeof(subLinkedMs));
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

bool enqueue(const char* chat, uint8_t kind, uint8_t sysIdx) {
  if (outCount >= OUTBOX_SIZE) {
    Serial.println("[QUEUE] Full, message dropped");
    return false;
  }
  Job& j = outbox[(outHead + outCount) % OUTBOX_SIZE];
  snprintf(j.chat, CHAT_ID_LEN, "%s", chat);
  j.kind = kind;
  j.sysIdx = sysIdx;
  j.attempts = 0;
  outCount++;
  return true;
}

// Queue one message for every chat subscribed to a system
int queueForSystem(uint8_t kind, uint8_t sysIdx) {
  int n = 0;
  for (int i = 0; i < MAX_SUBSCRIBERS; i++) {
    if (subs[i].chat[0] == 0 || subs[i].sysIdx != sysIdx) continue;
    // do not send a scheduled update right after the user got a full report
    if (kind == JOB_PERIODIC_REPORT && subLinkedMs[i] != 0 &&
        (millis() - subLinkedMs[i]) < 120000UL) continue;
    if (enqueue(subs[i].chat, kind, sysIdx)) n++;
  }
  return n;
}

// ======================================================================
//  MESSAGE TEXT BUILDERS (write into msgBuf)
// ======================================================================

void appendMitigation(const SystemState& s) {
  int  cat     = categoryOf(s.aqi);
  bool pm25Dom = s.sub25 >= s.sub10;
  float ratio  = (s.avg10 > 0.0f) ? s.avg25 / s.avg10 : 1.0f;

  switch (cat) {
    case 0:
      addf("• Air is good. Normal ventilation is fine when outdoor air is also clean.\n"
           "• Continue monitoring.\n");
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
      addf("• Reduce prolonged outdoor exertion, especially for sensitive people.\n"
           "• Run a HEPA air purifier near where you spend most time.\n"
           "• Keep windows closed if outdoor air is also polluted; wear a well-fitted N95/FFP2 mask if you must go out.\n");
      break;
    case 4:
      addf("• Avoid outdoor exertion; sensitive people should stay indoors with the purifier running.\n"
           "• Seal gaps, keep windows closed, and avoid cooking smoke, incense and smoking.\n"
           "• Wear an N95/FFP2 mask outdoors. Seek medical advice if you have breathing difficulty, chest tightness or a persistent cough.\n");
      break;
    default:
      addf("• Severe particulate pollution: vulnerable people (children, older adults, pregnant women, people with heart or lung conditions) should minimise exposure and stay indoors.\n"
           "• Everyone should avoid outdoor exercise, run purifiers on high and follow local health advisories.\n"
           "• Seek medical care if you experience breathlessness or chest pain.\n");
      break;
  }

  if (cat >= 2) {
    if (pm25Dom) {
      addf("• Fine particles (PM2.5) are the main driver: use a HEPA purifier sized for the room and cut smoke sources such as cooking fumes, incense and smoking.\n");
    } else {
      addf("• Coarse dust (PM10) is the main driver: avoid dusty areas and construction, wet-mop instead of dry sweeping, and keep dusty windows closed.\n");
    }
    if (ratio >= 0.7f)      addf("• Likely source: combustion or smoke (mostly fine particles).\n");
    else if (ratio <= 0.4f) addf("• Likely source: dust (mostly coarse particles).\n");
  }

  int tr = trendOf(s);
  if (tr < 0)      addf("📉 Trend: improving. Keep monitoring and continue precautions until it stays lower.\n");
  else if (tr > 0) addf("📈 Trend: worsening. Take precautions now.\n");
}

void appendStatus(const SystemState& s) {
  unsigned long sec = millis() / 1000UL;
  unsigned long d = sec / 86400UL, h = (sec % 86400UL) / 3600UL, m = (sec % 3600UL) / 60UL;

  addf("\n🖥 System status:\n");
  addf("• ESP32: online (uptime %lud %luh %lum, Wi-Fi %d dBm)\n", d, h, m, WiFi.RSSI());

  if (s.sensorState == SENSOR_OK)            addf("• Sensor: working\n");
  else if (s.sensorState == SENSOR_STARTING) addf("• Sensor: starting up\n");
  else                                       addf("• Sensor: ERROR (no valid data)\n");

  if (s.everValid) {
    if (s.lastValidEpoch > 0) {
      addf("• Last valid sensor data: ");
      addTime(s.lastValidEpoch);
      addf("\n");
    } else {
      addf("• Last valid sensor data: %lu s ago (clock not synced)\n",
           (millis() - s.lastValidMs) / 1000UL);
    }
  } else {
    addf("• Last valid sensor data: none yet\n");
  }
}

void buildReport(const Job& j) {
  const SystemState& s = systems[j.sysIdx];
  const char* sid = SYSTEM_DEFS[j.sysIdx].id;

  switch (j.kind) {
    case JOB_FULL_REPORT:     addf("✅ System ID %s is linked to this chat.\n\n", sid); break;
    case JOB_PERIODIC_REPORT: addf("🔄 Scheduled update\n\n"); break;
    case JOB_ALERT_WARN:      addf("🚨 AIR QUALITY WARNING\n\n"); break;
    case JOB_ALERT_RECOVER:   addf("✅ Air quality has improved\n\n"); break;
    default: break;
  }

  addf("📊 SMART AIR QUALITY REPORT - %s\n", sid);

  if (s.sensorState != SENSOR_OK) {
    addf("\n⚠️ No valid readings are available because the particulate sensor is not reporting. "
         "Old values are not shown, to avoid misleading you.\n");
    appendStatus(s);
    return;
  }
  if (s.aqi < 0) {
    addf("\nThe sensor is still warming up and averaging. Please try again shortly.\n");
    appendStatus(s);
    return;
  }

  int cat = categoryOf(s.aqi);

  addf("\n🌫 Readings (atmospheric, %u-min average):\n", (unsigned)s.bufCount);
  addf("• PM1.0: %.1f µg/m³\n", s.avg1);
  addf("• PM2.5: %.1f µg/m³\n", s.avg25);
  addf("• PM10: %.1f µg/m³\n", s.avg10);

  addf("\n%s Air quality: %s\n", CAT_EMOJI[cat], CAT_NAME[cat]);
  addf("PM-based estimated AQI: %d (PM2.5 sub-index %d, PM10 sub-index %d)\n",
       s.aqi, s.sub25, s.sub10);

  addf("\n🩺 Possible health impact:\n%s\n", HEALTH_TEXT[cat]);

  addf("\n✅ What you can do:\n");
  appendMitigation(s);

  appendStatus(s);

  addf("\nℹ️ Estimated from PM2.5/PM10 only using CPCB breakpoints. This is not an official CPCB AQI "
       "and is general information, not medical advice.");
}

void buildMessage(const Job& j) {
  msgBuf[0] = 0;
  const char* sid = SYSTEM_DEFS[j.sysIdx].id;

  switch (j.kind) {
    case JOB_WELCOME:
      addf("Welcome to Smart Air Quality Monitoring System. Please enter your System ID to access your monitoring data.");
      break;

    case JOB_ASK_ID: {
      int si = findSub(j.chat);
      addf("Please enter your System ID.");
      if (si >= 0) {
        addf("\nCurrent System ID for this chat: %s. Entering a different valid ID will switch this chat to it.",
             SYSTEM_DEFS[subs[si].sysIdx].id);
      }
      break;
    }

    case JOB_INVALID_ID:
      addf("That System ID is not registered. Please enter a valid System ID (for example: AQ001).");
      break;

    case JOB_HELP:
      addf("Smart Air Quality Monitoring System\n\n"
           "1. Send /start, then type your System ID (for example AQ001).\n"
           "2. You immediately get a full report: readings, air quality category, health impact and advice.\n"
           "3. Updates arrive automatically about every %lu minutes, plus an instant warning if air quality becomes poor.\n\n"
           "Commands:\n"
           "/start - welcome and enter System ID\n"
           "/systemid - enter or change your System ID\n"
           "/stop - stop updates for this chat\n"
           "/help - show this message",
           UPDATE_INTERVAL_MS / 60000UL);
      break;

    case JOB_STOPPED:
      addf("You will no longer receive updates. Send /start any time to link a System ID again.");
      break;

    case JOB_CAPACITY:
      addf("Sorry, this monitor has reached its limit of %d linked chats. Please try again later.", MAX_SUBSCRIBERS);
      break;

    case JOB_WARMING_UP:
      addf("✅ System ID %s is linked to this chat.\n\n"
           "The sensor is still warming up and collecting its first averaged reading. "
           "Your full report will be sent automatically in about a minute or two.", sid);
      break;

    case JOB_FULL_REPORT:
    case JOB_PERIODIC_REPORT:
    case JOB_ALERT_WARN:
    case JOB_ALERT_RECOVER:
      buildReport(j);
      break;

    case JOB_SENSOR_OFFLINE:
      addf("⚠️ %s: the particulate sensor is not responding. Readings are paused so you are not shown "
           "stale or invalid values. You will be notified when it is working again.", sid);
      break;

    case JOB_SENSOR_RESTORED:
      addf("✅ %s: the sensor is working again. Readings resume after a short warm-up.", sid);
      break;

    case JOB_SYSTEM_ONLINE:
      addf("🔌 %s monitoring unit is online (it has just started or reconnected). "
           "The sensor is warming up, so scheduled updates resume shortly.", sid);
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

// Entry point for new valid readings (atmospheric values, ug/m3).
// A future second unit would call this with its own system index.
void ingestSample(int idx, uint16_t a1, uint16_t a25, uint16_t a10) {
  SystemState& s = systems[idx];
  s.pm1 = a1; s.pm25 = a25; s.pm10 = a10;
  s.lastValidMs = millis();
  s.lastValidEpoch = timeValid() ? time(nullptr) : 0;
  s.everValid = true;

  if (s.sensorState == SENSOR_OK && due(s.warmupUntil)) {
    s.sum1  += a1;
    s.sum25 += a25;
    s.sum10 += a10;
    s.sampleCount++;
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

void resetAveraging(SystemState& s) {
  s.sum1 = s.sum25 = s.sum10 = 0;
  s.sampleCount = 0;
  s.bufIndex = 0; s.bufCount = 0;
  s.avg1 = s.avg25 = s.avg10 = 0;
  s.aqi = -1; s.sub25 = 0; s.sub10 = 0;
  s.histIndex = 0; s.histCount = 0;
  s.confirmedCat = 0; s.pendingCat = 0; s.pendingCount = 0;
}

void initSystems() {
  memset(systems, 0, sizeof(systems));
  for (int i = 0; i < NUM_SYSTEMS; i++) {
    resetAveraging(systems[i]);
    systems[i].sensorState = SENSOR_STARTING;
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
      s.minuteStart = s.warmupUntil;
      Serial.printf("[PMS] %s sensor OK, warming up for %lu s\n", SYSTEM_DEFS[idx].id, WARMUP_MS / 1000UL);
      if (wasError) queueForSystem(JOB_SENSOR_RESTORED, idx);
    }
  } else {
    bool timedOut = s.everValid ? true : ((now - bootMs) > STARTUP_GRACE_MS);
    if (timedOut && s.sensorState != SENSOR_ERROR) {
      s.sensorState = SENSOR_ERROR;
      resetAveraging(s);                       // never keep stale averages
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

void evaluateAlerts(int idx) {
  SystemState& s = systems[idx];
  if (s.aqi < 0) return;

  int cat = categoryOf(s.aqi);

  // hysteresis: only step down once clearly below the category boundary
  if (cat < s.confirmedCat && s.aqi > CAT_LOW[s.confirmedCat] - HYSTERESIS_AQI) {
    cat = s.confirmedCat;
  }

  if (cat == s.confirmedCat) {
    s.pendingCount = 0;
    return;
  }

  if (cat == s.pendingCat) s.pendingCount++;
  else { s.pendingCat = cat; s.pendingCount = 1; }

  if (s.pendingCount < CONFIRM_MINUTES) return;

  int oldCat = s.confirmedCat;
  s.confirmedCat = cat;
  s.pendingCount = 0;

  if (cat > oldCat && cat >= WARN_CATEGORY) {
    Serial.printf("[ALERT] %s rose to %s (AQI %d)\n", SYSTEM_DEFS[idx].id, CAT_NAME[cat], s.aqi);
    queueForSystem(JOB_ALERT_WARN, idx);
  } else if (cat < oldCat && oldCat >= WARN_CATEGORY && cat < WARN_CATEGORY) {
    Serial.printf("[ALERT] %s recovered to %s (AQI %d)\n", SYSTEM_DEFS[idx].id, CAT_NAME[cat], s.aqi);
    queueForSystem(JOB_ALERT_RECOVER, idx);
  }
}

void closeMinute(int idx) {
  SystemState& s = systems[idx];

  if (s.sampleCount < MIN_SAMPLES) {
    s.sum1 = s.sum25 = s.sum10 = 0;
    s.sampleCount = 0;
    Serial.println("[AQI] Too few valid frames this minute, skipped");
    return;
  }

  s.buf1[s.bufIndex]  = s.sum1  / s.sampleCount;
  s.buf25[s.bufIndex] = s.sum25 / s.sampleCount;
  s.buf10[s.bufIndex] = s.sum10 / s.sampleCount;
  s.bufIndex = (s.bufIndex + 1) % AVG_WINDOW_MIN;
  if (s.bufCount < AVG_WINDOW_MIN) s.bufCount++;

  float t1 = 0, t25 = 0, t10 = 0;
  for (int i = 0; i < s.bufCount; i++) {
    t1 += s.buf1[i]; t25 += s.buf25[i]; t10 += s.buf10[i];
  }
  s.avg1  = t1  / s.bufCount;
  s.avg25 = t25 / s.bufCount;
  s.avg10 = t10 / s.bufCount;

  s.sub25 = subIndex(s.avg25, PM25_BP);
  s.sub10 = subIndex(s.avg10, PM10_BP);
  s.aqi   = (s.sub25 >= s.sub10) ? s.sub25 : s.sub10;

  s.hist[s.histIndex] = s.aqi;
  s.histIndex = (s.histIndex + 1) % HIST_MIN;
  if (s.histCount < HIST_MIN) s.histCount++;

  s.sum1 = s.sum25 = s.sum10 = 0;
  s.sampleCount = 0;

  Serial.println("----------------------------------------");
  Serial.printf("[AQI] %s  %u-min avg  PM1.0 %.1f  PM2.5 %.1f  PM10 %.1f ug/m3\n",
                SYSTEM_DEFS[idx].id, (unsigned)s.bufCount, s.avg1, s.avg25, s.avg10);
  Serial.printf("[AQI] PM-based estimated AQI %d (PM2.5 sub %d, PM10 sub %d) -> %s\n",
                s.aqi, s.sub25, s.sub10, CAT_NAME[categoryOf(s.aqi)]);

  evaluateAlerts(idx);
}

void serviceSystem(int idx) {
  SystemState& s = systems[idx];
  if (SYSTEM_DEFS[idx].local) updateSensorState(idx);

  if (s.sensorState == SENSOR_OK && due(s.warmupUntil) &&
      (long)(millis() - (s.minuteStart + MINUTE_MS)) >= 0) {
    s.minuteStart = millis();
    closeMinute(idx);
  }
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
    Serial.println("[WIFI] Connection lost");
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

void announceOnline() {
  if (bootNoticeSent) return;
  bootNoticeSent = true;
  for (int i = 0; i < NUM_SYSTEMS; i++) {
    if (SYSTEM_DEFS[i].local) queueForSystem(JOB_SYSTEM_ONLINE, i);
  }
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
    announceOnline();
  } else {
    Serial.println("[TG] getMe failed. Check the bot token, internet access and system time.");
#if USE_CERT_VALIDATION
    if (!ntpAndTlsHintShown) {
      ntpAndTlsHintShown = true;
      Serial.println("[TG] Hint: if the token is correct, the stored root certificate may not match. "
                     "Temporarily set USE_CERT_VALIDATION to 0 to test.");
    }
#endif
    nextTry = millis() + backoff;
    backoff = (backoff * 2 > 60000UL) ? 60000UL : backoff * 2;
  }
}

void processOutbox() {
  if (outCount == 0 || !tgConnected || !due(nextSendAt)) return;

  Job& j = outbox[outHead];
  buildMessage(j);

  bool ok = bot.sendMessage(String(j.chat), String(msgBuf), "");

  if (ok) {
    Serial.printf("[TG] Sent message type %u to chat %s\n", (unsigned)j.kind, j.chat);
    tgFailStreak = 0;
    outHead = (outHead + 1) % OUTBOX_SIZE;
    outCount--;
    nextSendAt = millis() + SEND_GAP_MS;
  } else {
    j.attempts++;
    tgFailStreak++;
    Serial.printf("[TG] Send FAILED (chat %s, attempt %u/%d)\n", j.chat, (unsigned)j.attempts, MAX_SEND_ATTEMPTS);
    if (j.attempts >= MAX_SEND_ATTEMPTS) {
      Serial.println("[TG] Giving up on this message");
      outHead = (outHead + 1) % OUTBOX_SIZE;
      outCount--;
    }
    nextSendAt = millis() + 3000UL * (tgFailStreak > 5 ? 5 : tgFailStreak);
    if (tgFailStreak >= 3) {
      tgConnected = false;             // re-verify the link with getMe
      Serial.println("[TG] Too many failures, re-checking connection");
    }
  }
}

int findSystemIndex(const char* text) {
  for (int i = 0; i < NUM_SYSTEMS; i++) {
    if (strcasecmp(text, SYSTEM_DEFS[i].id) == 0) return i;
  }
  return -1;
}

void linkChatToSystem(const char* chat, int sysIdx) {
  bool changed = false;
  int si = findSub(chat);
  if (si < 0) {
    si = freeSlot();
    if (si < 0) {
      enqueue(chat, JOB_CAPACITY, 0);
      return;
    }
    snprintf(subs[si].chat, CHAT_ID_LEN, "%s", chat);
    changed = true;
  }
  if (subs[si].sysIdx != sysIdx) changed = true;

  subs[si].sysIdx = sysIdx;
  subs[si].pending = 0;
  subLinkedMs[si] = millis();
  if (subLinkedMs[si] == 0) subLinkedMs[si] = 1;
  if (changed) saveSubscribers();

  Serial.printf("[TG] Chat %s linked to %s\n", chat, SYSTEM_DEFS[sysIdx].id);

  const SystemState& s = systems[sysIdx];
  if (dataReady(s) || s.sensorState == SENSOR_ERROR) {
    enqueue(chat, JOB_FULL_REPORT, sysIdx);       // immediate full report
  } else {
    subs[si].pending = 1;                          // send as soon as data is ready
    enqueue(chat, JOB_WARMING_UP, sysIdx);
  }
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
    enqueue(chat, JOB_WELCOME, 0);
  } else if (strcmp(cmd, "/systemid") == 0) {
    enqueue(chat, JOB_ASK_ID, 0);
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

// Scheduled updates (only with valid, current data)
void periodicUpdates() {
  static unsigned long last = 0;
  if (millis() - last < UPDATE_INTERVAL_MS) return;
  last = millis();
  if (!tgConnected) return;

  for (int i = 0; i < NUM_SYSTEMS; i++) {
    if (dataReady(systems[i])) queueForSystem(JOB_PERIODIC_REPORT, i);
    // if the sensor is in error, users were already told once; no repeats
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
      case 1:   // live PM10 and estimated AQI
        snprintf(a, sizeof(a), "PM10 : %3u ug/m3", s.pm10);
        if (s.aqi >= 0) snprintf(b, sizeof(b), "AQI est: %d", s.aqi);
        else            snprintf(b, sizeof(b), "AQI est: --");
        break;
      case 2:   // category
        snprintf(a, sizeof(a), "Air Quality:");
        if (s.aqi >= 0)               snprintf(b, sizeof(b), "%s", CAT_NAME[categoryOf(s.aqi)]);
        else if (!due(s.warmupUntil)) snprintf(b, sizeof(b), "Warming up...");
        else                          snprintf(b, sizeof(b), "Averaging...");
        break;
      default:
        statusScreen = true;
        break;
    }
  }

  if (statusScreen) {
    snprintf(a, sizeof(a), "ID:%s WiFi:%s", SYSTEM_DEFS[localIdx].id,
             WiFi.status() == WL_CONNECTED ? "OK" : "--");
    snprintf(b, sizeof(b), "TG:%s  PMS:%s", tgConnected ? "OK" : "--",
             s.sensorState == SENSOR_OK ? "OK" : "ERR");
  }

  lcdLine(0, a);
  lcdLine(1, b);
  screen++;
}

// ======================================================================
//  SERIAL STATUS
// ======================================================================

int countSubscribers() {
  int n = 0;
  for (int i = 0; i < MAX_SUBSCRIBERS; i++) if (subs[i].chat[0]) n++;
  return n;
}

void logStatus() {
  static unsigned long nextLog = 0;
  if (!due(nextLog)) return;
  nextLog = millis() + 5000;

  const SystemState& s = systems[localIdx];
  const char* st = (s.sensorState == SENSOR_OK) ? "OK" :
                   (s.sensorState == SENSOR_ERROR) ? "ERROR" : "STARTING";

  Serial.printf("[STATUS] ID:%s WiFi:%s Telegram:%s PMS:%s subs:%d queue:%d\n",
                SYSTEM_DEFS[localIdx].id,
                WiFi.status() == WL_CONNECTED ? "OK" : "DOWN",
                tgConnected ? "OK" : "DOWN", st,
                countSubscribers(), outCount);

  if (s.sensorState == SENSOR_OK) {
    Serial.printf("[LIVE]   Atmospheric  PM1.0 %u  PM2.5 %u  PM10 %u ug/m3\n", s.pm1, s.pm25, s.pm10);
    Serial.printf("[LIVE]   CF=1 (std)   PM1.0 %u  PM2.5 %u  PM10 %u ug/m3 (not used for AQI)\n",
                  s.cf1_pm1, s.cf1_pm25, s.cf1_pm10);
    if (s.aqi >= 0) {
      Serial.printf("[LIVE]   Estimated AQI %d -> %s\n", s.aqi, CAT_NAME[categoryOf(s.aqi)]);
    } else {
      Serial.println("[LIVE]   Estimated AQI: warming up / averaging");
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
  Serial.printf("System ID: %s\n", SYSTEM_DEFS[0].id);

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
}

void loop() {
  maintainWiFi();

  pollPMS();
  for (int i = 0; i < NUM_SYSTEMS; i++) serviceSystem(i);

  maintainTelegramLink();
  pollTelegram();
  pollPMS();

  servicePending();
  periodicUpdates();
  processOutbox();
  pollPMS();

  updateLCD();
  logStatus();
}
