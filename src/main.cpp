// =====================================================================
//  Fuel Sensor Genset – VL53L0X ToF Level Sensor
// ---------------------------------------------------------------------
//  VL53L0X (laser Time-of-Flight) mengukur jarak ke permukaan BBM
//  dari atas tangki -> konversi ke level % dan mm.
//
//  Modbus RTU Slave RS485 + LCD 16x2 + Web SoftAP (semua non-blocking).
//
//  Board (pilih via build_flags di platformio.ini):
//    BOARD_ESP32C3 : ESP32-C3 Supermini (UART hardware RS485 – lebih stabil)
//    BOARD_ESP8266 : NodeMCU ESP8266    (SoftwareSerial RS485)
//
//  Sensor level:
//    SENSOR_TOF  : VL53L0X (I2C @0x29) -> jarak -> level BBM
//    default     : simulasi (mock), tanpa sensor fisik
//
//  Rumus level:
//    level_mm = tank_height - max(0, jarak_terukur - sensor_offset)
//    level_pct = level_mm / tank_height * 100
//
//  Prinsip utama: SEMUA non-blocking (tanpa delay() di loop).
//  VL53L0X berjalan dalam continuous mode; baca hasil tiap 100 ms
//  (budget konversi 33 ms) → data selalu siap saat dibaca.
// =====================================================================

#include <Arduino.h>
// --- Header khusus platform ---
#if defined(BOARD_ESP8266)
  #include <ESP8266WiFi.h>
  #include <ESP8266WebServer.h>
  #include <SoftwareSerial.h>
  #if defined(USE_OTA)
    #include <ESP8266HTTPUpdateServer.h>
  #endif
#elif defined(BOARD_ESP32C3)
  #include <WiFi.h>
  #include <WebServer.h>
  #if defined(USE_OTA)
    #include <Update.h>
  #endif
#endif
// --- Header lintas platform ---
#include <ModbusRTU.h>
#include <Wire.h>
#include <EEPROM.h>
#include <LiquidCrystal_I2C.h>
// --- VL53L0X (hanya bila SENSOR_TOF) ---
#if defined(SENSOR_TOF)
  #include <VL53L0X.h>
#endif
#include "config.h"

// ─────────────────────────────────────────────────────────────────────
//  Objek global
// ─────────────────────────────────────────────────────────────────────
#if defined(BOARD_ESP8266)
SoftwareSerial  rs485(PIN_RS485_RX, PIN_RS485_TX);
#elif defined(BOARD_ESP32C3)
HardwareSerial  rs485(1);
#endif

ModbusRTU         mb;
LiquidCrystal_I2C lcd(LCD_ADDR, LCD_COLS, LCD_ROWS);
bool              lcdOk = false;

// VL53L0X ToF
#if defined(SENSOR_TOF)
VL53L0X  tof;
bool     tofPresent = false;
uint16_t sensorOffsetMm = TOF_SENSOR_OFFSET_MM;
static float   tofBuf[TOF_FILTER_SIZE];
static uint8_t tofBufN = 0, tofBufIdx = 0;
#else
const bool     tofPresent = false;
const uint16_t sensorOffsetMm = TOF_SENSOR_OFFSET_MM;
#endif
bool     tofOk = false;
uint32_t tofLastOkMs = 0;

// Web server
#if defined(BOARD_ESP8266)
ESP8266WebServer server(80);
  #if defined(USE_OTA)
ESP8266HTTPUpdateServer httpUpdater;
  #endif
#elif defined(BOARD_ESP32C3)
WebServer        server(80);
#endif

uint32_t modbusLastMs = 0;
bool     modbusLinkOk = false;
uint8_t  slaveId      = MODBUS_SLAVE_ID;
uint16_t tankHeightMm = TANK_HEIGHT_MM;

// ─────────────────────────────────────────────────────────────────────
//  Validasi parameter kalibrasi
// ─────────────────────────────────────────────────────────────────────
static bool heightValid(uint16_t h) {
  return (h >= CAL_HEIGHT_MIN_MM && h <= CAL_HEIGHT_MAX_MM);
}

static bool offsetValid(uint16_t off) {
  return (off >= CAL_OFFSET_MIN_MM && off <= CAL_OFFSET_MAX_MM);
}

// ─────────────────────────────────────────────────────────────────────
//  Cooperative scheduler (non-blocking)
// ─────────────────────────────────────────────────────────────────────
struct Task { uint32_t last; uint32_t interval; };

static bool due(Task &t, uint32_t now) {
  if (now - t.last >= t.interval) { t.last = now; return true; }
  return false;
}

Task tTof  = { 0, TOF_INTERVAL_MS };  // baca sensor ToF
Task tMock = { 0, 1000 };             // perbarui mock data
Task tLog  = { 0, 2000 };             // cetak log serial
Task tDisp = { 0, 500  };             // perbarui layar LCD

// ─────────────────────────────────────────────────────────────────────
//  Nilai sensor (diisi mock atau sensor asli)
// ─────────────────────────────────────────────────────────────────────
struct Readings {
  float    levelPct;
  uint16_t levelMm;
  uint16_t distMm;   // jarak ToF mentah (mm); 0 pada build mock
  uint16_t status;
};

Readings rd = { 0, 0, 0, ST_MOCK };

// ─────────────────────────────────────────────────────────────────────
//  Ring buffer log aktivitas
// ─────────────────────────────────────────────────────────────────────
struct LogEntry { uint32_t t; char msg[40]; };
LogEntry logBuf[LOG_CAPACITY];
uint8_t  logCount = 0;
uint8_t  logHead  = 0;

static void logEvent(const char *msg) {
  uint8_t idx = (logHead + logCount) % LOG_CAPACITY;
  if (logCount < LOG_CAPACITY) { logCount++; }
  else { logHead = (logHead + 1) % LOG_CAPACITY; }
  logBuf[idx].t = millis() / 1000;
  strncpy(logBuf[idx].msg, msg, sizeof(logBuf[idx].msg) - 1);
  logBuf[idx].msg[sizeof(logBuf[idx].msg) - 1] = '\0';
  Serial.printf("[LOG %lus] %s\n", (unsigned long)logBuf[idx].t, msg);
}

// ─────────────────────────────────────────────────────────────────────
//  EEPROM
// ─────────────────────────────────────────────────────────────────────
static void loadSettings() {
  EEPROM.begin(EEPROM_SIZE);

  if (EEPROM.read(EE_ADDR_MAGIC) == EEPROM_MAGIC) {
    uint8_t id = EEPROM.read(EE_ADDR_SLAVEID);
    if (id >= MODBUS_ID_MIN && id <= MODBUS_ID_MAX) slaveId = id;
  }

  if (EEPROM.read(EE_ADDR_CAL_MAGIC) == EEPROM_CAL_MAGIC) {
    uint16_t h, off;
    EEPROM.get(EE_ADDR_CAL_H,   h);
    EEPROM.get(EE_ADDR_CAL_OFF, off);
    if (heightValid(h))  tankHeightMm   = h;
#if defined(SENSOR_TOF)
    if (offsetValid(off)) sensorOffsetMm = off;
#endif
  }
}

static bool saveSlaveId(uint8_t id) {
  if (id < MODBUS_ID_MIN || id > MODBUS_ID_MAX) return false;
  EEPROM.write(EE_ADDR_MAGIC,   EEPROM_MAGIC);
  EEPROM.write(EE_ADDR_SLAVEID, id);
  return EEPROM.commit();
}

#if defined(SENSOR_TOF)
// Simpan tinggi tangki + sensor offset; terapkan live tanpa reboot.
static bool saveTankAndOffset(uint16_t h, uint16_t off) {
  if (!heightValid(h) || !offsetValid(off)) return false;
  EEPROM.write(EE_ADDR_CAL_MAGIC, EEPROM_CAL_MAGIC);
  EEPROM.put(EE_ADDR_CAL_H,   h);
  EEPROM.put(EE_ADDR_CAL_OFF, off);
  if (!EEPROM.commit()) return false;
  tankHeightMm   = h;
  sensorOffsetMm = off;
  return true;
}
#else
// Build mock: simpan tinggi tangki saja.
static bool saveTankHeight(uint16_t h) {
  if (!heightValid(h)) return false;
  uint16_t off = 0;
  EEPROM.write(EE_ADDR_CAL_MAGIC, EEPROM_CAL_MAGIC);
  EEPROM.put(EE_ADDR_CAL_H,   h);
  EEPROM.put(EE_ADDR_CAL_OFF, off);
  if (!EEPROM.commit()) return false;
  tankHeightMm = h;
  return true;
}
#endif

// ─────────────────────────────────────────────────────────────────────
//  Simulasi level (berjalan hanya bila sensor ToF tidak terdeteksi)
// ─────────────────────────────────────────────────────────────────────
static void updateMock() {
  if (tofPresent) return;   // sensor nyata aktif -> skip

  uint32_t phase = (millis() / 1000) % 180;
  rd.levelPct = 100.0f - (phase * 90.0f / 180.0f);  // sawtooth 100%->10%
  rd.levelMm  = (uint16_t)(rd.levelPct / 100.0f * tankHeightMm);
  rd.distMm   = 0;
}

// ─────────────────────────────────────────────────────────────────────
//  VL53L0X ToF
// ─────────────────────────────────────────────────────────────────────
#if defined(SENSOR_TOF)

// Median filter: menolak spike sesaat tanpa menggeser nilai stabil.
static float medianFilter(float x) {
  tofBuf[tofBufIdx] = x;
  tofBufIdx = (tofBufIdx + 1) % TOF_FILTER_SIZE;
  if (tofBufN < TOF_FILTER_SIZE) tofBufN++;

  float tmp[TOF_FILTER_SIZE];
  for (uint8_t i = 0; i < tofBufN; i++) tmp[i] = tofBuf[i];
  for (uint8_t i = 1; i < tofBufN; i++) {
    float key = tmp[i]; int8_t j = i - 1;
    while (j >= 0 && tmp[j] > key) { tmp[j+1] = tmp[j]; j--; }
    tmp[j+1] = key;
  }
  return tmp[tofBufN / 2];
}

// Konversi jarak -> level BBM.
// level_mm = tank_height - max(0, jarak - sensor_offset)
static void applyLevelFromDistance(float distMm) {
  rd.distMm = (uint16_t)constrain(distMm, 0.0f, 9999.0f);
  float lvlMm = (float)tankHeightMm -
                fmax(0.0f, distMm - (float)sensorOffsetMm);
  lvlMm      = constrain(lvlMm, 0.0f, (float)tankHeightMm);
  rd.levelMm  = (uint16_t)lvlMm;
  rd.levelPct = (float)rd.levelMm / (float)tankHeightMm * 100.0f;
}

// Baca VL53L0X secara NON-BLOCKING.
// Sensor berjalan dalam continuous back-to-back mode (periode ~33 ms).
// Kita baca setiap 100 ms: data selalu siap, readRange() kembali <1 ms.
// setTimeout(TOF_TIMEOUT_MS) hanya sebagai safety net bila sensor hiccup.
static void readTOF(uint32_t now) {
  if (!tofPresent) return;

  uint16_t d = tof.readRangeContinuousMillimeters();

  if (tof.timeoutOccurred() || d == 65535 ||
      d < TOF_DIST_MIN_MM || d > TOF_DIST_MAX_MM) {
    // Bacaan tak valid: tunggu sebentar sebelum menandai sensor mati.
    if (now - tofLastOkMs > TOF_SENSOR_TIMEOUT_MS) tofOk = false;
    return;
  }

  applyLevelFromDistance(medianFilter((float)d));
  tofOk       = true;
  tofLastOkMs = now;
}

static void setupTOF() {
  if (!tof.init()) {
    tofPresent = false;
    Serial.println(F("  VL53L0X: TIDAK terdeteksi -> pakai MOCK level"));
    return;
  }
  tofPresent = true;
  tof.setTimeout(TOF_TIMEOUT_MS);

#if TOF_LONG_RANGE
  // Mode jauh: turunkan signal rate limit + perbesar VCSEL pulse period.
  // Jangkauan ~2m tapi akurasi turun dan perlu target dengan reflektivitas baik.
  tof.setSignalRateLimit(0.1f);
  tof.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
  tof.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
#endif

  tof.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
  tof.startContinuous(0);   // back-to-back – konversi baru dimulai segera setelah selesai

  Serial.printf("  VL53L0X: OK (I2C@0x29, budget=%ums, %s)\n",
                TOF_TIMING_BUDGET_US / 1000,
                TOF_LONG_RANGE ? "long-range" : "standard");
  Serial.printf("  Offset  : %umm  TangkiH: %umm\n",
                sensorOffsetMm, tankHeightMm);
}

#endif // SENSOR_TOF

// ─────────────────────────────────────────────────────────────────────
//  Status & event log
// ─────────────────────────────────────────────────────────────────────
static void updateStatus() {
  uint16_t st = 0;
#if defined(SENSOR_TOF)
  if (tofOk)  st |= ST_TOF_OK;
  if (!tofOk) st |= ST_MOCK;
#else
  st |= ST_MOCK;
#endif
  rd.status = st;

  modbusLinkOk = (modbusLastMs != 0) &&
                 (millis() - modbusLastMs < MODBUS_LINK_TIMEOUT_MS);
}

static void checkEvents() {
  static bool tofPrev = false, lowPrev = false,
              linkPrev = false, started = false;

  if (!started) { tofPrev = tofOk; started = true; }

  if (modbusLinkOk != linkPrev) {
    logEvent(modbusLinkOk ? "RS485 master terhubung" : "RS485 master terputus");
    linkPrev = modbusLinkOk;
  }
  if (tofOk != tofPrev) {
    logEvent(tofOk ? "VL53L0X terhubung" : "VL53L0X terputus");
    tofPrev = tofOk;
  }
  bool low = tofOk && rd.levelPct < 20.0f;
  if (low != lowPrev) {
    logEvent(low ? "PERINGATAN: BBM < 20%" : "BBM kembali di atas 20%");
    lowPrev = low;
  }
}

// ─────────────────────────────────────────────────────────────────────
//  Modbus: publish + callback heartbeat
// ─────────────────────────────────────────────────────────────────────
static void publishToModbus() {
  mb.Hreg(HREG_TEMP,      0);               // DHT tidak dipakai
  mb.Hreg(HREG_HUMID,     0);
  mb.Hreg(HREG_LEVEL_PCT, (uint16_t)lroundf(rd.levelPct * 10.0f));
  mb.Hreg(HREG_LEVEL_MM,  rd.levelMm);
  mb.Hreg(HREG_VOLT_MV,   0);
  mb.Hreg(HREG_HEARTBEAT, (uint16_t)(millis() / 1000));
  mb.Hreg(HREG_STATUS,    rd.status);
  mb.Hreg(HREG_DIST_MM,   rd.distMm);
}

static uint16_t onModbusRead(TRegister *reg, uint16_t val) {
  modbusLastMs = millis();
  return val;
}

// ─────────────────────────────────────────────────────────────────────
//  Serial log
// ─────────────────────────────────────────────────────────────────────
static void printLog() {
  Serial.printf("[%lus] Lvl=%.1f%% (%umm)  Dist=%umm  st=0x%02X\n",
                (unsigned long)(millis() / 1000),
                rd.levelPct, rd.levelMm, rd.distMm, rd.status);
}

// ─────────────────────────────────────────────────────────────────────
//  LCD 16x2 – setup + render bar level
// ─────────────────────────────────────────────────────────────────────
static const uint8_t barGlyph[4][8] = {
  {0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x10},  // 1 kolom
  {0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x18},  // 2 kolom
  {0x1C,0x1C,0x1C,0x1C,0x1C,0x1C,0x1C,0x1C},  // 3 kolom
  {0x1E,0x1E,0x1E,0x1E,0x1E,0x1E,0x1E,0x1E},  // 4 kolom
};

static void setupDisplay() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_CLOCK_HZ);

  Wire.beginTransmission(LCD_ADDR);
  if (Wire.endTransmission() != 0) {
    lcdOk = false;
    Serial.println(F("  LCD    : TIDAK terdeteksi (cek wiring / alamat 0x27/0x3F)"));
    return;
  }
  lcdOk = true;
  lcd.init();
  // lcd.init() memanggil Wire.begin() lagi dan mereset clock ke 100kHz ->
  // set ulang agar sekuens 4-bit HD44780 tidak korup
  Wire.setClock(I2C_CLOCK_HZ);
  lcd.backlight();
  for (uint8_t i = 0; i < 4; i++) lcd.createChar(i, (uint8_t *)barGlyph[i]);
  Serial.println(F("  LCD    : OK (LiquidCrystal_I2C 16x2 @0x27)"));

  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("Fuel Genset"));
  lcd.setCursor(0, 1); lcd.print(F("v" FW_VERSION));
}

// Baris 0: "Level BBM: 87.5%"
// Baris 1: bar grafik (16 sel x 5 kolom = 80 segmen, resolusi sub-sel)
static void renderDisplay() {
  if (!lcdOk) return;

  float pct = constrain(rd.levelPct, 0.0f, 100.0f);

  char line[LCD_COLS + 1];
  snprintf(line, sizeof(line), "Level BBM:%5.1f%%", pct);
  lcd.setCursor(0, 0);
  lcd.print(line);

  int seg = (int)(pct / 100.0f * (LCD_COLS * 5) + 0.5f);
  lcd.setCursor(0, 1);
  for (int i = 0; i < LCD_COLS; i++) {
    int cell = seg - i * 5;
    if (cell >= 5)      lcd.write((uint8_t)0xFF);
    else if (cell <= 0) lcd.write(' ');
    else                lcd.write((uint8_t)(cell - 1));
  }
}

// ─────────────────────────────────────────────────────────────────────
//  Halaman web (PROGMEM)
// ─────────────────────────────────────────────────────────────────────
// Dashboard utama – menampilkan level BBM, jarak ToF mentah, suhu/RH
static const char PAGE_INDEX[] PROGMEM = R"HTML(<!doctype html><html lang="id"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Fuel Genset</title><style>
:root{--bg:#0f1419;--card:#1a2129;--mut:#7d8896;--txt:#e6edf3;--ok:#3fb950;--warn:#d29922;--dan:#f85149;--line:#2a333d}
*{box-sizing:border-box;margin:0;padding:0}
body{background:var(--bg);color:var(--txt);font-family:-apple-system,Segoe UI,Roboto,sans-serif;padding:16px;max-width:680px;margin:auto}
header{display:flex;align-items:center;justify-content:space-between;margin-bottom:16px}
h1{font-size:18px;font-weight:600}
.dot{width:9px;height:9px;border-radius:50%;background:var(--dan);display:inline-block;margin-right:6px;transition:.3s}
.dot.on{background:var(--ok);box-shadow:0 0 8px var(--ok)}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:16px;margin-bottom:14px}
.top{display:flex;justify-content:space-between;align-items:baseline;margin-bottom:10px}
.big{font-size:44px;font-weight:700;line-height:1}.unit{font-size:16px;color:var(--mut);margin-left:4px}
.bar{height:14px;background:#0d1117;border-radius:8px;overflow:hidden;border:1px solid var(--line)}
.fill{height:100%;width:0;border-radius:8px;transition:width .6s,background .3s}
.sub{color:var(--mut);font-size:13px}
.grid{display:grid;grid-template-columns:repeat(2,1fr);gap:14px;margin-bottom:14px}
.metric{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:14px}
.lbl{color:var(--mut);font-size:12px;text-transform:uppercase;letter-spacing:.5px}
.val{font-size:26px;font-weight:600;margin-top:4px}
.badges{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:14px}
.badge{font-size:12px;padding:5px 10px;border-radius:20px;background:#0d1117;border:1px solid var(--line);color:var(--mut)}
.badge.ok{color:var(--ok);border-color:var(--ok)}.badge.bad{color:var(--dan);border-color:var(--dan)}.badge.mock{color:var(--warn);border-color:var(--warn)}
h2{font-size:13px;color:var(--mut);text-transform:uppercase;letter-spacing:.5px;margin-bottom:10px}
.log{font-family:ui-monospace,Menlo,monospace;font-size:12px;max-height:220px;overflow:auto}
.log div{padding:4px 0;border-bottom:1px solid var(--line);color:#c9d1d9}.log .ts{color:var(--mut);margin-right:8px}
a.lnk{font-size:13px;font-weight:600;color:var(--ok);text-decoration:none;border:1px solid var(--ok);padding:6px 12px;border-radius:8px}
footer{text-align:center;color:var(--mut);font-size:11px;margin-top:18px}
</style></head><body>
<header><h1>&#9981; Fuel Sensor Genset</h1><span><span class="dot" id="dot"></span><span id="conn" style="font-size:12px;color:var(--mut)">menghubungkan&hellip;</span></span></header>
<div class="card"><div class="top"><div><span class="big" id="lvl">--</span><span class="unit">%</span></div>
<div class="sub" id="mm">-- mm</div></div><div class="bar"><div class="fill" id="fill"></div></div></div>
<div class="grid">
<div class="metric"><div class="lbl">Suhu</div><div class="val"><span id="t">--</span> &deg;C</div></div>
<div class="metric"><div class="lbl">Kelembaban</div><div class="val"><span id="h">--</span> %</div></div>
<div class="metric"><div class="lbl">Jarak ToF</div><div class="val"><span id="v">--</span> mm</div></div>
<div class="metric"><div class="lbl">Uptime</div><div class="val" id="up">--</div></div></div>
<div class="badges" id="badges"></div>
<div class="card"><div style="display:flex;justify-content:space-between;align-items:center">
<span class="sub">Modbus Slave ID: <b id="sidv" style="color:var(--txt)">--</b></span>
<a class="lnk" href="/setup">&#9881; Pengaturan</a></div></div>
<div class="card"><h2>Log Aktivitas</h2><div class="log" id="log"></div></div>
<footer>Fuel Sensor Genset &middot; VL53L0X ToF &middot; Modbus RTU Slave &middot; 192.168.4.1</footer>
<script>
function up(s){let h=s/3600|0,m=s%3600/60|0,x=s%60;return(h?h+'j ':'')+(m?m+'m ':'')+x+'s'}
function bdg(o,n){return'<span class="badge '+(o?'ok':'bad')+'">'+n+': '+(o?'OK':'&#x2717;')+'</span>'}
async function tick(){try{let d=await(await fetch('/api/data')).json();
lvl.textContent=d.level.toFixed(1);mm.textContent=d.mm+' mm';
fill.style.width=Math.max(0,Math.min(100,d.level))+'%';
fill.style.background=d.level<20?'linear-gradient(90deg,#f85149,#ff7b72)':d.level<50?'linear-gradient(90deg,#d29922,#e3b341)':'linear-gradient(90deg,#3fb950,#56d364)';
t.textContent=d.dht?d.temp.toFixed(1):'--';h.textContent=d.dht?d.humid.toFixed(0):'--';
v.textContent=d.tof?d.dist:'--';up_.textContent=up(d.up);sidv.textContent=d.id;
badges.innerHTML=bdg(d.dht,'DHT22')+bdg(d.tof,'VL53L0X')+(d.mock?'<span class="badge mock">DATA: MOCK</span>':bdg(d.rs485,'RS485'));
dot.classList.add('on');conn.textContent='terhubung';
}catch(e){dot.classList.remove('on');conn.textContent='terputus'}}
async function tlog(){try{let l=await(await fetch('/api/log')).json();
log.innerHTML=l.slice().reverse().map(e=>'<div><span class="ts">'+up(e.t)+'</span>'+e.m+'</div>').join('');}catch(e){}}
let lvl=document.getElementById('lvl'),mm=document.getElementById('mm'),fill=document.getElementById('fill'),
t=document.getElementById('t'),h=document.getElementById('h'),v=document.getElementById('v'),up_=document.getElementById('up'),
badges=document.getElementById('badges'),dot=document.getElementById('dot'),conn=document.getElementById('conn'),
log=document.getElementById('log'),sidv=document.getElementById('sidv');
tick();tlog();setInterval(tick,1500);setInterval(tlog,3000);
</script></body></html>)HTML";

// ─── Halaman /setup – build SENSOR_TOF ───────────────────────────────
// Kalibrasi: slave ID + tinggi tangki + sensor offset.
// Tombol "Tangkap Offset" membaca jarak ToF live dan mengisi field offset.
#if defined(SENSOR_TOF)
static const char PAGE_SETUP[] PROGMEM = R"HTML(<!doctype html><html lang="id"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Pengaturan &middot; Fuel Genset</title><style>
:root{--bg:#0f1419;--card:#1a2129;--mut:#7d8896;--txt:#e6edf3;--ok:#3fb950;--warn:#d29922;--line:#2a333d}
*{box-sizing:border-box;margin:0;padding:0}
body{background:var(--bg);color:var(--txt);font-family:-apple-system,Segoe UI,Roboto,sans-serif;padding:16px;max-width:680px;margin:auto}
header{display:flex;align-items:center;justify-content:space-between;margin-bottom:16px}
h1{font-size:18px;font-weight:600}h2{font-size:13px;color:var(--mut);text-transform:uppercase;letter-spacing:.5px;margin-bottom:10px}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:16px;margin-bottom:14px}
.sub{color:var(--mut);font-size:13px}.warn{color:var(--warn)}
.set{display:flex;gap:10px;align-items:center;flex-wrap:wrap;margin-bottom:8px}
label.l{color:var(--mut);font-size:13px;width:160px}
input{font:inherit;width:90px;padding:8px 10px;border-radius:8px;border:1px solid var(--line);background:#0d1117;color:var(--txt)}
button{font:inherit;font-weight:600;padding:8px 16px;border-radius:8px;border:none;background:var(--ok);color:#06210e;cursor:pointer}
button.sec{background:#1a2129;border:1px solid var(--line);color:var(--txt)}
button:active{opacity:.8}
a.lnk{font-size:13px;color:var(--mut);text-decoration:none}
a.lnk.g{color:var(--ok)}
footer{text-align:center;color:var(--mut);font-size:11px;margin-top:18px}
</style></head><body>
<header><h1>&#9881; Pengaturan</h1><a class="lnk" href="/">&larr; Dashboard</a></header>

<div class="card"><h2>Modbus</h2>
<div class="set"><label class="l">Slave ID (1&ndash;247)</label>
<input id="sid" type="number" min="1" max="247" step="1">
<button id="save">Simpan</button><span id="smsg" class="sub"></span></div>
<p class="sub">Perubahan langsung aktif tanpa reboot &amp; tersimpan di EEPROM.</p></div>

<div class="card"><h2>Kalibrasi Sensor ToF</h2>
<p class="sub" style="margin-bottom:12px">Jarak live VL53L0X: <b id="dlive" style="color:var(--txt)">--</b> mm</p>

<div class="set"><label class="l">Tinggi tangki (mm)</label>
<input id="h" type="number" min="50" max="2000" step="1"></div>

<div class="set"><label class="l">Sensor offset (mm)</label>
<input id="off" type="number" min="20" max="500" step="1">
<button class="sec" id="cap">Tangkap</button></div>

<p class="sub" style="margin:8px 0 12px">
<b>Cara kalibrasi:</b> Isi tangki hingga penuh, lalu klik <b>Tangkap</b> untuk merekam jarak saat itu sebagai offset sensor. Masukkan tinggi kolom BBM (mm). Klik <b>Simpan Kalibrasi</b>.</p>
<p class="sub warn" style="margin-bottom:12px">&#9888; Jarak minimum VL53L0X &asymp;30&ndash;50 mm. Offset harus &ge;20 mm.</p>

<div class="set"><button id="csave">Simpan Kalibrasi</button><span id="cmsg" class="sub"></span></div>
<p class="sub" style="margin-top:8px">Aktif langsung &amp; tersimpan di EEPROM.</p></div>

<div class="card"><h2>Firmware (OTA)</h2>
<p class="sub" style="margin-bottom:10px">Perbarui firmware tanpa kabel: unggah berkas <b>.bin</b> hasil build. Slave ID &amp; kalibrasi tetap aman. Jangan matikan daya saat proses berlangsung.</p>
<a class="lnk g" href="/update">&rarr; Buka Web Updater</a></div>

<footer>Halaman terproteksi &middot; 192.168.4.1/setup</footer>
<script>
let $=id=>document.getElementById(id);
async function load(){try{let d=await(await fetch('/api/data')).json();$('sid').value=d.id;}catch(e){}}
async function loadCal(){try{let c=await(await fetch('/api/cal')).json();$('h').value=c.h;$('off').value=c.off;}catch(e){}}
async function live(){try{let d=await(await fetch('/api/data')).json();$('dlive').textContent=d.tof?d.dist:'--';}catch(e){}}
$('save').onclick=async()=>{let val=parseInt($('sid').value);
if(!(val>=1&&val<=247)){$('smsg').textContent='ID harus 1-247';return}
$('smsg').textContent='menyimpan...';
try{let r=await(await fetch('/api/setid?id='+val)).json();
$('smsg').textContent=r.ok?('tersimpan: ID '+r.id):('gagal: '+(r.err||''));}catch(e){$('smsg').textContent='error koneksi'}};
$('cap').onclick=async()=>{try{let d=await(await fetch('/api/data')).json();
if(d.tof)$('off').value=d.dist;else $('cmsg').textContent='sensor tidak aktif';}catch(e){}};
$('csave').onclick=async()=>{let h=parseInt($('h').value),off=parseInt($('off').value);
if(!(h>=50&&h<=2000)){$('cmsg').textContent='tinggi 50-2000mm';return}
if(!(off>=20&&off<=500)){$('cmsg').textContent='offset 20-500mm';return}
$('cmsg').textContent='menyimpan...';
try{let r=await(await fetch('/api/calsave?h='+h+'&off='+off)).json();
$('cmsg').textContent=r.ok?'tersimpan':('gagal: '+(r.err||''));}catch(e){$('cmsg').textContent='error koneksi'}};
load();loadCal();live();setInterval(live,1500);
</script></body></html>)HTML";

#else  // ─── Halaman /setup – build mock ─────────────────────────────

static const char PAGE_SETUP[] PROGMEM = R"HTML(<!doctype html><html lang="id"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Pengaturan &middot; Fuel Genset</title><style>
:root{--bg:#0f1419;--card:#1a2129;--mut:#7d8896;--txt:#e6edf3;--ok:#3fb950;--warn:#d29922;--line:#2a333d}
*{box-sizing:border-box;margin:0;padding:0}
body{background:var(--bg);color:var(--txt);font-family:-apple-system,Segoe UI,Roboto,sans-serif;padding:16px;max-width:680px;margin:auto}
header{display:flex;align-items:center;justify-content:space-between;margin-bottom:16px}
h1{font-size:18px;font-weight:600}h2{font-size:13px;color:var(--mut);text-transform:uppercase;letter-spacing:.5px;margin-bottom:10px}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:16px;margin-bottom:14px}
.sub{color:var(--mut);font-size:13px}.warn{color:var(--warn)}
.set{display:flex;gap:10px;align-items:center;flex-wrap:wrap}
input{font:inherit;width:90px;padding:8px 10px;border-radius:8px;border:1px solid var(--line);background:#0d1117;color:var(--txt)}
button{font:inherit;font-weight:600;padding:8px 16px;border-radius:8px;border:none;background:var(--ok);color:#06210e;cursor:pointer}
button:active{opacity:.8}
a.lnk{font-size:13px;color:var(--mut);text-decoration:none}a.lnk.g{color:var(--ok)}
footer{text-align:center;color:var(--mut);font-size:11px;margin-top:18px}
</style></head><body>
<header><h1>&#9881; Pengaturan</h1><a class="lnk" href="/">&larr; Dashboard</a></header>
<div class="card"><h2>Modbus</h2><div class="set">
<label class="sub">Slave ID (1&ndash;247)</label>
<input id="sid" type="number" min="1" max="247" step="1">
<button id="save">Simpan</button><span id="smsg" class="sub"></span></div>
<p class="sub" style="margin-top:12px">Perubahan langsung aktif tanpa reboot &amp; tersimpan di EEPROM.</p></div>
<div class="card"><h2>Kalibrasi Tangki</h2><div class="set">
<label class="sub">Tinggi tangki (mm)</label>
<input id="h" type="number" min="50" max="2000" step="1">
<button id="csave">Simpan</button><span id="cmsg" class="sub"></span></div>
<p class="sub warn" style="margin-top:12px">Level saat ini <b>MOCK (simulasi)</b> &mdash; VL53L0X tidak terdeteksi atau build mock dipilih.</p></div>
<div class="card"><h2>Firmware (OTA)</h2>
<p class="sub" style="margin-bottom:10px">Unggah berkas <b>.bin</b> hasil build. Slave ID &amp; kalibrasi tetap aman.</p>
<a class="lnk g" href="/update">&rarr; Buka Web Updater</a></div>
<footer>Halaman terproteksi &middot; 192.168.4.1/setup</footer>
<script>
let $=id=>document.getElementById(id);
async function load(){try{let d=await(await fetch('/api/data')).json();$('sid').value=d.id;}catch(e){}}
async function loadCal(){try{let c=await(await fetch('/api/cal')).json();$('h').value=c.h;}catch(e){}}
$('save').onclick=async()=>{let val=parseInt($('sid').value);
if(!(val>=1&&val<=247)){$('smsg').textContent='ID harus 1-247';return}
$('smsg').textContent='menyimpan...';
try{let r=await(await fetch('/api/setid?id='+val)).json();
$('smsg').textContent=r.ok?('tersimpan: ID '+r.id):('gagal: '+(r.err||''));}catch(e){$('smsg').textContent='error koneksi'}};
$('csave').onclick=async()=>{let h=parseInt($('h').value);
if(!(h>=50&&h<=2000)){$('cmsg').textContent='tinggi 50-2000mm';return}
$('cmsg').textContent='menyimpan...';
try{let r=await(await fetch('/api/calsave?h='+h)).json();
$('cmsg').textContent=r.ok?'tersimpan':('gagal: '+(r.err||''));}catch(e){$('cmsg').textContent='error koneksi'}};
load();loadCal();
</script></body></html>)HTML";
#endif // SENSOR_TOF

// ─────────────────────────────────────────────────────────────────────
//  HTTP handlers
// ─────────────────────────────────────────────────────────────────────
static bool requireAuth() {
  if (!server.authenticate(SETUP_USER, SETUP_PASS)) {
    server.requestAuthentication();
    return false;
  }
  return true;
}

static void handleRoot() {
  server.send_P(200, "text/html", PAGE_INDEX);
}

static void handleSetup() {
  if (!requireAuth()) return;
  server.send_P(200, "text/html", PAGE_SETUP);
}

static void handleData() {
  char buf[192];
  snprintf(buf, sizeof(buf),
           "{\"temp\":0,\"humid\":0,\"level\":%.1f,\"mm\":%u,"
           "\"dist\":%u,\"up\":%lu,\"dht\":0,\"tof\":%d,"
           "\"ads\":0,\"rs485\":%d,\"mock\":%d,\"id\":%d}",
           rd.levelPct, rd.levelMm,
           rd.distMm, (unsigned long)(millis() / 1000),
           tofOk ? 1 : 0,
           modbusLinkOk ? 1 : 0, (rd.status & ST_MOCK) ? 1 : 0, slaveId);
  server.send(200, "application/json", buf);
}

static void handleLog() {
  String out = "[";
  for (uint8_t i = 0; i < logCount; i++) {
    uint8_t idx = (logHead + i) % LOG_CAPACITY;
    if (i) out += ',';
    out += "{\"t\":"; out += logBuf[idx].t;
    out += ",\"m\":\""; out += logBuf[idx].msg; out += "\"}";
  }
  out += "]";
  server.send(200, "application/json", out);
}

static void handleSetId() {
  if (!requireAuth()) return;
  if (!server.hasArg("id")) {
    server.send(400, "application/json", "{\"ok\":false,\"err\":\"no id\"}");
    return;
  }
  int id = server.arg("id").toInt();
  if (id < MODBUS_ID_MIN || id > MODBUS_ID_MAX) {
    server.send(400, "application/json", "{\"ok\":false,\"err\":\"range 1-247\"}");
    return;
  }
  bool saved = saveSlaveId((uint8_t)id);
  if (saved) {
    slaveId = (uint8_t)id;
    mb.slave(slaveId);
    char m[40]; snprintf(m, sizeof(m), "Slave ID diubah ke %d", id);
    logEvent(m);
  }
  char buf[48];
  snprintf(buf, sizeof(buf), "{\"ok\":%s,\"id\":%d}", saved?"true":"false", slaveId);
  server.send(saved ? 200 : 500, "application/json", buf);
}

// Baca parameter kalibrasi aktif (untuk mengisi form /setup).
static void handleCal() {
  char buf[64];
#if defined(SENSOR_TOF)
  snprintf(buf, sizeof(buf), "{\"h\":%u,\"off\":%u,\"dist\":%u}",
           tankHeightMm, sensorOffsetMm, rd.distMm);
#else
  snprintf(buf, sizeof(buf), "{\"h\":%u}", tankHeightMm);
#endif
  server.send(200, "application/json", buf);
}

// Simpan kalibrasi: TOF -> tinggi + offset; mock -> tinggi saja.
static void handleCalSave() {
  if (!requireAuth()) return;
  if (!server.hasArg("h")) {
    server.send(400, "application/json", "{\"ok\":false,\"err\":\"arg kurang\"}");
    return;
  }
  long h = server.arg("h").toInt();
  if (h < CAL_HEIGHT_MIN_MM || h > CAL_HEIGHT_MAX_MM) {
    server.send(400, "application/json", "{\"ok\":false,\"err\":\"tinggi diluar batas\"}");
    return;
  }
#if defined(SENSOR_TOF)
  long off = server.hasArg("off") ? server.arg("off").toInt() : (long)sensorOffsetMm;
  if (off < CAL_OFFSET_MIN_MM || off > CAL_OFFSET_MAX_MM) {
    server.send(400, "application/json", "{\"ok\":false,\"err\":\"offset diluar batas\"}");
    return;
  }
  bool saved = saveTankAndOffset((uint16_t)h, (uint16_t)off);
  if (saved) {
    char m[48]; snprintf(m, sizeof(m), "Kalibrasi: H=%ldmm Off=%ldmm", h, off);
    logEvent(m);
  }
#else
  bool saved = saveTankHeight((uint16_t)h);
  if (saved) {
    char m[40]; snprintf(m, sizeof(m), "Tinggi tangki: H=%ldmm", h);
    logEvent(m);
  }
#endif
  char buf[32];
  snprintf(buf, sizeof(buf), "{\"ok\":%s}", saved ? "true" : "false");
  server.send(saved ? 200 : 500, "application/json", buf);
}

// ─────────────────────────────────────────────────────────────────────
//  OTA Web Updater (ESP32-C3 – form + handler manual)
// ─────────────────────────────────────────────────────────────────────
#if defined(USE_OTA) && defined(BOARD_ESP32C3)
static const char PAGE_OTA[] PROGMEM = R"HTML(<!doctype html><html lang="id"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>OTA &middot; Fuel Genset</title><style>
body{background:#0f1419;color:#e6edf3;font-family:-apple-system,Segoe UI,Roboto,sans-serif;padding:16px;max-width:680px;margin:auto}
h1{font-size:18px}.card{background:#1a2129;border:1px solid #2a333d;border-radius:14px;padding:16px;margin-top:14px}
.sub{color:#7d8896;font-size:13px}input{margin-top:10px;color:#e6edf3}
button{font:inherit;font-weight:600;margin-top:12px;padding:8px 16px;border-radius:8px;border:none;background:#3fb950;color:#06210e;cursor:pointer}
a{color:#7d8896;font-size:13px;text-decoration:none}
</style></head><body>
<h1>&#11014; Web Updater (OTA)</h1>
<div class="card"><p class="sub">Pilih berkas firmware <b>.bin</b> hasil build, lalu unggah. Jangan matikan daya saat proses berlangsung. Perangkat reboot otomatis bila sukses.</p>
<form method="POST" action="/update" enctype="multipart/form-data">
<input type="file" name="firmware" accept=".bin"><br>
<button type="submit">Unggah &amp; Flash</button></form></div>
<p style="margin-top:14px"><a href="/setup">&larr; Pengaturan</a></p>
</body></html>)HTML";

static void handleOtaForm() {
  if (!requireAuth()) return;
  server.send_P(200, "text/html", PAGE_OTA);
}

static void handleOtaFinish() {
  if (!requireAuth()) return;
  bool ok = !Update.hasError();
  server.send(ok ? 200 : 500, "text/plain",
              ok ? "OK - firmware diperbarui, perangkat reboot..." : "GAGAL memperbarui firmware");
  if (ok) { delay(200); ESP.restart(); }
}

static void handleOtaUpload() {
  HTTPUpload &upload = server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    if (!server.authenticate(SETUP_USER, SETUP_PASS)) {
      Serial.println(F("  OTA    : ditolak (auth gagal)"));
      return;
    }
    Serial.printf("  OTA    : mulai unggah %s\n", upload.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize)
      Update.printError(Serial);
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.end(true))
      Serial.printf("  OTA    : selesai (%u byte)\n", (unsigned)upload.totalSize);
    else Update.printError(Serial);
  }
}
#endif // USE_OTA && BOARD_ESP32C3

// ─────────────────────────────────────────────────────────────────────
//  SoftAP + web server
// ─────────────────────────────────────────────────────────────────────
static void setupWeb() {
  WiFi.mode(WIFI_AP);
  bool ok = WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL);
  IPAddress ip = WiFi.softAPIP();

  server.on("/",            handleRoot);
  server.on("/setup",       handleSetup);
  server.on("/api/data",    handleData);
  server.on("/api/log",     handleLog);
  server.on("/api/setid",   handleSetId);
  server.on("/api/cal",     handleCal);
  server.on("/api/calsave", handleCalSave);

#if defined(USE_OTA)
  #if defined(BOARD_ESP8266)
  httpUpdater.setup(&server, OTA_PATH, SETUP_USER, SETUP_PASS);
  #elif defined(BOARD_ESP32C3)
  server.on(OTA_PATH, HTTP_GET,  handleOtaForm);
  server.on(OTA_PATH, HTTP_POST, handleOtaFinish, handleOtaUpload);
  #endif
#endif

  server.onNotFound(handleRoot);
  server.begin();

  Serial.printf("  SoftAP : %s  pass:%s  http://%s\n",
                AP_SSID, ok ? AP_PASS : "(GAGAL)", ip.toString().c_str());
}

// ─────────────────────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(50);
  Serial.println();
  Serial.println(F("==================================================="));
  Serial.printf("  %s  v%s\n", FW_NAME, FW_VERSION);
#if defined(BOARD_ESP32C3)
  Serial.println(F("  Board  : ESP32-C3 Supermini"));
#else
  Serial.println(F("  Board  : NodeMCU ESP8266"));
#endif
#if defined(SENSOR_TOF)
  Serial.println(F("  Sensor : VL53L0X ToF (I2C)"));
#else
  Serial.println(F("  Sensor : MOCK (simulasi)"));
#endif
  Serial.println(F("  Modbus RTU Slave + LCD 16x2 + Web SoftAP"));
  Serial.println(F("==================================================="));

  // LCD + Wire.begin (Wire harus sudah up sebelum setupTOF)
  setupDisplay();

  // Muat pengaturan dari EEPROM (sebelum setupTOF agar offset siap)
  loadSettings();

#if defined(SENSOR_TOF)
  // VL53L0X berbagi I2C bus dengan LCD (Wire sudah diinit di setupDisplay)
  setupTOF();
#endif

  // RS485
#if defined(BOARD_ESP8266)
  rs485.begin(MODBUS_BAUD, SWSERIAL_8N1);
#elif defined(BOARD_ESP32C3)
  rs485.begin(MODBUS_BAUD, SERIAL_8N1, PIN_RS485_RX, PIN_RS485_TX);
#endif

  // Modbus RTU slave
  // PIN_RS485_DE: library set HIGH sebelum transmit, LOW setelah selesai
  mb.begin(&rs485, PIN_RS485_DE);
  mb.slave(slaveId);
  for (uint16_t i = 0; i < HREG_COUNT; i++) mb.addHreg(i, 0);
  mb.onGetHreg(0, onModbusRead, HREG_COUNT);   // heartbeat pasif

  // Register firmware (konstan, diisi sekali)
  mb.Hreg(HREG_FW_VER,   (FW_VER_MAJOR << 8) | FW_VER_MINOR);
  mb.Hreg(HREG_FW_PATCH, FW_VER_PATCH);

  setupWeb();

  Serial.printf("  RS485  : RO=GPIO%d DI=GPIO%d DE/RE=GPIO%d  %d 8N1\n",
                PIN_RS485_RX, PIN_RS485_TX, PIN_RS485_DE, MODBUS_BAUD);
  Serial.printf("  Modbus : Slave ID %d, Hreg 0..%d\n",
                slaveId, HREG_COUNT - 1);
  Serial.println(F("  Peta register Modbus:"));
  Serial.println(F("   0=Suhu(x10C) 1=RH(x10%) 2=Level(x10%) 3=Tinggi(mm)"));
  Serial.println(F("   4=VoltMV(0)  5=Heartbeat(s) 6=Status 7=FwVer 8=FwPatch"));
  Serial.println(F("   9=Jarak ToF mentah (mm)"));
  Serial.println(F("  Bit status: 0=DHT_OK 2=TOF_OK 3=MOCK"));
  Serial.println(F("---------------------------------------------------"));

  logEvent("Sistem dimulai");
#if defined(SENSOR_TOF)
  logEvent(tofPresent ? "VL53L0X OK" : "VL53L0X mock");
#else
  logEvent("Level: MOCK (simulasi)");
#endif
}

// ─────────────────────────────────────────────────────────────────────
//  LOOP – cooperative scheduler, tanpa delay()
// ─────────────────────────────────────────────────────────────────────
void loop() {
  uint32_t now = millis();

  // 1) Protokol Modbus + web server – dipanggil tiap iterasi
  mb.task();
  server.handleClient();

  // 2) Baca sensor non-blocking
#if defined(SENSOR_TOF)
  if (due(tTof, now)) readTOF(now);
#endif

  // 3) Perbarui mock (bila sensor tidak aktif) + status + publish Modbus
  if (due(tMock, now)) {
    updateMock();
    updateStatus();
    checkEvents();
    publishToModbus();
  }

  // 4) Log serial berkala
  if (due(tLog, now)) printLog();

  // 5) Perbarui LCD berkala
  if (due(tDisp, now)) renderDisplay();

  yield();
}
