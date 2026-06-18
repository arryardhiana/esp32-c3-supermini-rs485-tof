#pragma once
// =====================================================================
//  config.h  –  Fuel Sensor Genset (VL53L0X ToF + Modbus RTU)
//  Semua konstanta yang dapat disesuaikan tanpa mengubah main.cpp.
// =====================================================================

// --- Firmware ---
#define FW_NAME        "Fuel Sensor Genset"
#define FW_VERSION     "1.0.0"
#define FW_VER_MAJOR   1
#define FW_VER_MINOR   0
#define FW_VER_PATCH   0

// --- Pin assignment ---
//  MAX485 4-pin: RO→RX, DI→TX, DE+RE dihubungkan ke satu GPIO (DE_RE).
//  Saat transmit: DE_RE = HIGH (driver aktif, receiver nonaktif)
//  Saat terima  : DE_RE = LOW  (driver nonaktif, receiver aktif)
//  Di modul breakout, DE dan RE biasanya bisa di-jumper menjadi satu pin.
//
//  Skema koneksi MAX485 ↔ MCU:
//   MAX485 pin 1 (RO)  → PIN_RS485_RX  (data masuk dari bus ke MCU)
//   MAX485 pin 4 (DI)  → PIN_RS485_TX  (data keluar dari MCU ke bus)
//   MAX485 pin 2 (RE)  ┐
//   MAX485 pin 3 (DE)  ┘→ PIN_RS485_DE (arah TX/RX, dikendalikan library)
//   MAX485 pin 5 (GND) → GND
//   MAX485 pin 8 (VCC) → 3.3V
//   MAX485 pin 6 (A)   → bus A (jalur diferensial +)
//   MAX485 pin 7 (B)   → bus B (jalur diferensial -)

#if defined(BOARD_ESP32C3)
  #define PIN_I2C_SDA    8   // SDA – VL53L0X + LCD berbagi bus
  #define PIN_I2C_SCL    9   // SCL
  #define PIN_RS485_RX  20   // → MAX485 pin 1 (RO)
  #define PIN_RS485_TX  21   // → MAX485 pin 4 (DI)
  #define PIN_RS485_DE  10   // → MAX485 pin 2+3 (RE+DE dijumper jadi satu)
  #define PIN_DHT        3   // DATA DHT22 (bila USE_DHT)
#elif defined(BOARD_ESP8266)
  #define PIN_I2C_SDA    4   // D2
  #define PIN_I2C_SCL    5   // D1
  #define PIN_RS485_RX  12   // D6 → MAX485 pin 1 (RO)
  #define PIN_RS485_TX  13   // D7 → MAX485 pin 4 (DI)
  #define PIN_RS485_DE  15   // D8 → MAX485 pin 2+3 (RE+DE)
                             //      GPIO15 punya pull-down onboard → LOW saat boot
                             //      = receive mode secara default ✓
  #define PIN_DHT       14   // D5
#endif

#define I2C_CLOCK_HZ  100000L   // 100 kHz – aman untuk kabel panjang

// --- LCD 16x2 I2C ---
#define LCD_ADDR  0x27   // coba 0x3F bila 0x27 tidak merespons
#define LCD_COLS  16
#define LCD_ROWS   2

// --- VL53L0X Time-of-Flight (hanya bila SENSOR_TOF) ---
// Sensor dipasang di ATAS tangki menghadap ke bawah.
// Jarak yang diukur = jarak sensor ke permukaan BBM.
// Level BBM = tinggi_tangki - (jarak_terukur - sensor_offset)
//
// PERHATIAN: Jarak minimum VL53L0X ~30-50 mm. Pasang sensor minimal
// 50 mm di atas permukaan BBM saat tangki penuh (sensor_offset >= 50).

#define TOF_TIMEOUT_MS         500    // setTimeout library (ms per konversi)
#define TOF_SENSOR_TIMEOUT_MS 3000    // deteksi "sensor lepas" (ms tanpa bacaan valid)
#define TOF_INTERVAL_MS        100    // interval baca di loop (ms)
#define TOF_TIMING_BUDGET_US  33000   // budget konversi: 33ms cepat, 66ms presisi
                                      // 200ms sangat presisi – jangan < 20ms
#define TOF_LONG_RANGE          0     // 0=standar (~1.2m), 1=mode jauh (~2m, akurasi turun)
#define TOF_FILTER_SIZE         5     // jendela median filter (ganjil, 3..9)
#define TOF_DIST_MIN_MM        30     // plausibility: abaikan < ini (blind spot sensor)
#define TOF_DIST_MAX_MM      2000     // plausibility: abaikan > ini

// --- Tangki solar ---
#define TANK_HEIGHT_MM       500     // tinggi kolom BBM default (mm); ubah via web
#define TOF_SENSOR_OFFSET_MM  50     // jarak sensor ke BBM saat tangki PENUH (mm)

#define CAL_HEIGHT_MIN_MM     50     // validasi tinggi tangki
#define CAL_HEIGHT_MAX_MM   2000
#define CAL_OFFSET_MIN_MM     20     // validasi sensor offset (>= blind spot ~30mm,
#define CAL_OFFSET_MAX_MM    500     //  beri margin aman)

// --- Modbus RTU ---
#define MODBUS_BAUD             9600
#define MODBUS_SLAVE_ID            1   // default; ubah via web
#define MODBUS_ID_MIN              1
#define MODBUS_ID_MAX            247
#define MODBUS_LINK_TIMEOUT_MS 10000   // setelah ini link dianggap terputus

// --- Holding Register map (APPEND-ONLY – master lama tetap kompatibel) ---
#define HREG_TEMP       0   // suhu        x10 degC  (DHT22; 0 bila tak terpasang)
#define HREG_HUMID      1   // kelembaban  x10 %RH   (DHT22; 0 bila tak terpasang)
#define HREG_LEVEL_PCT  2   // level BBM   x10 %
#define HREG_LEVEL_MM   3   // level BBM   mm
#define HREG_VOLT_MV    4   // tegangan    mV  (selalu 0 pada build TOF)
#define HREG_HEARTBEAT  5   // uptime      detik
#define HREG_STATUS     6   // bit flags (lihat ST_*)
#define HREG_FW_VER     7   // major<<8 | minor
#define HREG_FW_PATCH   8   // patch
#define HREG_DIST_MM    9   // jarak ToF mentah mm (0 pada build mock)
#define HREG_COUNT     10

// --- Status bit flags ---
#define ST_DHT_OK  0x01   // DHT22 terhubung & data valid
#define ST_ADS_OK  0x02   // reserved (selalu 0 pada build TOF)
#define ST_TOF_OK  0x04   // VL53L0X terhubung & data valid
#define ST_MOCK    0x08   // data level = simulasi

// --- DHT22 ---
#define DHT_TIMEOUT_MS  5000   // toleransi tanpa bacaan = sensor dianggap lepas

// --- WiFi SoftAP ---
#define AP_SSID     "FuelGenset"
#define AP_PASS     "genset1234"
#define AP_CHANNEL   1

// --- Web auth (Basic Auth, dienkripsi oleh WPA2) ---
#define SETUP_USER  "admin"
#define SETUP_PASS  "admin123"

// --- OTA firmware ---
#define OTA_PATH    "/update"

// --- EEPROM layout (byte map) ---
//  0      EEPROM_MAGIC    (0xA5)
//  1      slave_id        uint8_t
//  2-3    padding
//  4      EEPROM_CAL_MAGIC (0xC7)
//  5-6    tank_height_mm  uint16_t
//  7-8    sensor_offset_mm uint16_t  (0 pada build mock)
//  9-63   reserved
#define EEPROM_SIZE        64
#define EEPROM_MAGIC       0xA5
#define EEPROM_CAL_MAGIC   0xC7

#define EE_ADDR_MAGIC      0
#define EE_ADDR_SLAVEID    1
#define EE_ADDR_CAL_MAGIC  4
#define EE_ADDR_CAL_H      5   // uint16_t
#define EE_ADDR_CAL_OFF    7   // uint16_t sensor offset mm

// --- Ring-buffer log aktivitas ---
#define LOG_CAPACITY  16
