# Fuel Sensor Genset – VL53L0X ToF Level Sensor

Firmware ESP untuk sensor level bahan bakar (solar) genset menggunakan **VL53L0X** laser Time-of-Flight. Data dikirim via **Modbus RTU RS485** ke master SCADA/PLC, ditampilkan di **LCD 16x2**, dan dapat dipantau melalui **web dashboard** (SoftAP).

---

## Cara Kerja

Sensor VL53L0X dipasang di **atas tangki menghadap ke bawah**. Sensor mengukur jarak ke permukaan BBM. Firmware mengkonversi jarak ke level persen dan milimeter:

```
level_mm  = tank_height - max(0, jarak_terukur - sensor_offset)
level_pct = level_mm / tank_height × 100%
```

| Parameter | Penjelasan |
|---|---|
| `tank_height` | Tinggi kolom BBM total (mm) |
| `sensor_offset` | Jarak dari sensor ke permukaan BBM **saat tangki penuh** (mm) |
| `jarak_terukur` | Pembacaan mentah VL53L0X (mm) |

> **Catatan:** VL53L0X memiliki blind spot ~30–50 mm. Pasang sensor **minimal 50 mm** di atas permukaan BBM saat tangki penuh.

---

## Komponen Hardware

| Komponen | Keterangan |
|---|---|
| ESP32-C3 Supermini atau NodeMCU ESP8266 | MCU utama |
| VL53L0X | Sensor jarak laser ToF (I2C) |
| Modul MAX485 4-pin (DE/RE terpisah) | Transceiver RS485 |
| LCD 16x2 + I2C backpack (PCF8574) | Tampilan lokal |
| DHT22 *(opsional)* | Sensor suhu & kelembaban |

---

## Diagram Koneksi

### RS485 – MAX485 (4-pin dengan DE/RE)

MAX485 memiliki 4 pin kontrol: **DI, DE, RE, RO**. Pin **DE dan RE dihubungkan menjadi satu** (jumper atau kawat), dikendalikan satu GPIO untuk arah transmisi.

```
MCU                          MAX485 Module
────────────────────────     ─────────────────────────────
GPIO RX  ──────────────────► pin 1 (RO)   Receiver Output
GPIO TX  ──────────────────► pin 4 (DI)   Driver Input
GPIO DE  ──────────────────► pin 3 (DE) ┐ (jumper DE+RE)
                          └──► pin 2 (RE)┘
GND      ──────────────────► pin 5 (GND)
3.3V     ──────────────────► pin 8 (VCC)

RS485 Bus                    MAX485 Module
─────────────────────────    ─────────────────────────────
Jalur A (+) ◄──────────────  pin 6 (A)
Jalur B (-) ◄──────────────  pin 7 (B)
```

> **DE + RE dijumper:** Saat HIGH → driver aktif (transmit). Saat LOW → receiver aktif (terima). Library Modbus mengelola pin ini otomatis.

### Pin Assignment per Board

#### ESP32-C3 Supermini

| Fungsi | GPIO | Keterangan |
|---|---|---|
| I2C SDA | **8** | VL53L0X + LCD (berbagi bus) |
| I2C SCL | **9** | VL53L0X + LCD (berbagi bus) |
| RS485 RO | **20** | MAX485 pin 1 |
| RS485 DI | **21** | MAX485 pin 4 |
| RS485 DE/RE | **10** | MAX485 pin 2+3 (dijumper) |
| DHT22 | **3** | opsional |

#### NodeMCU ESP8266

| Fungsi | GPIO | Label | Keterangan |
|---|---|---|---|
| I2C SDA | **4** | D2 | VL53L0X + LCD |
| I2C SCL | **5** | D1 | VL53L0X + LCD |
| RS485 RO | **12** | D6 | MAX485 pin 1 |
| RS485 DI | **13** | D7 | MAX485 pin 4 |
| RS485 DE/RE | **15** | D8 | MAX485 pin 2+3; pull-down onboard → LOW saat boot = receive mode ✓ |
| DHT22 | **14** | D5 | opsional |

### I2C Bus (VL53L0X + LCD)

```
MCU SDA ─────┬────────── VL53L0X SDA
             └────────── LCD SDA (backpack PCF8574)
MCU SCL ─────┬────────── VL53L0X SCL
             └────────── LCD SCL

Alamat I2C:
  VL53L0X : 0x29  (tidak dapat diubah tanpa pin XSHUT)
  LCD      : 0x27  (atau 0x3F – ganti LCD_ADDR di config.h)
```

---

## Build & Upload

### Prasyarat

- [PlatformIO](https://platformio.org/) (CLI atau VS Code extension)
- Library diunduh otomatis dari `platformio.ini`

### Build Targets

| Environment | Board | Sensor |
|---|---|---|
| `esp32c3_tof` | ESP32-C3 Supermini | VL53L0X *(default)* |
| `esp32c3_mock` | ESP32-C3 Supermini | Simulasi (tanpa sensor) |
| `esp8266_tof` | NodeMCU ESP8266 | VL53L0X |
| `esp8266_mock` | NodeMCU ESP8266 | Simulasi |

```bash
# Build + upload ke ESP32-C3 dengan VL53L0X
pio run -e esp32c3_tof -t upload

# Monitor serial
pio device monitor -b 115200

# Build semua target
pio run
```

---

## Web Dashboard

Hubungkan ke WiFi **`FuelGenset`** (password: `genset1234`), buka `http://192.168.4.1`.

| URL | Keterangan | Auth |
|---|---|---|
| `/` | Dashboard utama (live update 1.5s) | — |
| `/setup` | Pengaturan: Slave ID, kalibrasi | admin / admin123 |
| `/update` | OTA firmware update | admin / admin123 |
| `/api/data` | JSON data sensor | — |
| `/api/log` | JSON log aktivitas | — |
| `/api/cal` | JSON parameter kalibrasi | — |

---

## Kalibrasi Sensor (via Web)

1. Buka `http://192.168.4.1/setup`
2. **Isi tangki penuh**
3. Klik tombol **Tangkap** → merekam jarak VL53L0X saat itu sebagai `sensor_offset`
4. Masukkan **tinggi tangki** (mm) = panjang kolom BBM dari dasar ke atas
5. Klik **Simpan Kalibrasi** → tersimpan ke EEPROM, aktif langsung tanpa reboot

---

## Modbus RTU

| Parameter | Nilai |
|---|---|
| Baud rate | 9600 |
| Format | 8N1 |
| Mode | RTU Slave |
| Slave ID default | 1 (ubah via web) |

### Peta Holding Register (Function Code 03/06)

| Register | Nama | Unit | Keterangan |
|---|---|---|---|
| 0 | TEMP | × 10 °C | Suhu DHT22; 0 bila tidak terpasang |
| 1 | HUMID | × 10 %RH | Kelembaban DHT22; 0 bila tidak terpasang |
| 2 | LEVEL_PCT | × 10 % | Level BBM (misal 875 = 87.5%) |
| 3 | LEVEL_MM | mm | Tinggi kolom BBM |
| 4 | VOLT_MV | mV | Selalu 0 pada build VL53L0X |
| 5 | HEARTBEAT | detik | Uptime sejak boot |
| 6 | STATUS | bit flags | Lihat tabel bit di bawah |
| 7 | FW_VER | major<<8\|minor | Versi firmware |
| 8 | FW_PATCH | — | Patch version |
| 9 | DIST_MM | mm | Jarak ToF mentah (untuk debug/kalibrasi) |

### Bit Status Register (Register 6)

| Bit | Mask | Keterangan |
|---|---|---|
| 0 | `0x01` | DHT22 terhubung & data valid |
| 1 | `0x02` | *Reserved* (selalu 0) |
| 2 | `0x04` | VL53L0X terhubung & data valid |
| 3 | `0x08` | Data level = simulasi (MOCK) |

---

## Konfigurasi (`src/config.h`)

Semua konstanta yang umum diubah ada di `src/config.h`:

```c
// Tangki
#define TANK_HEIGHT_MM       500   // default tinggi tangki (mm)
#define TOF_SENSOR_OFFSET_MM  50   // default offset sensor

// Modbus
#define MODBUS_SLAVE_ID        1
#define MODBUS_BAUD         9600

// WiFi
#define AP_SSID   "FuelGenset"
#define AP_PASS   "genset1234"

// Web auth
#define SETUP_USER  "admin"
#define SETUP_PASS  "admin123"

// LCD
#define LCD_ADDR  0x27   // ganti 0x3F bila perlu
```

---

## Troubleshooting

| Gejala | Kemungkinan Penyebab | Solusi |
|---|---|---|
| LCD menampilkan karakter sampah | Kecepatan I2C terlalu tinggi setelah `lcd.init()` | Sudah ditangani di kode – periksa wiring SDA/SCL |
| VL53L0X tidak terdeteksi | Wiring I2C salah / VCC 5V (harus 3.3V) | Periksa pin SDA/SCL; sensor butuh 3.3V |
| Level selalu 0% | `sensor_offset` terlalu besar | Lakukan kalibrasi ulang via web |
| RS485 tidak merespons | DE/RE tidak terhubung | Pastikan pin 2 dan 3 MAX485 dijumper ke GPIO DE |
| Modbus timeout | Baud rate tidak cocok | Pastikan master dan slave sama-sama 9600 8N1 |
| LCD alamat tidak ditemukan | PCF8574 versi lain | Ganti `LCD_ADDR` ke `0x3F` di config.h |
