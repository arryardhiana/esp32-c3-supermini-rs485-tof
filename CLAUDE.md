# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build Commands

```bash
# Build + upload (default: ESP32-C3 + VL53L0X)
pio run -e esp32c3_tof -t upload

# Other targets
pio run -e esp32c3_mock -t upload   # ESP32-C3 tanpa sensor fisik
pio run -e esp8266_tof  -t upload   # NodeMCU ESP8266 + VL53L0X
pio run -e esp8266_mock -t upload   # NodeMCU ESP8266 tanpa sensor fisik

# Compile tanpa upload (cek error)
pio run -e esp32c3_tof

# Monitor serial (115200 baud)
pio device monitor -b 115200

# Build semua target sekaligus
pio run
```

Tidak ada unit test – ini firmware embedded; verifikasi dilakukan dengan hardware nyata atau lewat Modbus Poll + web dashboard di 192.168.4.1.

## Arsitektur

### Satu file, dua board, dua mode sensor

Seluruh logika ada di `src/main.cpp`. Perbedaan antar-board dan antar-mode sensor dikontrol sepenuhnya lewat **build flags** di `platformio.ini`, bukan lewat file terpisah:

| Flag | Efek |
|---|---|
| `BOARD_ESP32C3` / `BOARD_ESP8266` | Pilih tipe Serial RS485 (HardwareSerial vs SoftwareSerial), kelas WebServer, OTA handler |
| `SENSOR_TOF` | Aktifkan VL53L0X; tanpa flag ini → simulasi (mock) |
| `USE_DHT` | Aktifkan DHT22 |
| `USE_OTA` | Aktifkan endpoint OTA |

### Cooperative scheduler (non-blocking)

`loop()` tidak pernah memanggil `delay()`. Semua tugas dijadwalkan dengan struct `Task { last, interval }` dan fungsi `due()`. Urutan prioritas di loop:

1. `mb.task()` + `server.handleClient()` — dipanggil **setiap iterasi**
2. `readDHT()` / `if (due(tTof)) readTOF()` — baca sensor saat interval tiba
3. `if (due(tMock))` — update mock + status + publish Modbus (setiap 1 detik)
4. `if (due(tLog))` — serial log (setiap 2 detik)
5. `if (due(tDisp))` — render LCD (setiap 500 ms)

### VL53L0X – cara kerja non-blocking

`setupTOF()` memanggil `tof.startContinuous(0)` (back-to-back mode, konversi tiap ~33 ms). `readTOF()` dipanggil setiap 100 ms via `tTof`; karena baca lebih lambat dari laju konversi, `readRangeContinuousMillimeters()` selalu menemukan data siap → blocking <1 ms. Jika sensor timeout → `tofOk = false` setelah `TOF_SENSOR_TIMEOUT_MS`. Median filter 5 sampel menolak spike pelampung.

### Alur data level BBM

```
VL53L0X distance (mm)
  → medianFilter()
  → applyLevelFromDistance()         ← level_mm = height - max(0, dist - offset)
  → rd.levelMm / rd.levelPct
  → publishToModbus()                ← update holding register 0..9
  → renderDisplay()                  ← LCD bar level
  → handleData() /api/data JSON      ← web dashboard
```

Saat `tofPresent = false` (sensor tidak terdeteksi saat boot), `updateMock()` mengisi `rd` dengan data sawtooth simulasi.

### EEPROM – dua blok terpisah

- **Blok 0** (magic `0xA5`, addr 0–1): slave ID Modbus
- **Blok 1** (magic `0xC7`, addr 4–8): kalibrasi — `tank_height_mm` (uint16, addr 5) + `sensor_offset_mm` (uint16, addr 7)

Magic byte terpisah memungkinkan satu blok tersimpan tanpa yang lain. Nilai diterapkan live tanpa reboot setelah `saveSlaveId()` / `saveTankAndOffset()`.

### Modbus register map – APPEND-ONLY

Register **tidak boleh digeser atau dihapus** agar master Modbus lama tetap kompatibel. Register baru selalu ditambahkan di akhir (saat ini reg 9 = `HREG_DIST_MM`). Semua definisi ada di `src/config.h` blok `HREG_*`.

### Halaman web – embedded PROGMEM

Tiga halaman HTML disimpan sebagai string literal `R"HTML(...)HTML"` di PROGMEM:
- `PAGE_INDEX` — dashboard (satu untuk semua build)
- `PAGE_SETUP` — dikompilasi dalam **dua varian** via `#if defined(SENSOR_TOF)`: TOF (form tinggi + offset + tombol Tangkap) vs mock (form tinggi saja)
- `PAGE_OTA` — hanya di-compile untuk `USE_OTA && BOARD_ESP32C3`; ESP8266 pakai `ESP8266HTTPUpdateServer` bawaan

### Yang harus diperhatikan saat modifikasi

- **Tambah register baru**: tambahkan `#define HREG_xxx` di config.h, naikkan `HREG_COUNT`, tambahkan `mb.addHreg()` dan `mb.Hreg()` di `publishToModbus()`.
- **Ganti pin**: ubah hanya di `config.h` — `PIN_RS485_DE` dipakai `mb.begin(&rs485, PIN_RS485_DE)` untuk kontrol arah TX/RX MAX485.
- **Aktifkan long-range VL53L0X**: set `TOF_LONG_RANGE 1` di config.h; firmware akan set VCSEL periods + signal rate limit secara otomatis di `setupTOF()`.
- **Wire.begin** dipanggil di `setupDisplay()`. `setupTOF()` bergantung pada ini — urutan di `setup()` **tidak boleh dibalik**.
