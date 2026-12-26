# Hybrid Multi-Tuning Guitar Tuner (ESP32 + FreeRTOS)

Firmware **Hybrid Multi-Tuning Guitar Tuner** berbasis **ESP32** dan **FreeRTOS** menggunakan dua sensor input (**mikrofon I²S INMP441** + **sensor getaran Piezo analog**), layar **OLED SSD1306 0,96" I²C (128 × 64)**, **tiga push button**, dan **buzzer aktif** sebagai notifikasi `IN TUNE`.

## Fitur Utama

- **Dual-Sensor Hybrid Pitch Detection (Algoritma YIN 50–430 Hz):**
  - **INMP441 (I²S, 16 kHz / 4096 sampel = 256 ms):** menangkap suara petikan gitar melalui udara.
  - **Sensor Piezo Analog (ADC1 GPIO 34, 4 kHz / 1024 sampel = 256 ms via `esp_timer`):** menangkap getaran fisik langsung dari bodi/headstock gitar.
  - **Fusi Berbasis Kepercayaan Sinyal:** kedua sensor dihitung dan divalidasi kestabilannya secara terpisah. Estimasi hanya digabung (`HYB`) bila keduanya valid dan sepakat (≤ 25 cents), atau otomatis memilih sumber paling stabil (`MIC` / `PZO`) tanpa merata-ratakan buta.
- **4 Preset Multi-Tuning:** `Standard` (`E2 A2 D3 G3 B3 E4`), `Drop D`, `Drop C`, dan `DADGAD`.
- **Notifikasi Buzzer `IN TUNE` + Anti-Feedback:** buzzer aktif berbunyi singkat satu kali (`120 ms`, non-blocking) saat nada berada dalam toleransi **±5 cents** secara stabil ≥ `500 ms`, dilengkapi *anti-feedback mute* agar bunyi buzzer tidak memicu pembacaan palsu pada mikrofon.
- **Arsitektur Multitasking FreeRTOS (Dual-Core ESP32):**
  - `Audio` (*Core 0, Prioritas 3*): akuisisi sampel I²S INMP441 & salinan *double-buffer* ADC Piezo.
  - `Pitch` (*Core 1, Prioritas 1*): pemrosesan DSP YIN untuk kedua sensor & seleksi hybrid.
  - `UI` (*Core 1, Prioritas 2*): tampilan OLED SSD1306, *debouncing* 3 tombol, meteran level sinyal *real-time* `M` & `P`, serta kendali buzzer.

## Pemetaan Pin (ESP32 38-Pin / `esp32dev`)

| Komponen | Pin Modul | Pin ESP32 |
|---|---|---|
| OLED SSD1306 (I²C `0x3C`) | `SDA` / `SCL` | `GPIO 21` / `GPIO 22` |
| Mikrofon INMP441 (I²S) | `SCK` / `WS` / `SD` | `GPIO 26` / `GPIO 25` / `GPIO 33` |
| Mikrofon INMP441 | `L/R` | `GND` (kanal kiri) |
| Sensor Piezo Analog (3-Pin) | `OUT` (`S`) | `GPIO 34` (`ADC1_CH6`, suplai `3V3`) |
| Tombol Sebelumnya (`PREV`) | Kontak tombol | `GPIO 14` ke `GND` (`INPUT_PULLUP`) |
| Tombol Berikutnya (`NEXT`) | Kontak tombol | `GPIO 27` ke `GND` (`INPUT_PULLUP`) |
| Tombol Pilih (`OK`) | Kontak tombol | `GPIO 32` ke `GND` (`INPUT_PULLUP`) |
| Buzzer Aktif (*Active-HIGH*) | `+` (`VCC`/`IO`) / `-` | `GPIO 23` / `GND` |

> **Catatan Keamanan Tegangan:** Gunakan tegangan **`3V3`** (bukan `5V`) untuk modul sensor Piezo, INMP441, dan OLED agar sinyal analog yang masuk ke `GPIO 34` tetap aman dalam batas tegangan ADC ESP32 (`0 – 3,3 V`).

## Struktur Proyek

```text
├── include/
│   ├── pins.h        # Definisi seluruh pin GPIO ESP32
│   └── pitch.h       # Konstanta sampling & antarmuka deteksi frekuensi YIN
├── src/
│   ├── main.cpp      # Task FreeRTOS (Audio, Pitch, UI), fusi hybrid, OLED & buzzer
│   └── pitch.cpp     # Implementasi DSP algoritma YIN + interpolasi parabolik
└── platformio.ini    # Konfigurasi board esp32dev & library Adafruit SSD1306/GFX
```

## Build & Upload (PlatformIO)

1. Buka folder proyek ini di **VS Code** (dengan ekstensi PlatformIO) dan hubungkan ESP32 melalui USB.
2. Untuk kompilasi dan upload:
   - Melalui VS Code Command Palette (**Ctrl+Shift+P**): pilih **Tasks: Run Task** → **Tuner ESP32: Upload**, atau
   - Melalui terminal PlatformIO:
     ```bash
     pio run -t upload
     pio device monitor -b 115200
     ```
3. Tutup Serial Monitor sebelum melakukan upload ulang agar port serial (`COM`) tidak terkunci.

## Indikator pada Layar OLED

- **`MIC` / `PZO` / `HYB`** (kanan atas): sumber sensor aktif yang sedang dipakai menentukan frekuensi.
- **Meteran `M` & `P`** (kanan bawah): bar level sinyal *real-time* mikrofon (`M`) dan piezo (`P`); kotak huruf berubah putih penuh saat sensor berhasil mengunci nada.
- **`FLAT` / `SHARP` / `* IN TUNE *`**: status ketepatan nada terhadap target beserta simpangan *cents* dan jarum penunjuk (`±50 cents`).
