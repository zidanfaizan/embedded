# Guitar Tuner ESP32

Firmware tuner gitar untuk ESP32-WROOM-32 DevKit, INMP441, OLED SSD1306 I²C 128 × 64, dan tiga tombol. Proyek memakai Arduino dan PlatformIO dengan board `esp32dev`.

## Upload dari VS Code

1. Buka folder proyek ini di VS Code dan sambungkan ESP32 dengan kabel USB data.
2. Buka Command Palette dengan **Ctrl+Shift+P**, pilih **Tasks: Run Task**, lalu **Tuner ESP32: Upload**. Task tersebut sekaligus menjalankan build. **Ctrl+Shift+B** menjalankan build saja.
3. Jalankan **Tuner ESP32: Serial Monitor** untuk melihat diagnostik pada 115200 baud. Tutup monitor sebelum upload ulang agar port COM tersedia.

Task VS Code menggunakan PlatformIO Core di folder profil Windows. Jika ada lebih dari satu port serial dan deteksi otomatis memilih port yang keliru, isi `upload_port` dan `monitor_port` di `platformio.ini` dengan port ESP32 dari Device Manager. Jika upload berhenti di `Connecting...`, coba tahan **BOOT** saat itu dan lepaskan begitu proses penulisan mulai.

## Pemetaan kabel

| Modul | Pin modul | Pin ESP32 |
|---|---|---|
| OLED SSD1306 | SDA / SCL | GPIO 21 / GPIO 22 |
| INMP441 | SCK / WS / SD | GPIO 26 / GPIO 25 / GPIO 33 |
| INMP441 | L/R | GND (kanal kiri) |
| Tombol sebelumnya | Kontak ke GPIO / GND | GPIO 14 / GND |
| Tombol berikutnya | Kontak ke GPIO / GND | GPIO 27 / GND |
| Tombol OK | Kontak ke GPIO / GND | GPIO 32 / GND |

Gunakan 3V3 untuk INMP441 dan OLED yang mendukung 3,3 V. Satukan GND semua modul. Penetapan GPIO ada di `include/pins.h`. Firmware mencoba alamat OLED 0x3C dan 0x3D.

## Cara menyetel

- Saat menyala, tekan tombol GPIO 14 atau 27 untuk memilih **Standard**, **Drop D**, **Drop C**, atau **DADGAD**. Tekan **OK** untuk masuk ke layar senar.
- Tekan GPIO 14 atau 27 untuk memilih senar 6 sampai 1. Petik satu senar terbuka dan lihat Hz, cents, dan status. Tekan **OK** untuk kembali memilih preset.
- **FLAT** berarti frekuensi rendah, **SHARP** berarti frekuensi tinggi, dan **IN TUNE** berarti selisih berada dalam ±5 cents.

## Pemeriksaan pada alat

Log `[Audio]` melaporkan blok I²S dan jumlah blok yang terlewat. Log `[Pitch]` melaporkan RMS, kandidat frekuensi, kualitas YIN, dan hasil stabil. Log `[UI]` menampilkan preset, senar, target, hasil, dan status OLED.

Cabang audio memakai dua buffer dan antrean indeks agar pengambilan dan pemrosesan tidak memakai buffer yang sama secara bersamaan. Pitch diperkirakan dengan YIN dari blok 4096 sampel pada 16 kHz dan ditampilkan setelah dua blok berurutan menghasilkan nilai yang berdekatan. Pengujian fisik dapat dimulai dengan enam senar Standard, dilanjutkan dengan D2 dan C2 serta perbandingan terhadap tuner referensi.
