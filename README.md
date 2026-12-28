# UAV Flight Controller — Rocket Glider

Program kendali penerbangan UAV/Rocket Glider berbasis ESP32. Program ini menggunakan sensor BNO055 dan BMP280 untuk membaca orientasi, percepatan, tekanan udara, serta memperkirakan kondisi penerbangan.

Sistem ini dikembangkan sebagai bagian dari pembelajaran dan pengembangan teknologi embedded system, sensor fusion, dan sistem kendali penerbangan.

---

## Daftar Isi

- [Fitur Utama](#fitur-utama)
- [Arsitektur Sistem](#arsitektur-sistem)
- [Struktur File](#struktur-file)
- [Kebutuhan Hardware](#kebutuhan-hardware)
- [Konfigurasi Pin](#konfigurasi-pin)
- [Instalasi](#instalasi)
- [Alur Kerja Program](#alur-kerja-program)
- [Status Penerbangan](#status-penerbangan)
- [Kalibrasi Sensor](#kalibrasi-sensor)
- [Monitoring Serial](#monitoring-serial)
- [Pengaturan Program](#pengaturan-program)
- [Troubleshooting](#troubleshooting)
- [Pengembangan Selanjutnya](#pengembangan-selanjutnya)

---

## Fitur Utama

| Fitur | Keterangan |
|---|---|
| Pembacaan Orientasi | Menggunakan BNO055 untuk membaca orientasi UAV |
| Quaternion | Menggunakan quaternion untuk merepresentasikan orientasi |
| Sensor Fusion | Menggabungkan data dari BNO055 dan BMP280 |
| Extended Kalman Filter | Digunakan untuk memperkirakan ketinggian |
| Filter Sensor | Mengurangi noise pada pembacaan sensor |
| Kalibrasi Otomatis | Mengatur nilai awal dan referensi sensor |
| Flight State Machine | Mengatur status penerbangan berdasarkan kondisi UAV |
| PID Controller | Sistem kendali untuk mengatur orientasi |
| Elevon Mixing | Mengatur keluaran dua servo |
| Serial Dashboard | Menampilkan data sensor secara langsung |
| Mounting Calibration | Mengoreksi perbedaan posisi pemasangan sensor |

---

## Arsitektur Sistem

Sistem dibagi menjadi beberapa bagian agar program lebih mudah dikembangkan dan diperbaiki.

```text
                 ESP32 FLIGHT CONTROLLER
                            |
              +-------------+-------------+
              |                           |
           BNO055                      BMP280
           (I2C)                        (I2C)
              |                           |
              +-------------+-------------+
                            |
                       SENSOR LAYER
                            |
                      FILTER PROCESSING
                      - Moving Average
                      - Kalman Filter
                      - Extended Kalman Filter
                            |
                     FLIGHT STATE MACHINE
                            |
                       CONTROL SYSTEM
                            |
                       SERVO OUTPUT
                            |
                      SYSTEM MONITOR
                      - Serial Dashboard
                      - LED Indicator
```

---

## Struktur File

Program dibagi menjadi beberapa file dengan fungsi yang berbeda.

```text
UAV_Teachnofeast_2027/
│
├── Main_UAV.ino
│
└── Flight_UAV/
    ├── Flight_UAV.ino
    ├── config.h
    ├── types.h
    ├── variables.h
    ├── variables.cpp
    ├── sensor.h
    ├── sensor.cpp
    ├── filter.h
    ├── filter.cpp
    ├── kalibrasi.h
    ├── kalibrasi.cpp
    ├── flight_state.h
    ├── flight_state.cpp
    ├── control.h
    ├── control.cpp
    ├── dashboard.h
    └── dashboard.cpp
```

### Fungsi Setiap File

| File | Fungsi |
|---|---|
| `config.h` | Menyimpan pengaturan dan parameter program |
| `types.h` | Menyimpan tipe data dan struktur program |
| `variables.h/.cpp` | Menyimpan variabel global dan objek sensor |
| `sensor.h/.cpp` | Mengatur pembacaan sensor |
| `filter.h/.cpp` | Mengolah dan menyaring data sensor |
| `kalibrasi.h/.cpp` | Mengatur proses kalibrasi |
| `flight_state.h/.cpp` | Mengatur status penerbangan |
| `control.h/.cpp` | Mengatur proses kendali |
| `dashboard.h/.cpp` | Menampilkan data melalui Serial Monitor |
| `Flight_UAV.ino` | Program utama |

---

## Kebutuhan Hardware

| Komponen | Keterangan |
|---|---|
| Mikrokontroler | ESP32-WROOM-32 |
| IMU | BNO055 |
| Barometer | BMP280 |
| Aktuator | 2 buah servo |
| Indikator | LED |
| Catu Daya | Sumber daya dengan tegangan yang sesuai |

### Library yang Dibutuhkan

```text
Adafruit BNO055
Adafruit BMP280
Adafruit Unified Sensor
ESP32Servo
Wire
```

Library dapat dipasang melalui Arduino IDE pada menu Library Manager.

---

## Konfigurasi Pin

Berikut konfigurasi pin yang digunakan dalam program.

| Fungsi | GPIO | Keterangan |
|---|---:|---|
| SDA | 21 | Jalur data I2C |
| SCL | 22 | Jalur clock I2C |
| Servo Kiri | 5 | Keluaran PWM |
| Servo Kanan | 19 | Keluaran PWM |
| LED BNO | 2 | Indikator status sensor |

### Alamat I2C

| Sensor | Alamat |
|---|---|
| BNO055 | `0x28` |
| BMP280 | `0x76` |

---

## Instalasi

### 1. Clone Repository

Buka CMD atau terminal, kemudian jalankan:

```bash
git clone https://github.com/CasuariusSYC/UAV_Teachnofeast_2027.git
```

### 2. Buka Project

Buka folder project menggunakan Arduino IDE.

### 3. Install Library

Pasang semua library yang dibutuhkan melalui Library Manager.

### 4. Hubungkan ESP32

Hubungkan ESP32 ke komputer dan pilih board serta port COM yang sesuai.

### 5. Upload Program

Lakukan proses compile dan upload melalui Arduino IDE.

### 6. Buka Serial Monitor

Gunakan baud rate:

```text
115200
```

---

## Alur Kerja Program

Secara umum, program bekerja melalui beberapa tahap:

1. **Inisialisasi**
   - Mengaktifkan komunikasi I2C.
   - Menginisialisasi sensor.
   - Menyiapkan servo dan LED.
   - Menyiapkan variabel program.

2. **Pembacaan Sensor**
   - Membaca orientasi dari BNO055.
   - Membaca percepatan.
   - Membaca tekanan dan suhu dari BMP280.

3. **Pengolahan Data**
   - Menyaring data sensor.
   - Mengolah data orientasi.
   - Memperkirakan ketinggian menggunakan sensor fusion.

4. **Pengelolaan Status Penerbangan**
   - Memantau perubahan kondisi penerbangan.
   - Memperbarui status sistem.

5. **Monitoring**
   - Menampilkan data melalui Serial Monitor.
   - Memantau kondisi sensor dan sistem.

---

## Status Penerbangan

Program menggunakan sistem yang disebut Flight State Machine. Sistem ini membagi kondisi penerbangan menjadi beberapa status.

| Status | Keterangan |
|---|---|
| `PRE_LAUNCH` | UAV masih berada di darat |
| `ASCENT` | UAV sedang mengalami kenaikan ketinggian |
| `APOGEE` | Titik tertinggi penerbangan |
| `DESCENT` | UAV sedang mengalami penurunan ketinggian |
| `LANDED` | UAV terdeteksi sudah berada di darat |

Setiap status memiliki kondisi tertentu yang digunakan untuk menentukan perubahan ke status berikutnya.

---

## Kalibrasi Sensor

Kalibrasi dilakukan untuk mendapatkan nilai awal dan referensi sensor sebelum sistem digunakan.

### Kalibrasi Sensor Otomatis

Proses ini mencakup:

- Kalibrasi gyroscope BNO055.
- Pengaturan referensi gravitasi.
- Pengambilan tekanan udara awal BMP280.
- Pengukuran noise sensor.

### Kalibrasi Posisi Pemasangan

Kalibrasi ini digunakan untuk menyesuaikan pembacaan BNO055 dengan posisi pemasangannya pada badan UAV.

Dengan demikian, orientasi yang dibaca sensor dapat disesuaikan dengan koordinat badan UAV.

---

## Monitoring Serial

Program menyediakan tampilan data secara langsung melalui Serial Monitor.

Contoh format data:

```text
PRE_LAUNCH PID0 BNO:1 BMP:1 CAL:3333 |
RPY 0.5 -1.2 45.3 |
Q 1.000 0.000 0.000 0.000 |
P 101325.0 T 27.5 ALT 0.00 VZ 0.00 |
ACC 0.12 |
ERR 0.0 0.0 |
FLAP 0.0 0.0
```

### Keterangan Data

| Parameter | Keterangan |
|---|---|
| `PRE_LAUNCH` | Status penerbangan |
| `PID0 / PID1` | Mode PID |
| `BNO` | Status pembacaan BNO055 |
| `BMP` | Status pembacaan BMP280 |
| `CAL` | Status kalibrasi sensor |
| `RPY` | Roll, Pitch, dan Yaw |
| `Q` | Nilai quaternion |
| `P` | Tekanan udara |
| `T` | Suhu |
| `ALT` | Perkiraan ketinggian |
| `VZ` | Perkiraan kecepatan vertikal |
| `ACC` | Percepatan dinamis |
| `ERR` | Error orientasi |
| `FLAP` | Data posisi flap |

---

## Pengaturan Program

Sebagian besar pengaturan program ditempatkan pada file `config.h`.

Beberapa pengaturan yang tersedia:

- Konfigurasi pin.
- Interval pembacaan sensor.
- Parameter filter.
- Pengaturan kalibrasi.
- Parameter PID.
- Pengaturan servo.
- Batas perubahan status penerbangan.

Pemisahan ini bertujuan agar perubahan parameter dapat dilakukan tanpa harus mengubah banyak bagian program.

---

## Troubleshooting

| Masalah | Kemungkinan Penyebab |
|---|---|
| BNO055 tidak terdeteksi | Kesalahan wiring atau alamat I2C |
| BMP280 tidak terdeteksi | Alamat I2C tidak sesuai |
| Kalibrasi tidak stabil | Sensor bergerak selama proses kalibrasi |
| Servo tidak bergerak | Masalah PWM atau catu daya |
| Pembacaan sensor berisik | Noise atau pengaturan filter |
| Serial Monitor tidak menampilkan data | Port COM atau baud rate tidak sesuai |

---

## Pengembangan Selanjutnya

Beberapa fitur yang direncanakan untuk pengembangan berikutnya:

- [ ] Telemetri melalui WiFi.
- [ ] Penyimpanan data menggunakan SD Card.
- [ ] Pembuatan Ground Station GUI.
- [ ] Blackbox untuk menyimpan data penerbangan.
- [ ] Integrasi GPS.
- [ ] Redundansi sensor.
- [ ] Pengembangan sistem estimasi.
- [ ] Peningkatan sistem keamanan hardware.

---

## Prinsip Pengembangan

1. **Modularitas:** Setiap bagian program memiliki tugas masing-masing.
2. **Sensor Fusion:** Menggunakan beberapa sumber data untuk mendapatkan perkiraan kondisi sistem.
3. **Quaternion:** Menggunakan quaternion untuk merepresentasikan orientasi.
4. **State Machine:** Mengatur alur kerja berdasarkan kondisi sistem.
5. **Maintainability:** Membuat program lebih mudah diperiksa, diperbaiki, dan dikembangkan.

---

## Author

**Andree**

Mahasiswa Teknik Elektronika  
Politeknik Elektronika Negeri Surabaya (PENS)
Divisi Hardware EEPISAT

Project: UAV Glider Teachnofeast 2027

---

**Repository:** [UAV_Teachnofeast_2027](https://github.com/CasuariusSYC/UAV_Teachnofeast_2027)
