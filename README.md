# Flight_UAV

Flight controller berbasis **ESP32** untuk UAV bersayap elevon (dua servo). Sikap UAV dihitung dengan **quaternion** (aman dari gimbal lock), ketinggian dengan **Extended Kalman Filter** (BMP280 + akselerometer), dan sudut terbang dijaga oleh **PID dua mode**: menukik vertikal dan glide.

> **Status: prototipe untuk drop test.** Driver MPU6050 baru diuji lewat simulasi. Lakukan uji di meja sebelum diterbangkan, dan baca bagian [Keselamatan dan masalah yang diketahui](#keselamatan-dan-masalah-yang-diketahui).

## Fitur

- Fusion accel + gyro MPU6050 buatan sendiri, data 200 Hz lewat FIFO
- Loop kontrol 100 Hz dari hardware timer
- Estimasi ketinggian dan kecepatan vertikal dengan EKF
- State penerbangan otomatis: `PRE_LAUNCH → ASCENT → APOGEE → DESCENT → LANDED`
- Dashboard dan perintah lewat Serial
- Log penerbangan CSV (20 Hz) di LittleFS, diunduh lewat WiFi

## Perangkat keras

| Komponen | Pin ESP32 | Catatan |
|---|---|---|
| MPU6050 (GY-521) | SDA 21, SCL 22 | AD0 ke GND (alamat `0x68`) |
| BMP280 | SDA 21, SCL 22 | alamat `0x76` |
| Servo kiri | GPIO 5 | |
| Servo kanan | GPIO 19 | |
| LED indikator IMU | GPIO 2 | LED onboard |

Beri servo catu daya 5 V terpisah (BEC) dan satukan GND-nya dengan ESP32.

Sumbu UAV: **X** = hidung, **Y** = sayap kiri, **Z** = punggung (atas).

## Library

Gunakan Arduino IDE dengan board package **ESP32** (dikembangkan dengan versi 3.2.0). Pasang dari Library Manager:

- Adafruit Unified Sensor
- Adafruit BusIO
- Adafruit BMP280
- Adafruit BNO055 (hanya untuk tipe `imu::Vector` dan `imu::Quaternion`, chip BNO055 tidak dipakai)
- ESP32Servo

`LittleFS`, `WiFi`, dan `WebServer` sudah termasuk di core ESP32.

## Struktur file

| File | Isi |
|---|---|
| `Flight_UAV.ino` | `setup()` dan `loop()` |
| `config.h` | Semua pin dan parameter |
| `types.h` | Enum dan struct |
| `variables.h/.cpp` | Variabel dan objek global |
| `mpu_imu.h/.cpp` | Driver MPU6050 dan fusion quaternion |
| `sensor.h/.cpp` | Pembacaan sensor, timer, fusion ketinggian |
| `filter.h/.cpp` | Moving average, Kalman, EKF |
| `kalibrasi.h/.cpp` | Kalibrasi awal dan sudut pasang sensor |
| `flight_state.h/.cpp` | State penerbangan dan "key" PID |
| `control.h/.cpp` | PID quaternion dan mixer elevon |
| `dashboard.h/.cpp` | Serial, perintah, LED |
| `flight_log.h/.cpp` | Log CSV dan web server |

> Nama seperti `bno`, `BNO_Flag`, dan `read_BNO()` dipertahankan dari versi awal. Semuanya sekarang membaca **MPU6050**.

## Cara kerja

```
MPU6050 ─► quaternion ─► posisi pasang ─► PID ─► mixer ─► servo
   │                                       ▲
   └─► akselerasi ─┐                  state & key
BMP280 ─► tekanan ─┴─► EKF ─► ketinggian ──┘
```

### State penerbangan

```mermaid
stateDiagram-v2
    PRE_LAUNCH --> ASCENT: akselerasi dinamis > 5 m/s² (100 ms)
    ASCENT --> APOGEE: turun > 2 m, atau timeout 15 s
    APOGEE --> DESCENT
    DESCENT --> LANDED: diam 5 s
```

Kode saat ini mulai dari `ASCENT` (mode drop test).

**Akselerasi dinamis** adalah selisih antara besar akselerasi terukur dan gravitasi.

### Mode PID

| Mode | Target | Aktif |
|---|---|---|
| `PID0` | Hidung -90° (vertikal), roll dikunci | Sejak awal |
| `PID1` | Hidung -10° (glide), sayap rata | Setelah akselerasi dinamis > 5 m/s² selama 500 ms |

`PID1` terkunci: sekali aktif, tidak kembali ke `PID0` sampai di-reset. Saat drop test, jatuh bebas (±9,8 m/s²) sudah melewati ambang ini, jadi `PID1` aktif kira-kira setengah detik setelah dilepas.

Flap dibatasi ±25°. Flap netral kalau data IMU tidak valid atau state `LANDED`.

## Cara pakai

1. Buka `Flight_UAV.ino`, pilih board ESP32, lalu upload.
2. Buka Serial Monitor pada **115200 baud**.
3. **Diamkan UAV** saat menyala sampai muncul `KALIBRASI selesai` (sekitar 15 detik).
4. Cek arah flap dengan menggerakkan UAV. Kalau terbalik, ubah `SERVO_KIRI_ARAH` atau `SERVO_KANAN_ARAH`.

### Kalibrasi sudut pasang sensor

Kirim `m`, ikuti petunjuk (`y` lanjut, `x` batal), lalu salin `MOUNT_ROLL_DEG`, `MOUNT_PITCH_DEG`, dan `MOUNT_YAW_DEG` ke `config.h`. Di mode drop test, `m` baru diterima setelah state `LANDED`.

### Kalibrasi akselerometer (disarankan)

1. Aktifkan sementara blok `Serial.printf` AX/AY/AZ yang dikomentari di `loop()`.
2. Hadapkan tiap sumbu ke atas, lalu ke bawah, dan catat nilainya.
3. Isi di `config.h`: `MPU_AKSEL_OFFSET = (maks + min) / 2` dan `MPU_AKSEL_SKALA = 19.613 / (maks - min)`.
4. Komentari lagi blok tersebut.

## Perintah Serial

| Perintah | Fungsi |
|---|---|
| `r` | Reset state penerbangan |
| `c` | Kalibrasi ulang (hanya `PRE_LAUNCH` / `LANDED`) |
| `m` | Kalibrasi sudut pasang (hanya `PRE_LAUNCH` / `LANDED`) |

**LED:** kedip pelan = IMU siap, kedip cepat = IMU bermasalah.

**Dashboard** (tiap 100 ms): state, mode PID, status sensor, `CAL` (SYS, GYRO, ACCEL, MAG), roll/pitch/yaw, quaternion, tekanan, suhu, ketinggian, kecepatan vertikal, akselerasi dinamis, error PID, dan sudut flap. `CAL:3310` normal sebelum akselerometer dikalibrasi, `3330` sesudahnya.

## Log penerbangan

Perekaman mulai otomatis saat boot.

1. Sambungkan ke WiFi **`UAV-FlightLog`** (password bawaan `12345678`, sebaiknya ganti di `flight_log.cpp`).
2. Buka `http://192.168.4.1`.
3. Gunakan tombol Start, Stop, Clear, atau Download CSV.

Kolom: `ms,state,key_pid1,accel_dyn,alt_m,vz_ms,roll_deg,pitch_deg,yaw_deg,flap_l,flap_r`

Log ditambahkan terus antar boot, jadi hapus sebelum tiap tes. Dengan partisi default, penyimpanan penuh setelah kira-kira 15 menit. Unduh hanya di darat, karena loop kontrol tertahan selama unduhan.

## Konfigurasi utama (`config.h`)

| Parameter | Default | Arti |
|---|---|---|
| `PID0_PITCH_DEG` / `PID1_PITCH_DEG` | -90 / -10 | Sudut target |
| `KEY_ACCEL` / `KEY_TAHAN_MS` | 5.0 / 500 | Syarat pindah ke `PID1` |
| `KEY_HARUS_APOGEE` | 0 | `1` = `PID1` hanya setelah apogee |
| `FLAP_MAX_DEG` | 25 | Batas defleksi |
| `PID*_KP/KI/KD` | lihat file | Gain awal, wajib di-tuning |

## Keselamatan dan masalah yang diketahui

- **Flap bisa terkunci netral saat drop test.** Di mode `ASCENT`, kalau UAV tidak dilepas dalam ±20 detik setelah kalibrasi dan tetap diam, state menjadi `LANDED`. Solusinya, mulai dari `PRE_LAUNCH` (ubah di `variables.cpp` dan `reset_Penerbangan()`).
- **`r` tidak mereset timer apogee.** Di mode `ASCENT`, state bisa langsung pindah ke `APOGEE`. Restart ESP32 sebelum tes.
- **Untuk roket, wajib `KEY_HARUS_APOGEE 1`**, agar `PID1` tidak aktif saat motor masih mendorong.
- **Yaw bersifat relatif** karena MPU6050 tidak punya magnetometer.
- **Ketinggian bisa telat** dengan setting BMP280 saat ini (`FILTER_X16`, `STANDBY_MS_125`). Untuk terbang, coba `FILTER_X4`, `STANDBY_MS_1`, dan `BMP_PERIODE_MS 45`.

## Pembuat

andreee
