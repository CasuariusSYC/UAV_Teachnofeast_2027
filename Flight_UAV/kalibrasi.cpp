// =====================================================================
//  kalibrasi.cpp
// =====================================================================
#include "kalibrasi.h"
#include "sensor.h"
#include "filter.h"

void Kalibrasi_BNO(){
//sampling data selama 10 detik kemudian atur offside dari BNO agar tetap akurat  
    bool bno_ok = false, bmp_ok = false;

    for (int coba = 1; coba <= KALIBRASI_ULANG_MAX; coba++) {
        Serial.printf("KALIBRASI %d/%d : jangan digerakkan...\n", coba, KALIBRASI_ULANG_MAX);

        long n = 0, n_bmp = 0;
        double mean_a = 0, m2_a = 0;        // rata-rata & varians (metode Welford)
        double mean_p = 0, m2_p = 0;
        imu::Vector<3> total_gyro;
        unsigned long mulai = millis(), waktu_bmp = 0;

        while (millis() - mulai < KALIBRASI_DURASI_MS) {
            if (BNO_Flag == BNO_READY) {
                read_Accelerometer();
                double a = sqrt(Accel_X * Accel_X + Accel_Y * Accel_Y + Accel_Z * Accel_Z);
                if (a > 1.0) {              // buang data kosong
                    n++;
                    double d = a - mean_a;
                    mean_a += d / n;
                    m2_a += d * (a - mean_a);
                    total_gyro = total_gyro + bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
                }
            }
            if (BMP_Status == BMP_READY && millis() - waktu_bmp >= BMP_PERIODE_MS) {
                waktu_bmp = millis();
                read_BMP();
                if (BMP_Pressure > 30000 && BMP_Pressure < 110000) {
                    n_bmp++;
                    double d = BMP_Pressure - mean_p;
                    mean_p += d / n_bmp;
                    m2_p += d * (BMP_Pressure - mean_p);
                }
            }
            digitalWrite(Pin_LED_BNO, (millis() / 250) % 2);
            delay(10);
        }

        // noise & tekanan referensi BMP
        if (n_bmp > 1) {
            Tekanan_Ground = mean_p;
            BMP_Noise_R = max((float)(m2_p / (n_bmp - 1)), EKF_R_MIN_PA2);
            bmp_ok = true;
        }

        // offset BNO
        if (n > 1) {
            float goyang = sqrt(m2_a / (n - 1));
            if (goyang <= KALIBRASI_GERAK_MAX && mean_a > 9.0 && mean_a < 10.6) {
                Gravitasi_Ref = mean_a;
                Gyro_Offset = total_gyro / (double)n;
                bno_ok = true;
            } else {
                Serial.printf("UAV goyang / data aneh (std=%.2f, g=%.2f), ulang\n", goyang, mean_a);
                continue;
            }
        }
        break;
    }

    if (BNO_Flag == BNO_READY) {
        uint8_t sys, gyro, accel, mag;
        bno.getCalibration(&sys, &gyro, &accel, &mag);
        Serial.printf("Status kalibrasi BNO (0-3) SYS:%d GYRO:%d ACCEL:%d MAG:%d\n", sys, gyro, accel, mag);
    }
    Serial.printf("KALIBRASI selesai | BNO:%s BMP:%s | g=%.2f P0=%.1f R=%.2f\n",
                  bno_ok ? "OK" : "GAGAL", bmp_ok ? "OK" : "GAGAL",
                  Gravitasi_Ref, Tekanan_Ground, BMP_Noise_R);

    EKF_Reset(&EKF);
}

// ------------------------ Sudut pasang BNO ------------------------
static bool tunggu_Y() {
    while (Serial.available()) Serial.read();
    unsigned long mulai = millis();
    while (millis() - mulai < 60000) {
        int c = Serial.read();
        if (c == 'y') return true;
        if (c == 'x') break;
        delay(10);
    }
    Serial.println("Dibatalkan");
    return false;
}

// arah "atas" menurut sensor, rata-rata 1 detik
static imu::Vector<3> rata_Accel() {
    imu::Vector<3> total;
    for (int i = 0; i < 100; i++) {
        total = total + bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
        delay(10);
    }
    total.normalize();
    return total;
}

void Kalibrasi_Mounting() {
    if (BNO_Flag != BNO_READY) return;

    Serial.println("1) UAV DATAR (punggung di atas), diam, kirim 'y' ('x' batal)");
    if (!tunggu_Y()) return;
    imu::Vector<3> atas = rata_Accel();

    Serial.println("2) UAV tegak, HIDUNG ke ATAS, diam, kirim 'y'");
    if (!tunggu_Y()) return;
    imu::Vector<3> hidung = rata_Accel();

    double miring = atas.dot(hidung);
    if (fabs(miring) > 0.5) {
        Serial.println("GAGAL: posisi 1 dan 2 harus beda sekitar 90 derajat");
        return;
    }
    hidung = hidung - atas * miring;            // tegak lurus sempurna
    hidung.normalize();
    imu::Vector<3> kiri = atas.cross(hidung);

    // matriks badan -> sensor
    imu::Matrix<3> m;
    for (int i = 0; i < 3; i++) {
        m.cell(i, 0) = hidung[i];
        m.cell(i, 1) = kiri[i];
        m.cell(i, 2) = atas[i];
    }
    Quat_Mount.fromMatrix(m);
    Quat_Mount.normalize();
    Heading_Siap = false;

    imu::Quaternion q = Quat_Mount.conjugate();
    double w = q.w(), x = q.x(), y = q.y(), z = q.z();
    Serial.println("Salin ke config.h :");
    Serial.printf("#define MOUNT_ROLL_DEG   %.2ff\n",
                  degrees(atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))));
    Serial.printf("#define MOUNT_PITCH_DEG  %.2ff\n",
                  degrees(asin(constrain(2 * (w * y - z * x), -1.0, 1.0))));
    Serial.printf("#define MOUNT_YAW_DEG    %.2ff\n",
                  degrees(atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))));
}
