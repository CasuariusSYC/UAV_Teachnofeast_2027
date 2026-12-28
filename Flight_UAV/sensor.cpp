// =====================================================================
//  sensor.cpp
// =====================================================================
#include "sensor.h"
#include "filter.h"

// Ubah sudut pasang BNO (define MOUNT_...) jadi quaternion
void set_Mounting(float roll_deg, float pitch_deg, float yaw_deg) {
    float cr = cosf(radians(roll_deg) / 2),  sr = sinf(radians(roll_deg) / 2);
    float cp = cosf(radians(pitch_deg) / 2), sp = sinf(radians(pitch_deg) / 2);
    float cy = cosf(radians(yaw_deg) / 2),   sy = sinf(radians(yaw_deg) / 2);

    imu::Quaternion sensor_di_badan(
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy
    );
    Quat_Mount = sensor_di_badan.conjugate();   // badan -> sensor
}

// Roll Pitch Yaw UAV, HANYA untuk ditampilkan.
// Dekat pitch +-90 nilai roll & yaw tidak bermakna (gimbal lock),
// karena itu PID pakai quaternion, bukan angka ini.
static void hitung_RPY() {
    imu::Vector<3> hidung = Quat_UAV.rotateVector(imu::Vector<3>(1, 0, 0));
    imu::Vector<3> kiri   = Quat_UAV.rotateVector(imu::Vector<3>(0, 1, 0));
    imu::Vector<3> atas   = Quat_UAV.rotateVector(imu::Vector<3>(0, 0, 1));

    Pitch_UAV = degrees(asin(constrain(hidung.z(), -1.0, 1.0)));   // + = hidung naik
    Roll_UAV  = degrees(atan2(kiri.z(), atas.z()));                // + = sayap kanan turun
    Yaw_UAV   = degrees(atan2(hidung.y(), hidung.x()));
}

void read_BNO(){
  //pakein kalman filter tapi jangan terlalu banyak soalnya BNO udah ada prosesing internalnya 
  //Pakein Moving avarage juga 
    if (BNO_Flag != BNO_READY) {
        BNO_Data_Valid = false;
        Accel_Dinamis = 0.0f;
        return;
    }

    // 1. Quaternion (hasil fusion 9 DOF, tidak difilter lagi biar tidak delay)
    imu::Quaternion q = bno.getQuat();
    double panjang = q.magnitude();
    if (panjang < 0.9 || panjang > 1.1) {       // data rusak / kabel lepas
        Accel_Dinamis = 0.0f;
        if (BNO_Gagal < BNO_GAGAL_MAX) BNO_Gagal++;
        if (BNO_Gagal >= BNO_GAGAL_MAX) BNO_Data_Valid = false;
        return;
    }
    BNO_Gagal = 0;
    BNO_Data_Valid = true;
    q.normalize();
    Quat_BNO = q;
    Quat_UAV = q * Quat_Mount;                  // sesuaikan dengan posisi pasang

    // 2. Gyro : buang offset -> Moving Average -> Kalman
    imu::Vector<3> gyro = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
    imu::Vector<3> gyro_filter;
    float accel_mentah[3] = { Accel_X, Accel_Y, Accel_Z };

    for (int i = 0; i < 3; i++) {
        float g = Moving_Average(&MA_Gyro[i], gyro[i] - Gyro_Offset[i]);
        gyro_filter[i] = Kalman_1D(&KF_Gyro[i], g, KF_GYRO_Q, KF_GYRO_R);

        // 3. Accelerometer : Moving Average -> Kalman
        float a = Moving_Average(&MA_Accel[i], accel_mentah[i]);
        Accel_Filter[i] = Kalman_1D(&KF_Accel[i], a, KF_ACCEL_Q, KF_ACCEL_R);
    }

    // putar gyro dari sumbu sensor ke sumbu UAV
    imu::Vector<3> rate = Quat_Mount.conjugate().rotateVector(gyro_filter);
    Gyro_Roll  =  rate.x();     // + = sayap kanan turun
    Gyro_Pitch = -rate.y();     // + = hidung naik
    Gyro_Yaw   =  rate.z();

    Accel_Dinamis = fabs(Accel_Filter.magnitude() - Gravitasi_Ref);
    hitung_RPY();
}

void read_BMP() {

    if (BMP_Status != BMP_READY) {
        return;
    }

    BMP_Temperature = bmp.readTemperature();
    BMP_Pressure = bmp.readPressure();

    if (isnan(BMP_Temperature) || isnan(BMP_Pressure)) {
        BMP_Status = BMP_ERROR;
        Serial.println("BMP280 READ ERROR!");
        return;
    }
}

// Sensor fusion BMP + BNO
void update_Ketinggian(float dt) {
    if (BMP_Status != BMP_READY) {      // tanpa BMP ketinggian tidak bisa dipercaya
        Ketinggian = 0.0f;
        Kecepatan_Vertikal = 0.0f;
        return;
    }

    // akselerasi vertikal (sumbu dunia) dari BNO
    float az = 0.0f;
    if (BNO_Data_Valid) az = Quat_BNO.rotateVector(Accel_Filter).z() - Gravitasi_Ref;
    EKF_Predict(&EKF, az, dt);

    // koreksi pakai BMP hanya saat sudah ada data baru
    if (millis() - Waktu_BMP >= BMP_PERIODE_MS) {
        Waktu_BMP = millis();
        read_BMP();
        if (BMP_Status == BMP_READY && BMP_Pressure > 30000 && BMP_Pressure < 110000) {
            // makin kencang percepatannya, BMP makin noise -> R dibesarkan
            float R = BMP_Noise_R * (1.0f + EKF_R_GAIN_ACCEL * Accel_Dinamis);
            EKF_Update(&EKF, BMP_Pressure, Tekanan_Ground, R);
        }
    }

    Ketinggian = EKF.h;
    Kecepatan_Vertikal = EKF.v;
}

// Timer
void IRAM_ATTR Sensor_ISR() {
    Sensor_Update = true;
}

void Init_Sensor_Timer() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    // ESP32 core 3.x ke atas : API timer berubah
    SensorTimer = timerBegin(1000000);          // 1 MHz = 1 tick per 1 us
    timerAttachInterrupt(SensorTimer, &Sensor_ISR);
    timerAlarm(SensorTimer, TIMER_PERIODE_US, true, 0);
#else
    SensorTimer = timerBegin(0, 80, true);
    timerAttachInterrupt(
        SensorTimer,
        &Sensor_ISR,
        true
    );
    timerAlarmWrite(
        SensorTimer,
        TIMER_PERIODE_US,
        true
    );
    timerAlarmEnable(SensorTimer);
#endif
}


void read_Accelerometer() {
    if (BNO_Flag != BNO_READY) return;
    imu::Vector<3> Accel = bno.getVector(
        Adafruit_BNO055::VECTOR_ACCELEROMETER
    );
    Accel_X = Accel.x();
    Accel_Y = Accel.y();
    Accel_Z = Accel.z();
}
