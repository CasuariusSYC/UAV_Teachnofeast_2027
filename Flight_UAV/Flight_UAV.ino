// program buatan andreee

// =====================================================================
//  PETA FILE
//  config.h          -> semua define / parameter (tukar di sini)
//  types.h           -> typedef enum & struct
//  variables.h/.cpp  -> variabel global & object
//  sensor.h/.cpp     -> baca BNO, BMP, timer, fusion ketinggian
//  filter.h/.cpp     -> moving average, kalman, EKF
//  kalibrasi.h/.cpp  -> kalibrasi 10 detik & sudut pasang BNO
//  flight_state.h/.cpp -> state penerbangan & "key" PID
//  control.h/.cpp    -> PID quaternion & flap
//  dashboard.h/.cpp  -> serial, perintah, LED
// =====================================================================

//Inisialisasi Library
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <ESP32Servo.h>
#include <Adafruit_BMP280.h>

#include "config.h"
#include "types.h"
#include "variables.h"
#include "sensor.h"
#include "kalibrasi.h"
#include "flight_state.h"
#include "control.h"
#include "dashboard.h"
#include "flight_log.h"


//  Note
// State BNO akan di tampilkan di Dashboard, dan dikarenakan itu kita butuh Flag dari Bno tersebut, dan tidak kita set Stuck on loop seperti program biasanya
// Flag dari BNO itu juga yang akan menjadi parameter untuk membuat Led Indikator BNO toggle 

// tambahin sensor fusion algoritme antara BMP dan BNO biar bisa tau posisi UAV dengan lebih presisi
// aku mau ada PID nanti untuk ngatur si flip nya trus posisi yg harus di pertahanin ama si PID itu bisa di atur berapa derajat
// si PID nya aktifmempertahankan sudut terbang (yang nanti klo udah dapat percepatannya itu) ketika si UAV udah dapat percepatan yang di inginkan jika belum maka si PID titik yang di pertahanin itu vertikal dan jika dia ngeroll dia bakal ngatur flap nya untuk nggk ngeroll

// yg perlu ku ketahui itu skarang kan si BNO di pasang miring jdi aku mau tau Roll pitch yaw nya itu di sesuain sama si UAV
// Ingat si BNO harus pake algoritma absolute position (gabungan dari 9 dof untuk mengetahui RPY nya lebih akurat)


//jdi si BMP harus bisa baca Tekanan Udara dan juga ketinggian, aku mau si BMP harus ppake kalman extandesd kalman filter karena dia itu nggk litear noice anginnya dan semakin cepat percepatannya dia jadi lebih banyak noice di BMP nya


// jdi algoritmanya itu (ini untuk testing aja,nanti klo udah mau di masukin ke roket itu parameter untuk PID 0 sama PID 1 itu beda, klo sekarang kita patokan ke percepatan aja ) nahh awalnya si UAV bakal kalibrasi selama 10 detik untuk nyaritau noice angin sekitar nya BMP, kemudian si
// BNO nya juga ngatur offside dri masing masing sub sensor di dalamnya, intinya 10 detik itu dipake untuk kalibrasi, kemudian klo usah dia by defoult masuk ke PID 0 (mempertahankan sudut untuk jatuh vertikal) trus klo percepatannya udah nambah dia bakal pindah ke PID 1 (dia hidungnya bakal condong sedikit ke bawah biar vilocity nya nggk terlalu cepat ngilang)
// datanya juga harus quartyinion agar bisa mengatasi gimbal lock
// kemudian untuk best practice nya untuk masing masing langkah itu harus berdasarkan parameter state 
// transisi dari PID 0 - 1 itu juga parameternya juga bukan hanya percepatan,tapi ada algoritma "key" dimana dia hanya harus sekali aja untuk nyari percepatannya, dikarenakanm secara ideal kami maunya agar sudut fligh nanti tu memiliki rasio percepatan dan jarak yang setara, artyinya dia tetep bisa glide jauh tanpa mengurangi vilocity terlalu drastis


// kode nya nanti buat easy to mantanance jadi kita bisa nentuiin mau nukar apa aja itu dari define di atas 
//pokoknya banyak parameter yang bisa di tuker di define dan untuk sekarang nggk usah tambahin fitur wifi dlu kita by serial aja 


void setup() {
 // Inisialisasi Pheriperal
    Serial.begin(SERIAL_BAUD);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);


//inisialisasi Pin
    pinMode(Pin_LED_BNO, OUTPUT);
    Servo_kiri.attach(Pin_Servo_Kiri);
    Servo_kanan.attach(Pin_servo_Kanan);
    Servo_kiri.write(SERVO_KIRI_NETRAL);
    Servo_kanan.write(SERVO_KANAN_NETRAL);

    set_Mounting(MOUNT_ROLL_DEG, MOUNT_PITCH_DEG, MOUNT_YAW_DEG);


//Cek BNO
    if (!bno.begin()) {
        Serial.println("BNO055 ERROR!");
        BNO_Flag = BNO_ERROR;
    } else {
        BNO_Flag = BNO_READY;
    }
    if (!bmp.begin(BMP_ALAMAT)) {
        Serial.println("BMP280 ERROR!");
        BMP_Status = BMP_ERROR;
    } else {
        BMP_Status = BMP_READY;
    }


    if (BNO_Flag == BNO_READY) {
        bno.setExtCrystalUse(true);
        bno.setMode(OPERATION_MODE_NDOF);
        Serial.println("ABSOLUTE ORIENTATION READY");
    }

    // Inisialisasi Mode BMP
    if (BMP_Status == BMP_READY) {
        bmp.setSampling(
            Adafruit_BMP280::MODE_NORMAL,
            BMP_SAMPLING_SUHU,
            BMP_SAMPLING_TEKANAN,
            BMP_FILTER,
            BMP_STANDBY
        );
        BMP_Status = BMP_READY;
        Serial.println("BMP280 READY");
    }

    delay(1000);            // tunggu sensor stabil
    Kalibrasi_BNO();        // 10 detik
    Init_Sensor_Timer();    // tetap jalan walaupun salah satu sensor error

    
        // Tambahan untuk drop test (mulai langsung ASCENT):
    if (state_sekarang == ASCENT) {
        Waktu_Launch = millis();
        Ketinggian_Max = Ketinggian;
        if (BNO_Flag == BNO_READY) {
            set_Heading_Ref();
        }
    }
    // ... init sensor, timer, kalibrasi seperti biasa ...
    init_Flight_Log();
    set_Logging_Aktif(true); // opsional: langsung rekam saat drop test dimulai
}


void loop() {
// if (Sensor_Update) {
//     Sensor_Update = false;

//     read_Accelerometer();

//     Serial.printf(
//         "AX: %.3f | AY: %.3f | AZ: %.3f\n",
//         Accel_X,
//         Accel_Y,
//         Accel_Z
//     );
// }

    update_LED_BNO();
    baca_Perintah_Serial();
    loop_Web_Log();
    if (Sensor_Update) {                // 100 Hz dari timer
        Sensor_Update = false;

        

        static unsigned long waktu_lalu = micros();
        unsigned long sekarang = micros();
        float dt = constrain((sekarang - waktu_lalu) * 1e-6f, 0.001f, 0.05f);
        waktu_lalu = sekarang;

        read_Accelerometer();           // 1. data mentah
        read_BNO();                     // 2. filter + quaternion UAV
        update_Ketinggian(dt);          // 3. EKF BMP + BNO
        update_State();                 // 4. state penerbangan
        update_Key_PID();               // 5. PID 0 atau PID 1
        update_Kontrol(dt);             // 6. gerakkan flap
        update_Flight_Log(); // pencatatan Log hanya ketika Data sudah terekam
    }

    update_Dashboard();
}
