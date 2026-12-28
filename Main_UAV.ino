// program buatan andreee


//Inisialisasi Library
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <ESP32Servo.h>
#include <Adafruit_BMP280.h>


// deklarasi pin 
#define Pin_Servo_Kiri 5
#define Pin_servo_Kanan 19 



//object
Adafruit_BMP280 bmp;
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);
Servo Servo_kiri;
Servo Servo_kanan;



// State penerbangan dan State Sensor 
typedef enum {
    PRE_LAUNCH,
    ASCENT,
    APOGEE,
    DESCENT,
    LANDED
} FlightState;
FlightState state_sekarang = PRE_LAUNCH;

typedef enum {
    BNO_ERROR,
    BNO_READY,
} BNO_Flag;
BNO_Flag BNO_Flag = BNO_ERROR;

typedef enum {
    BMP_ERROR,
    BMP_READY
} BMP_Flag;
BMP_Flag BMP_Status = BMP_ERROR;





// Variabel pembacaan
float BMP_Temperature = 0.0;
float BMP_Pressure = 0.0;
// Variabel Accelerometer
float Accel_X = 0.0f;
float Accel_Y = 0.0f;
float Accel_Z = 0.0f;






void Kalibrasi_BNO(){
//sampling data selama 10 detik kemudian atur offside dari BNO agar tetap akurat  
}

void read_BNO(){
  //pakein kalman filter tapi jangan terlalu banyak soalnya BNO udah ada prosesing internalnya 
  //Pakein Moving avarage juga 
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

// Timer
hw_timer_t *SensorTimer = NULL;
volatile bool Sensor_Update = false;
void IRAM_ATTR Sensor_ISR() {
    Sensor_Update = true;
}



void Init_Sensor_Timer() {
    SensorTimer = timerBegin(0, 80, true);
    timerAttachInterrupt(
        SensorTimer,
        &Sensor_ISR,
        true
    );
    timerAlarmWrite(
        SensorTimer,
        10000,
        true
    );
    timerAlarmEnable(SensorTimer);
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


void setup() {
 // Inisialisasi Pheriperal
    Serial.begin(115200);
    Wire.begin(SDA_PIN, SCL_PIN);


//inisialisasi Pin
Servo_Kiri.attach(Pin_Servo_Kiri); 
Servo_kanan.attach(Pin_servo_Kanan) 
    
    
//Cek BNO
    if (!bno.begin()) {
        Serial.println("BNO055 ERROR!");
        BNO_Flag = BNO_ERROR;
    }
    if (!bmp.begin(0x76)) {
        Serial.println("BMP280 ERROR!");
        BMP_Status = BMP_ERROR;
        return;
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
        Adafruit_BMP280::SAMPLING_X2,
        Adafruit_BMP280::SAMPLING_X16,
        Adafruit_BMP280::FILTER_X16,
        Adafruit_BMP280::STANDBY_MS_125
    );
    BMP_Status = BMP_READY;
    Serial.println("BMP280 READY");

Init_Sensor_Timer();

}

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



}
