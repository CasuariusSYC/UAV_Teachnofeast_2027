# UAV Flight Controller — Rocket Glider

Firmware kendali penerbangan UAV/Rocket Glider berbasis **ESP32**, menggunakan sensor fusion **BNO055 + BMP280**, quaternion-based attitude processing, PID control, dan flight state management.

Project ini dikembangkan untuk eksperimen sistem kendali penerbangan, pemrosesan sensor, dan embedded flight controller.

---

## Table of Contents

- [Features](#features)
- [System Architecture](#system-architecture)
- [Project Structure](#project-structure)
- [Hardware Requirements](#hardware-requirements)
- [Pin Configuration](#pin-configuration)
- [Installation](#installation)
- [Program Workflow](#program-workflow)
- [Flight State](#flight-state)
- [Calibration](#calibration)
- [Serial Dashboard](#serial-dashboard)
- [Configuration](#configuration)
- [Troubleshooting](#troubleshooting)
- [Development Roadmap](#development-roadmap)

---

## Features

| Feature | Description |
|---|---|
| Absolute Orientation | BNO055 with NDOF sensor fusion |
| Quaternion Processing | Attitude representation using quaternion |
| Sensor Fusion | BMP280 and BNO055 data processing |
| Extended Kalman Filter | Altitude estimation |
| Adaptive Noise Rejection | Adaptive barometric noise modeling |
| Automatic Calibration | Sensor calibration and reference initialization |
| Flight State Machine | State-based flight management |
| PID Controller | Attitude control architecture |
| Elevon Mixing | Dual-servo control interface |
| Serial Dashboard | Real-time sensor and system monitoring |
| Mounting Calibration | Compensation for IMU installation orientation |

---

## System Architecture

```text
                  ESP32 FLIGHT CONTROLLER
                            |
             +--------------+--------------+
             |                             |
          BNO055                         BMP280
          (I2C)                           (I2C)
             |                             |
             +-------------+---------------+
                           |
                      SENSOR LAYER
                           |
                    FILTER PROCESSING
                    - Moving Average
                    - Kalman Filter
                    - Extended Kalman Filter
                           |
                    FLIGHT STATE MANAGER
                           |
                    CONTROL PROCESSING
                           |
                     SERVO INTERFACE
                           |
                     SYSTEM MONITOR
                     - Serial Dashboard
                     - LED Indicator
```

---

## Project Structure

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

### Module Description

| Module | Responsibility |
|---|---|
| `config.h` | System configuration and parameters |
| `types.h` | Data structures and enumerations |
| `variables.cpp` | Global variables and object initialization |
| `sensor.cpp` | Sensor acquisition |
| `filter.cpp` | Filtering and estimation |
| `kalibrasi.cpp` | Sensor calibration |
| `flight_state.cpp` | Flight state management |
| `control.cpp` | Control processing |
| `dashboard.cpp` | Serial monitoring |
| `Flight_UAV.ino` | Main firmware entry point |

---

## Hardware Requirements

| Component | Description |
|---|---|
| MCU | ESP32-WROOM-32 |
| IMU | BNO055 |
| Barometer | BMP280 |
| Actuator Interface | 2× Micro Servo |
| Indicator | LED |
| Power | Regulated power supply |

### Required Libraries

```text
Adafruit BNO055
Adafruit BMP280
Adafruit Unified Sensor
ESP32Servo
Wire
```

---

## Pin Configuration

| Function | GPIO | Interface |
|---|---:|---|
| SDA | 21 | I2C |
| SCL | 22 | I2C |
| Left Servo | 5 | PWM |
| Right Servo | 19 | PWM |
| BNO Indicator | 2 | Digital Output |

### I2C Addresses

| Sensor | Address |
|---|---|
| BNO055 | `0x28` |
| BMP280 | `0x76` |

---

## Installation

### 1. Clone Repository

```bash
git clone https://github.com/CasuariusSYC/UAV_Teachnofeast_2027.git
```

### 2. Open Project

Open the project using Arduino IDE.

Select the ESP32 board configuration matching your hardware.

### 3. Install Dependencies

Install the required libraries through Arduino Library Manager.

### 4. Compile and Upload

Connect the ESP32 and select the appropriate COM port.

### 5. Serial Monitoring

Open Serial Monitor with:

```text
Baud Rate: 115200
```

---

## Program Workflow

The firmware is organized into several processing layers:

1. **Initialization Layer**
   - Initialize I2C.
   - Initialize sensors.
   - Initialize actuator interfaces.
   - Initialize calibration parameters.

2. **Sensor Layer**
   - Acquire IMU data.
   - Acquire barometric data.
   - Process orientation and acceleration measurements.

3. **Estimation Layer**
   - Apply filtering.
   - Process sensor measurements.
   - Estimate altitude-related states.

4. **Flight Management Layer**
   - Maintain flight state information.
   - Monitor system status.

5. **Monitoring Layer**
   - Publish telemetry through Serial.
   - Monitor sensor availability and system status.

---

## Flight State

The firmware uses a state-based architecture.

| State | Description |
|---|---|
| `PRE_LAUNCH` | Ground initialization state |
| `ASCENT` | Ascending state |
| `APOGEE` | Peak altitude event |
| `DESCENT` | Descending state |
| `LANDED` | Ground detection state |

---

## Calibration

The system includes sensor initialization and calibration processes.

### Sensor Calibration

- BNO055 orientation reference.
- Gyroscope calibration.
- Acceleration reference.
- BMP280 ground pressure reference.
- Barometric noise estimation.

### Mounting Calibration

Provides compensation for the difference between the IMU coordinate orientation and the vehicle body coordinate system.

---

## Serial Dashboard

The system provides real-time monitoring through Serial Monitor.

Example telemetry format:

```text
PRE_LAUNCH PID0 BNO:1 BMP:1 CAL:3333 |
RPY 0.5 -1.2 45.3 |
Q 1.000 0.000 0.000 0.000 |
P 101325.0 T 27.5 ALT 0.00 VZ 0.00 |
ACC 0.12 |
ERR 0.0 0.0 |
FLAP 0.0 0.0
```

| Parameter | Description |
|---|---|
| RPY | Roll, Pitch, Yaw |
| Q | Quaternion components |
| P | Atmospheric pressure |
| T | Temperature |
| ALT | Estimated altitude |
| VZ | Vertical velocity estimate |
| ACC | Dynamic acceleration |
| ERR | Attitude error |
| FLAP | Servo output monitoring |

---

## Configuration

System parameters are organized in `config.h`.

Configuration categories include:

- Sensor configuration.
- Sampling intervals.
- Filter parameters.
- Calibration settings.
- Control parameters.
- Servo configuration.
- System thresholds.

Centralized configuration makes the firmware easier to maintain and modify.

---

## Troubleshooting

| Problem | Possible Cause |
|---|---|
| BNO055 not detected | I2C wiring or address |
| BMP280 not detected | Incorrect I2C address |
| Calibration instability | Sensor movement during calibration |
| Servo not responding | PWM configuration or power supply |
| Unstable sensor readings | Measurement noise or incorrect filtering |
| Serial output unavailable | Incorrect COM port or baud rate |

---

## Development Roadmap

Potential future improvements:

- [ ] Wireless telemetry.
- [ ] SD card data logging.
- [ ] Ground Station GUI.
- [ ] Blackbox flight data analysis.
- [ ] GPS integration.
- [ ] Sensor redundancy.
- [ ] Advanced state estimation.
- [ ] Hardware-level safety monitoring.

---

## Design Principles

1. **Modular Architecture** — Each subsystem has its own responsibility.
2. **Sensor Fusion** — Multiple sensor sources are used for state estimation.
3. **Quaternion Representation** — Orientation is represented without Euler-angle singularities.
4. **State-Based Architecture** — System behavior is organized around explicit states.
5. **Maintainability** — Configuration and processing modules are separated.

---

## Author

**Andree**

Electronic Engineering Student  
Politeknik Elektronika Negeri Surabaya (PENS)

**Project:** UAV Teachnofeast 2027

---

## Disclaimer

This project is intended for educational and research purposes.

The firmware is experimental and should not be considered flight-certified. Sensor estimation, control behavior, actuator interfaces, and hardware safety mechanisms require independent verification before any real-world operation.

**Repository:** [UAV_Teachnofeast_2027](https://github.com/CasuariusSYC/UAV_Teachnofeast_2027)
