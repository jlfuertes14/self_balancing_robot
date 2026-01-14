# 🤖 ESP32 Self-Balancing Robot with Web Control

> A fully autonomous, self-balancing robot powered by ESP32, MPU6050 DMP, and PID control—all manageable via a sleek web interface hosted directly on the chip.

![Banner](https://img.shields.io/badge/Status-Active-success) ![License](https://img.shields.io/badge/License-MIT-blue) ![ESP32](https://img.shields.io/badge/Platform-ESP32-red)

## 🌟 Overview

This project implements a classic inverted pendulum robot using the ESP32 microcontroller. Unlike typical implementations that rely solely on raw accelerometer/gyro data, this project utilizes the **MPU6050's Digital Motion Processor (DMP)** for superior angle estimation stability.

The "killer feature" is the **Integrated Web Server**, allowing you to:
- 🎛️ **Tune PID values wirelessly** in real-time (no more re-uploading code!).
- 📊 **Monitor** pitch angle and loop performance.
- 🎮 **Control** the robot (Move Forward, Backward, Turn) from your phone.

## 🛠️ Hardware Checklist

| Component | Description | Quantity |
|-----------|-------------|----------|
| **ESP32 Dev Kit** | The brain of the operation (WiFi + Dual Core). | 1 |
| **MPU6050** | 6-axis Gyro/Accel sensor (IMU). | 1 |
| **L298N** | Dual H-Bridge Motor Driver. | 1 |
| **DC Gear Motors** | High torque, ~200-500 RPM recommended. | 2 |
| **Wheels** | 65mm or similar appropriate for your motors. | 2 |
| **Battery** | 2S or 3S LiPo / 18650 Holder (7.4V - 11.1V). | 1 |
| **Breadboard/Wire** | For connections. | 1 |

## 🔌 Wiring Guide

**⚠️ Double-check all connections before powering on!**

### L298N Motor Driver
| L298N Pin | ESP32 Pin | Description |
|-----------|-----------|-------------|
| ENA | GPIO 25 | PWM Speed Motor A |
| IN1 | GPIO 23 | Direction A1 |
| IN2 | GPIO 22 | Direction A2 |
| ENB | GPIO 26 | PWM Speed Motor B |
| IN3 | GPIO 21 | Direction B1 |
| IN4 | GPIO 19 | Direction B2 |
| 12V | Battery (+) | Power Input |
| GND | Battery (-) | **Common Ground** (Connect to ESP32 GND too!) |
| 5V | ESP32 VIN | Powers the ESP32 (Optional if USB is used) |

### MPU6050 IMU
| MPU6050 Pin | ESP32 Pin |
|-------------|-----------|
| VCC | 3.3V |
| GND | GND |
| SDA | GPIO 32 |
| SCL | GPIO 33 |
| INT | GPIO 27 |

*Note: This project uses custom I2C pins (32/33) instead of the default (21/22).*

## 🚀 Installation & Setup

### 1. Library Dependencies
Install the following libraries via the Arduino Library Manager or by downloading from GitHub:
- `I2Cdevlib-Core`
- `I2Cdevlib-MPU6050`

### 2. Calibration (Crucial Step!)
Before running the main code, you **MUST** calibrate your MPU6050 to get specific offsets for your sensor.

1. Open `src/Calibration/Calibration.ino` in Arduino IDE.
2. Upload to your ESP32.
3. Open Serial Monitor (115200 baud).
4. Place the robot **completely flat and still**.
5. Follow the on-screen instructions.
6. **Copy the output offsets**. You will need these for the main code.

### 3. Flash the Robot
1. Open `src/SelfBalancingBot/SelfBalancingBot.ino`.
2. Update the **WiFi Credentials**:
   ```cpp
   const char* ssid = "YOUR_WIFI_SSID";
   const char* password = "YOUR_WIFI_PASSWORD";
   ```
3. Update the **MPU Offsets** (around line 439) with the values from Step 2:
   ```cpp
   mpu.setXGyroOffset(YOUR_OFFSET);
   // ... repeat for all 6 offsets
   ```
4. Upload the code!

## 🎮 Usage Guide

1. Power on the robot.
2. Wait for the ESP32 to connect to WiFi (LED indicator or Serial Monitor).
3. Find the IP Address (printed in Serial Monitor) or look for network `BalanceBot` (if AP mode active).
4. Open the IP address in your web browser.
5. **Calibrate**: Place robot upright in its balancing position and click "Recalibrate".
6. **Activate**: Click "Balance ON".
7. **Tune**: Adjust PID values carefully if it wobbles or falls.

## 🧠 How It Works (Deep Dive)

### The Physics
The robot is an inverted pendulum. It naturally wants to fall. We must drive the wheels in the direction of the fall to catch it.

### The Code Structure
- **MPU6050 DMP**: The Digital Motion Processor inside the sensor fuses accelerometer and gyroscope data to give us a clean, drift-free Quaternion. We convert this to visual Pitch, Roll, Yaw.
- **PID Controller**:
  - **P (Proportional)**: "Errors are bad." Reacts to current angle error.
  - **I (Integral)**: "Past errors matter." Accumulates error to fix steady-state offset (e.g., if one motor is weaker).
  - **D (Derivative)**: "Predict the future." Reacts to the rate of change limits overshoot/oscillation.
- **Web Server**: Runs asynchronously. Receives JSON commands (move, tuning) and serves the HTML interface. It does **not** block the critical balancing loop.

### Motor Control Logic
We calculate the required correction (`Signal Output`).
- If `Signal > 0`: Move Forward.
- If `Signal < 0`: Move Backward.
- **Deadzone Compensation**: Motors don't spin at low PWM (friction). We add a base PWM value so the motors start moving immediately when required.

## 🔧 Troubleshooting

| Symptom | Solution |
|---------|----------|
| **Robot jitters violently** | `Kp` or `Kd` is too high. Decrease `Kd` first, then `Kp`. |
| **Robot falls slowly** | `Kp` is too low. Increase `Kp`. |
| **Robot oscillates back and forth** | `Kp` is too high. Lower it. |
| **One wheel spins faster** | Check motor wiring. You might need to adjust motor outputs in code or check for mechanical friction. |
| **Web interface lags** | Ensure strong WiFi signal. The PID loop has priority over WiFi. |

---

*Created with ❤️ by Antigravity*
