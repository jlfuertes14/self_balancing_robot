/*
  Self-Balancing Robot with ESP32 Web Server (MPU6050 DMP Version)
  
  This code runs a web server directly on the ESP32 for controlling
  and monitoring the self-balancing robot. No cloud connection required.
  
  Features:
  - MPU6050 DMP for accurate quaternion-based angle measurement
  - Interrupt-driven data ready detection
  - PID control for balance
  - Web interface for PID tuning and control
  - Real-time pitch angle display
  - Movement controls (forward, reverse, rotate)
  
  Hardware: 
  - ESP32
  - MPU6050 (INT pin connected to GPIO27)
  - L298N Motor Driver
  
  Required Libraries:
  - I2Cdevlib-MPU6050 (install via Library Manager or from GitHub)
  - I2Cdevlib-I2Cdev (install via Library Manager or from GitHub)
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

// ==================== WiFi Configuration ====================
const char* ssid = "PLDTHOMEFIBReVvb7";      // Replace with your WiFi SSID
const char* password = "PLDTWIFIBq54Z";   // Replace with your WiFi password

WebServer server(80);

// ==================== MPU6050 DMP Setup ====================
MPU6050 mpu;

// MPU6050 DMP variables
bool dmpReady = false;
uint8_t mpuIntStatus;
uint8_t devStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t fifoBuffer[64];

// Orientation/motion variables
Quaternion q;
VectorFloat gravity;
float ypr[3];

// Interrupt pin
const int MPU_INTERRUPT_PIN = 27;
volatile bool mpuInterrupt = false;

void IRAM_ATTR dmpDataReady() {
  mpuInterrupt = true;
}

// Timing variables
unsigned long timePrev, timeCurrent, timeDelta;
unsigned long timePrev2, timeCurrent2, timeDelta2;

// ==================== Kalman Filter Variables (Secondary Smoothing) ====================
float kalmanPitch = 0;              // Filtered pitch angle
float kalmanPitchUncertainty = 2;   // Initial uncertainty
const float kalmanProcessNoise = 0.01;  // Lower = smoother, slower response
const float kalmanMeasurementNoise = 2; // Higher = trust DMP less, smoother output

// ==================== I2C Pins (Custom) ====================
const int I2C_SDA = 32;
const int I2C_SCL = 33;

// ==================== L298N Motor Driver Pins ====================
// Motor A (Left Motor)
const int ENA = 25;   // PWM speed control for Motor A
const int IN1 = 23;   // Direction pin 1 for Motor A
const int IN2 = 22;   // Direction pin 2 for Motor A

// Motor B (Right Motor)  
const int ENB = 26;   // PWM speed control for Motor B
const int IN3 = 21;   // Direction pin 1 for Motor B
const int IN4 = 19;   // Direction pin 2 for Motor B

// PWM Configuration
const int PWM_Frequency = 5000;
const int PWM_Resolution = 8;

// ==================== PID Output Configuration ====================
#define PID_OUTPUT_DEADBAND 3.5   // Lower = more responsive at small angles
#define MAX_PID_OUTPUT    170.0   // Higher max for more power when needed

// ==================== Motor Configuration ====================
#define MOTOR_DEADZONE    35      // Lower = motors respond faster to small corrections
#define MOTOR_MAX_PWM     140     // Maximum motor speed

// ==================== Control Variables ====================
float kP = 35.0;
float kI = 0.1;
float kD = 15;
float setPoint = -0.2;

bool balanceMode = false;
bool imuCalibrated = false;
int manualControl = 0;

bool forwardInput = false;
bool reverseInput = false;
bool rotateLeftInput = false;
bool rotateRightInput = false;

float pitchAngle = 0;

// ==================== Web Page HTML ====================
const char* htmlPage = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Self-Balancing Robot</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body {
      font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
      background: linear-gradient(135deg, #1a1a2e 0%, #16213e 100%);
      color: #fff;
      min-height: 100vh;
      padding: 20px;
    }
    .container { max-width: 800px; margin: 0 auto; }
    h1 {
      text-align: center;
      margin-bottom: 20px;
      color: #00fff5;
      text-shadow: 0 0 10px rgba(0,255,245,0.5);
    }
    .card {
      background: rgba(255,255,255,0.1);
      backdrop-filter: blur(10px);
      border-radius: 15px;
      padding: 20px;
      margin-bottom: 20px;
      border: 1px solid rgba(255,255,255,0.1);
    }
    .card h2 { color: #00fff5; margin-bottom: 15px; font-size: 1.2em; }
    .status-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 15px; }
    .status-item {
      background: rgba(0,0,0,0.3);
      padding: 15px;
      border-radius: 10px;
      text-align: center;
    }
    .status-item label { display: block; color: #aaa; font-size: 0.9em; }
    .status-item .value { font-size: 1.8em; font-weight: bold; color: #00fff5; }
    .pid-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 15px; }
    .pid-item { margin-bottom: 10px; }
    .pid-item label { display: block; margin-bottom: 5px; color: #aaa; }
    .pid-item input {
      width: 100%;
      padding: 10px;
      border: none;
      border-radius: 8px;
      background: rgba(0,0,0,0.3);
      color: #fff;
      font-size: 1.1em;
    }
    .pid-item input:focus { outline: 2px solid #00fff5; background: rgba(0,0,0,0.5); }
    .btn-grid {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 10px;
      max-width: 300px;
      margin: 0 auto;
    }
    .btn {
      padding: 15px;
      border: none;
      border-radius: 10px;
      font-size: 1.2em;
      cursor: pointer;
      transition: all 0.3s;
    }
    .btn:hover { transform: scale(1.05); }
    .btn:active { transform: scale(0.95); }
    .btn-primary { background: #00fff5; color: #1a1a2e; }
    .btn-secondary { background: rgba(255,255,255,0.2); color: #fff; }
    .btn-danger { background: #ff4757; color: #fff; }
    .btn-success { background: #2ed573; color: #1a1a2e; }
    .btn-move { background: rgba(0,255,245,0.3); color: #00fff5; font-size: 1.5em; }
    .btn-move:hover { background: rgba(0,255,245,0.5); }
    .control-row {
      display: flex;
      gap: 15px;
      justify-content: center;
      flex-wrap: wrap;
      margin-top: 15px;
    }
    .mode-indicator { padding: 10px 20px; border-radius: 20px; font-weight: bold; }
    .mode-on { background: #2ed573; color: #1a1a2e; }
    .mode-off { background: #ff4757; color: #fff; }
    .calibration-status {
      text-align: center;
      padding: 10px;
      border-radius: 10px;
      margin-top: 10px;
    }
    .calibrated { background: rgba(46,213,115,0.3); color: #2ed573; }
    .not-calibrated { background: rgba(255,71,87,0.3); color: #ff4757; }
  </style>
</head>
<body>
  <div class="container">
    <h1>🤖 Self-Balancing Robot (DMP)</h1>
    
    <div class="card">
      <h2>📊 Status</h2>
      <div class="status-grid">
        <div class="status-item">
          <label>Pitch Angle</label>
          <div class="value" id="pitchAngle">0.0°</div>
        </div>
        <div class="status-item">
          <label>Set Point</label>
          <div class="value" id="setPointDisplay">0.0°</div>
        </div>
      </div>
      <div id="calibrationStatus" class="calibration-status not-calibrated">
        DMP Not Ready
      </div>
    </div>
    
    <div class="card">
      <h2>⚙️ PID Parameters</h2>
      <div class="pid-grid">
        <div class="pid-item">
          <label>Kp (Proportional)</label>
          <input type="number" id="kP" step="0.1" value="50.0">
        </div>
        <div class="pid-item">
          <label>Ki (Integral)</label>
          <input type="number" id="kI" step="0.01" value="0.5">
        </div>
        <div class="pid-item">
          <label>Kd (Derivative)</label>
          <input type="number" id="kD" step="0.01" value="0.8">
        </div>
        <div class="pid-item">
          <label>Set Point (°)</label>
          <input type="number" id="setPoint" step="0.1" value="0.0">
        </div>
      </div>
      <div class="control-row">
        <button class="btn btn-primary" onclick="updatePID()">Apply PID</button>
      </div>
    </div>
    
    <div class="card">
      <h2>🎮 Controls</h2>
      <div class="control-row">
        <button class="btn btn-success" onclick="toggleBalance(true)">Balance ON</button>
        <button class="btn btn-danger" onclick="toggleBalance(false)">Balance OFF</button>
        <button class="btn btn-secondary" onclick="calibrateIMU()">Recalibrate</button>
      </div>
      <div class="control-row">
        <span>Balance Mode: </span>
        <span id="balanceStatus" class="mode-indicator mode-off">OFF</span>
      </div>
    </div>
    
    <div class="card">
      <h2>🕹️ Movement</h2>
      <div class="btn-grid">
        <div></div>
        <button class="btn btn-move" onmousedown="move('forward')" onmouseup="move('stop')" ontouchstart="move('forward')" ontouchend="move('stop')">▲</button>
        <div></div>
        <button class="btn btn-move" onmousedown="move('left')" onmouseup="move('stop')" ontouchstart="move('left')" ontouchend="move('stop')">◄</button>
        <button class="btn btn-move" onclick="move('stop')">■</button>
        <button class="btn btn-move" onmousedown="move('right')" onmouseup="move('stop')" ontouchstart="move('right')" ontouchend="move('stop')">►</button>
        <div></div>
        <button class="btn btn-move" onmousedown="move('backward')" onmouseup="move('stop')" ontouchstart="move('backward')" ontouchend="move('stop')">▼</button>
        <div></div>
      </div>
    </div>
  </div>
  
  <script>
    // Track which input is currently focused
    let activeInput = null;
    // Pause updates temporarily when applying PID
    let pauseUpdates = false;
    
    // Add focus/blur listeners to all inputs
    document.querySelectorAll('input').forEach(input => {
      input.addEventListener('focus', () => { activeInput = input.id; });
      input.addEventListener('blur', () => { 
        // Delay clearing activeInput to prevent race condition with Apply button
        setTimeout(() => { if (!pauseUpdates) activeInput = null; }, 200);
      });
    });
    
    // Fetch status every 200ms (slower to reduce conflicts)
    setInterval(fetchStatus, 200);
    
    function fetchStatus() {
      // Skip update if paused
      if (pauseUpdates) return;
      
      fetch('/status')
        .then(response => response.json())
        .then(data => {
          document.getElementById('pitchAngle').textContent = data.pitch.toFixed(1) + '°';
          document.getElementById('setPointDisplay').textContent = data.setPoint.toFixed(1) + '°';
          
          const balanceStatus = document.getElementById('balanceStatus');
          if (data.balanceMode) {
            balanceStatus.textContent = 'ON';
            balanceStatus.className = 'mode-indicator mode-on';
          } else {
            balanceStatus.textContent = 'OFF';
            balanceStatus.className = 'mode-indicator mode-off';
          }
          
          const calibStatus = document.getElementById('calibrationStatus');
          if (data.dmpReady) {
            calibStatus.textContent = '✓ DMP Ready';
            calibStatus.className = 'calibration-status calibrated';
          } else {
            calibStatus.textContent = '✗ DMP Not Ready';
            calibStatus.className = 'calibration-status not-calibrated';
          }
          
          // Only update input fields if not paused and not focused
          if (!pauseUpdates && activeInput !== 'kP') document.getElementById('kP').value = data.kP;
          if (!pauseUpdates && activeInput !== 'kI') document.getElementById('kI').value = data.kI;
          if (!pauseUpdates && activeInput !== 'kD') document.getElementById('kD').value = data.kD;
          if (!pauseUpdates && activeInput !== 'setPoint') document.getElementById('setPoint').value = data.setPoint;
        })
        .catch(err => console.log('Status fetch error:', err));
    }
    
    function updatePID() {
      // Pause auto-updates
      pauseUpdates = true;
      
      const kP = document.getElementById('kP').value;
      const kI = document.getElementById('kI').value;
      const kD = document.getElementById('kD').value;
      const setPoint = document.getElementById('setPoint').value;
      
      console.log('Sending PID:', kP, kI, kD, setPoint);
      
      fetch('/pid?kP=' + kP + '&kI=' + kI + '&kD=' + kD + '&setPoint=' + setPoint)
        .then(response => response.text())
        .then(data => {
          console.log('PID updated:', data);
          alert('PID Updated!\nkP=' + kP + ', kI=' + kI + ', kD=' + kD + ', setPoint=' + setPoint);
          // Resume updates after a short delay
          setTimeout(() => { pauseUpdates = false; }, 500);
        })
        .catch(err => {
          console.log('Error:', err);
          pauseUpdates = false;
        });
    }
    
    function toggleBalance(state) {
      fetch('/balance?state=' + (state ? 1 : 0))
        .then(response => response.text())
        .then(data => console.log('Balance:', data));
    }
    
    function calibrateIMU() {
      alert('Recalibrating DMP... Hold the robot still!');
      fetch('/calibrate')
        .then(response => response.text())
        .then(data => console.log('Calibration:', data));
    }
    
    function move(direction) {
      fetch('/move?dir=' + direction)
        .then(response => response.text())
        .then(data => console.log('Move:', data));
    }
  </script>
</body>
</html>
)rawliteral";

// ==================== Setup ====================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n=== Self-Balancing Robot with Web Server (MPU6050 DMP) ===");
  
  setupMotors();
  pinMode(2, OUTPUT);
  
  // Initialize I2C with custom pins
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  
  initializeMPU();
  connectWiFi();
  setupWebServer();
  
  server.begin();
  Serial.println("Web server started!");
  Serial.print("Open browser to: http://");
  Serial.println(WiFi.localIP());
  
  timePrev2 = millis();
}

// ==================== MPU6050 DMP Initialization ====================
void initializeMPU() {
  Serial.println("Initializing MPU6050...");
  mpu.initialize();
  
  pinMode(MPU_INTERRUPT_PIN, INPUT);
  
  Serial.println("Testing MPU6050 connection...");
  if (mpu.testConnection()) {
    Serial.println("MPU6050 connection successful!");
  } else {
    Serial.println("MPU6050 connection failed!");
    while (1) {
      digitalWrite(2, !digitalRead(2));
      delay(100);
    }
  }
  
  Serial.println("Initializing DMP...");
  devStatus = mpu.dmpInitialize();
  
  // Apply calibrated offsets (calibrated on 2025-12-26)
  mpu.setXGyroOffset(10);
  mpu.setYGyroOffset(-22);
  mpu.setZGyroOffset(7);
  mpu.setXAccelOffset(-849);
  mpu.setYAccelOffset(-665);
  mpu.setZAccelOffset(-590);
  
  if (devStatus == 0) {
    Serial.println("Calibrating MPU6050... Keep the robot still!");
    digitalWrite(2, HIGH);
    mpu.CalibrateAccel(6);
    mpu.CalibrateGyro(6);
    mpu.PrintActiveOffsets();
    digitalWrite(2, LOW);
    
    Serial.println("Enabling DMP...");
    mpu.setDMPEnabled(true);
    
    Serial.print("Enabling interrupt on GPIO ");
    Serial.println(MPU_INTERRUPT_PIN);
    attachInterrupt(digitalPinToInterrupt(MPU_INTERRUPT_PIN), dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();
    
    dmpReady = true;
    imuCalibrated = true;
    
    packetSize = mpu.dmpGetFIFOPacketSize();
    Serial.print("DMP packet size: ");
    Serial.println(packetSize);
    Serial.println("DMP ready!");
  } else {
    Serial.print("DMP Initialization failed (code ");
    Serial.print(devStatus);
    Serial.println(")");
  }
}

// ==================== L298N Motor Setup ====================
void setupMotors() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // New ESP32 Arduino Core 3.x API
  ledcAttach(ENA, PWM_Frequency, PWM_Resolution);
  ledcAttach(ENB, PWM_Frequency, PWM_Resolution);
  
  stopMotors();
}

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  ledcWrite(ENA, 0);
  
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  ledcWrite(ENB, 0);
}

// ==================== WiFi Connection ====================
void connectWiFi() {
  Serial.print("Connecting to WiFi");
  WiFi.begin(ssid, password);
  
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(500);
    Serial.print(".");
    digitalWrite(2, !digitalRead(2));
    attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi Connected!");
    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());
    digitalWrite(2, HIGH);
  } else {
    Serial.println("\nWiFi Connection Failed!");
    WiFi.softAP("BalanceBot", "12345678");
    Serial.print("AP IP Address: ");
    Serial.println(WiFi.softAPIP());
  }
}

// ==================== Web Server Setup ====================
void setupWebServer() {
  server.on("/", HTTP_GET, []() {
    server.send(200, "text/html", htmlPage);
  });
  
  server.on("/status", HTTP_GET, []() {
    String json = "{";
    json += "\"pitch\":" + String(pitchAngle, 2) + ",";
    json += "\"setPoint\":" + String(setPoint, 2) + ",";
    json += "\"kP\":" + String(kP, 2) + ",";
    json += "\"kI\":" + String(kI, 3) + ",";
    json += "\"kD\":" + String(kD, 3) + ",";
    json += "\"balanceMode\":" + String(balanceMode ? "true" : "false") + ",";
    json += "\"dmpReady\":" + String(dmpReady ? "true" : "false");
    json += "}";
    server.send(200, "application/json", json);
  });
  
  server.on("/pid", HTTP_GET, []() {
    if (server.hasArg("kP")) kP = server.arg("kP").toFloat();
    if (server.hasArg("kI")) kI = server.arg("kI").toFloat();
    if (server.hasArg("kD")) kD = server.arg("kD").toFloat();
    if (server.hasArg("setPoint")) setPoint = server.arg("setPoint").toFloat();
    
    Serial.printf("PID Updated: kP=%.2f, kI=%.3f, kD=%.3f, setPoint=%.2f\n", kP, kI, kD, setPoint);
    server.send(200, "text/plain", "PID Updated");
  });
  
  server.on("/balance", HTTP_GET, []() {
    if (server.hasArg("state")) {
      balanceMode = server.arg("state").toInt() == 1;
      Serial.printf("Balance Mode: %s\n", balanceMode ? "ON" : "OFF");
      if (!balanceMode) stopMotors();
    }
    server.send(200, "text/plain", balanceMode ? "Balance ON" : "Balance OFF");
  });
  
  server.on("/calibrate", HTTP_GET, []() {
    server.send(200, "text/plain", "Recalibrating...");
    stopMotors();
    delay(500);
    Serial.println("Recalibrating MPU6050...");
    mpu.CalibrateAccel(6);
    mpu.CalibrateGyro(6);
    mpu.PrintActiveOffsets();
    Serial.println("Recalibration complete!");
  });
  
  server.on("/move", HTTP_GET, []() {
    String dir = server.arg("dir");
    forwardInput = false;
    reverseInput = false;
    rotateLeftInput = false;
    rotateRightInput = false;
    
    if (dir == "forward") forwardInput = true;
    else if (dir == "backward") reverseInput = true;
    else if (dir == "left") rotateLeftInput = true;
    else if (dir == "right") rotateRightInput = true;
    
    server.send(200, "text/plain", "Move: " + dir);
  });
}

// ==================== L298N Motor Control ====================
void Motor_A_Speed(int speed) {
  speed = constrain(speed, -255, 255);
  
  if (speed > 0) {
    // Forward - INVERTED
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    ledcWrite(ENA, speed);
  } else if (speed < 0) {
    // Reverse - INVERTED
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    ledcWrite(ENA, abs(speed));
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    ledcWrite(ENA, 0);
  }
}

void Motor_B_Speed(int speed) {
  speed = constrain(speed, -255, 255);
  
  if (speed > 0) {
    // Forward - INVERTED
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    ledcWrite(ENB, speed);
  } else if (speed < 0) {
    // Reverse - INVERTED
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    ledcWrite(ENB, abs(speed));
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    ledcWrite(ENB, 0);
  }
}

// ==================== Read DMP Data ====================
bool readDMPData() {
  if (!dmpReady) return false;
  
  mpuIntStatus = mpu.getIntStatus();
  fifoCount = mpu.getFIFOCount();
  
  if ((mpuIntStatus & 0x10) || fifoCount == 1024) {
    mpu.resetFIFO();
    Serial.println("FIFO overflow!");
    return false;
  }
  
  if (mpuIntStatus & 0x02) {
    while (fifoCount < packetSize) {
      fifoCount = mpu.getFIFOCount();
    }
    
    mpu.getFIFOBytes(fifoBuffer, packetSize);
    fifoCount -= packetSize;
    
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    
    // Get raw DMP pitch angle
    float dmpPitch = ypr[1] * 180 / M_PI;
    
    // Calculate time delta for Kalman filter
    timeCurrent = millis();
    timeDelta = timeCurrent - timePrev;
    timePrev = timeCurrent;
    if (timeDelta == 0) timeDelta = 1;
    
    // Apply Kalman filter as secondary smoothing
    kalmanFilter(dmpPitch, timeDelta);
    
    // Use Kalman-filtered pitch angle
    pitchAngle = kalmanPitch;
    
    return true;
  }
  
  return false;
}

// ==================== Kalman Filter (Secondary Smoothing) ====================
void kalmanFilter(float measurement, float dt) {
  float dtSec = dt / 1000.0;
  
  // Predict step - use gyro rate if available, otherwise just add uncertainty
  // Since DMP already fuses gyro, we just increase uncertainty over time
  kalmanPitchUncertainty += kalmanProcessNoise;
  
  // Update step - correct prediction with measurement
  float kalmanGain = kalmanPitchUncertainty / (kalmanPitchUncertainty + kalmanMeasurementNoise);
  kalmanPitch = kalmanPitch + kalmanGain * (measurement - kalmanPitch);
  kalmanPitchUncertainty = (1 - kalmanGain) * kalmanPitchUncertainty;
}

// ==================== Balance Control ====================
void balanceControls() {
  static float proportional;
  static float integral;
  static float derivative;
  static float signalOutput;
  static float currentAngle;
  static float previousAngle;
  
  if (!readDMPData()) return;
  
  currentAngle = pitchAngle;

  timeCurrent2 = millis();
  timeDelta2 = timeCurrent2 - timePrev2;
  timePrev2 = millis();

  if (timeDelta2 == 0) timeDelta2 = 1;

  float error = setPoint - currentAngle;
  proportional = kP * error;
  integral = constrain(integral + (kI * error * timeDelta2 / 1000.0), -MAX_PID_OUTPUT, MAX_PID_OUTPUT);
  derivative = -kD * (currentAngle - previousAngle) / (timeDelta2 / 1000.0);
  
  // Calculate raw PID output
  float rawOutput = proportional + integral + derivative;
  
  // Apply deadband - if output is very small, set to 0
  if (abs(rawOutput) < PID_OUTPUT_DEADBAND) {
    signalOutput = 0;
  } else {
    // Constrain to max output
    signalOutput = constrain(rawOutput, -MAX_PID_OUTPUT, MAX_PID_OUTPUT);
  }
  
  // Apply motor deadzone - minimum PWM to overcome static friction
  int motorOutput;
  if (signalOutput == 0) {
    motorOutput = 0;
  } else if (signalOutput > 0) {
    // Map positive output: add deadzone, cap at max
    motorOutput = map(signalOutput, 0, MAX_PID_OUTPUT, MOTOR_DEADZONE, MOTOR_MAX_PWM);
  } else {
    // Map negative output: add deadzone (negative), cap at max
    motorOutput = map(signalOutput, -MAX_PID_OUTPUT, 0, -MOTOR_MAX_PWM, -MOTOR_DEADZONE);
  }
  
  previousAngle = currentAngle;

  int movementOffset = 20;
  
  if (forwardInput) {
    Motor_A_Speed(motorOutput + movementOffset);
    Motor_B_Speed(motorOutput + movementOffset);
  } else if (reverseInput) {
    Motor_A_Speed(motorOutput - movementOffset);
    Motor_B_Speed(motorOutput - movementOffset);
  } else if (rotateLeftInput) {
    Motor_A_Speed(motorOutput - movementOffset);
    Motor_B_Speed(motorOutput + movementOffset);
  } else if (rotateRightInput) {
    Motor_A_Speed(motorOutput + movementOffset);
    Motor_B_Speed(motorOutput - movementOffset);
  } else {
    Motor_A_Speed(motorOutput);
    Motor_B_Speed(motorOutput);
  }

  if (!balanceMode) {
    proportional = 0;
    integral = 0;
    derivative = 0;
    signalOutput = 0;
    currentAngle = 0;
    previousAngle = 0;
  }
}

// ==================== Main Loop ====================
void loop() {
  server.handleClient();
  
  if (balanceMode) {
    if (mpuInterrupt || true) {
      mpuInterrupt = false;
      balanceControls();
    }
  } else {
    readDMPData();
    Motor_A_Speed(manualControl);
    Motor_B_Speed(manualControl);
  }
  
  yield();
}