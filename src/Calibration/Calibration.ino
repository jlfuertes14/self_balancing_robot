//***********************************************************************************************
//  MPU6050 Calibration Sketch for ESP32 - DMP Compatible
//  
//  Based on Jeff Rowberg's i2cdevlib calibration code
//  Outputs offsets compatible with the jrowberg MPU6050 library
//
//  INSTRUCTIONS:
//  1. Upload this sketch to your ESP32
//  2. Place the robot on a FLAT, LEVEL surface
//  3. DO NOT MOVE the robot during calibration
//  4. Wait for calibration to complete (~15 seconds)
//  5. Copy the offset values from Serial Monitor
//  6. Apply these offsets to your self_balancing_robot.ino
//
//  Hardware Configuration (matches self_balancing_robot.ino):
//  - MPU6050 SDA: GPIO 32
//  - MPU6050 SCL: GPIO 33
//
//  Required Libraries (from jrowberg/i2cdevlib):
//  - I2Cdev
//  - MPU6050
//
//***********************************************************************************************

#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"

// I2C Configuration - MATCH YOUR ROBOT'S WIRING
#define MPU6050_SDA       32
#define MPU6050_SCL       33

// Create MPU6050 object
MPU6050 mpu;

// Calibration variables
int16_t ax, ay, az, gx, gy, gz;

// Mean values
long ax_offset, ay_offset, az_offset;
long gx_offset, gy_offset, gz_offset;

// Calibration settings
const int buffersize = 1000;     // Readings per calibration cycle
const int acel_deadzone = 8;     // Accelerometer deadzone
const int gyro_deadzone = 1;     // Gyroscope deadzone

//=================================================================================================
// CALIBRATION FUNCTION
//=================================================================================================
void meansensors() {
    long i = 0;
    long buff_ax = 0, buff_ay = 0, buff_az = 0;
    long buff_gx = 0, buff_gy = 0, buff_gz = 0;

    while (i < (buffersize + 101)) {
        mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
        
        if (i > 100 && i <= (buffersize + 100)) {
            buff_ax += ax;
            buff_ay += ay;
            buff_az += az;
            buff_gx += gx;
            buff_gy += gy;
            buff_gz += gz;
        }
        if (i == (buffersize + 100)) {
            ax_offset = buff_ax / buffersize;
            ay_offset = buff_ay / buffersize;
            az_offset = buff_az / buffersize;
            gx_offset = buff_gx / buffersize;
            gy_offset = buff_gy / buffersize;
            gz_offset = buff_gz / buffersize;
        }
        i++;
        delay(2);
    }
}

void calibration() {
    ax_offset = -ax_offset / 8;
    ay_offset = -ay_offset / 8;
    az_offset = (16384 - az_offset) / 8;

    gx_offset = -gx_offset / 4;
    gy_offset = -gy_offset / 4;
    gz_offset = -gz_offset / 4;
    
    while (1) {
        int ready = 0;
        mpu.setXAccelOffset(ax_offset);
        mpu.setYAccelOffset(ay_offset);
        mpu.setZAccelOffset(az_offset);
        mpu.setXGyroOffset(gx_offset);
        mpu.setYGyroOffset(gy_offset);
        mpu.setZGyroOffset(gz_offset);

        meansensors();
        Serial.print(".");

        if (abs(ax_offset) <= acel_deadzone) ready++;
        else ax_offset = ax_offset - ax / acel_deadzone;

        if (abs(ay_offset) <= acel_deadzone) ready++;
        else ay_offset = ay_offset - ay / acel_deadzone;

        if (abs(16384 - az_offset) <= acel_deadzone) ready++;
        else az_offset = az_offset + (16384 - az) / acel_deadzone;

        if (abs(gx_offset) <= gyro_deadzone) ready++;
        else gx_offset = gx_offset - gx / (gyro_deadzone + 1);

        if (abs(gy_offset) <= gyro_deadzone) ready++;
        else gy_offset = gy_offset - gy / (gyro_deadzone + 1);

        if (abs(gz_offset) <= gyro_deadzone) ready++;
        else gz_offset = gz_offset - gz / (gyro_deadzone + 1);

        if (ready == 6) break;
    }
}

//=================================================================================================
// SETUP
//=================================================================================================
void setup() {
    Serial.begin(115200);
    delay(1000);
    
    Serial.println("\n\n========================================");
    Serial.println("  MPU6050 DMP Calibration Tool");
    Serial.println("  (jrowberg/i2cdevlib compatible)");
    Serial.println("========================================\n");
    
    // Initialize I2C with custom pins
    Wire.begin(MPU6050_SDA, MPU6050_SCL);
    Wire.setClock(400000);
    
    Serial.printf("I2C initialized on SDA=%d, SCL=%d\n", MPU6050_SDA, MPU6050_SCL);
    
    // Initialize MPU6050
    Serial.println("Initializing MPU6050...");
    mpu.initialize();
    
    // Verify connection
    Serial.print("Testing connection... ");
    if (mpu.testConnection()) {
        Serial.println("OK!"); 
    } else {
        Serial.println("FAILED!");
        Serial.println("Check wiring and try again!");
        while (1) { delay(1000); }
    }
    
    Serial.println("\n========================================");
    Serial.println("  CALIBRATION STARTING");
    Serial.println("========================================");
    Serial.println("⚠️  DO NOT MOVE THE SENSOR!");
    Serial.println("⚠️  Keep on a flat, level surface!");
    Serial.println("----------------------------------------");
    
    delay(2000);
    
    // Reset offsets
    mpu.setXAccelOffset(0);
    mpu.setYAccelOffset(0);
    mpu.setZAccelOffset(0);
    mpu.setXGyroOffset(0);
    mpu.setYGyroOffset(0);
    mpu.setZGyroOffset(0);
    
    Serial.println("\nReading sensors for the first time...");
    meansensors();
    
    Serial.println("\nCalculating offsets (this takes ~15 seconds)");
    calibration();
    
    Serial.println("\n\n========================================");
    Serial.println("  CALIBRATION COMPLETE!");
    Serial.println("========================================\n");
    
    // Get final offsets from the MPU
    int16_t finalAxOff = mpu.getXAccelOffset();
    int16_t finalAyOff = mpu.getYAccelOffset();
    int16_t finalAzOff = mpu.getZAccelOffset();
    int16_t finalGxOff = mpu.getXGyroOffset();
    int16_t finalGyOff = mpu.getYGyroOffset();
    int16_t finalGzOff = mpu.getZGyroOffset();
    
    Serial.println("📋 YOUR MPU6050 OFFSETS:");
    Serial.println("----------------------------------------");
    Serial.printf("  Accel X Offset: %d\n", finalAxOff);
    Serial.printf("  Accel Y Offset: %d\n", finalAyOff);
    Serial.printf("  Accel Z Offset: %d\n", finalAzOff);
    Serial.printf("  Gyro X Offset:  %d\n", finalGxOff);
    Serial.printf("  Gyro Y Offset:  %d\n", finalGyOff);
    Serial.printf("  Gyro Z Offset:  %d\n", finalGzOff);
    Serial.println("----------------------------------------\n");
    
    Serial.println("📝 COPY THESE LINES to self_balancing_robot.ino:");
    Serial.println("   (Replace the placeholder values near line 70)");
    Serial.println("----------------------------------------");
    Serial.printf("#define GYRO_OFFSET_X     %d\n", finalGxOff);
    Serial.printf("#define GYRO_OFFSET_Y     %d\n", finalGyOff);
    Serial.printf("#define GYRO_OFFSET_Z     %d\n", finalGzOff);
    Serial.printf("#define ACCEL_OFFSET_X    %d\n", finalAxOff);
    Serial.printf("#define ACCEL_OFFSET_Y    %d\n", finalAyOff);
    Serial.printf("#define ACCEL_OFFSET_Z    %d\n", finalAzOff);
    Serial.println("----------------------------------------\n");
    
    Serial.println("✅ Verify final sensor readings (should be close to target):");
    meansensors();
    Serial.printf("  Accel: [%ld, %ld, %ld] (target: [0, 0, 16384])\n", ax_offset, ay_offset, az_offset);
    Serial.printf("  Gyro:  [%ld, %ld, %ld] (target: [0, 0, 0])\n", gx_offset, gy_offset, gz_offset);
    
    Serial.println("\n🔄 Reset the ESP32 to run calibration again if needed.");
}

//=================================================================================================
// LOOP
//=================================================================================================
void loop() {
    // Show live readings after calibration
    static unsigned long lastPrint = 0;
    if (millis() - lastPrint >= 500) {
        lastPrint = millis();
        mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
        Serial.printf("Live: AX=%6d AY=%6d AZ=%6d | GX=%6d GY=%6d GZ=%6d\n",
                      ax, ay, az, gx, gy, gz);
    }
}
