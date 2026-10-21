#include "MPU9250Calibrator.h"

MPU9250Calibrator::MPU9250Calibrator() : wireInstance(&Wire) {}

bool MPU9250Calibrator::begin(uint8_t sdaPin, uint8_t sclPin, uint32_t i2cClock) {
    wireInstance->begin(sdaPin, sclPin, i2cClock);
    sensor.setWire(wireInstance);

    uint8_t sensorId = 0;
    if (sensor.readId(&sensorId) != 0) {
        Serial.println("[ERROR] MPU9250 does not respond on I2C bus!");
        return false;
    }

    sensor.beginAccel();
    sensor.beginGyro();
    sensor.beginMag();

    Serial.printf("[OK] MPU9250 detected. Sensor ID: 0x%X\n", sensorId);
    return true;
}

void MPU9250Calibrator::calibrateGyro(uint16_t sampleCount) {
    Serial.println("\n--- [1/3] GYROSCOPE CALIBRATION ---");
    Serial.println("Make sure the sensor in static condition on a flat surface.");
    delay(2000);

    float sumX = 0, sumY = 0, sumZ = 0;

    for (uint16_t i = 0; i < sampleCount; ++i) {
        if (sensor.gyroUpdate() == 0) {
            sumX += sensor.gyroX();
            sumY += sensor.gyroY();
            sumZ += sensor.gyroZ();
        }
        if (i % (sampleCount / 20) == 0) {
            printProgressBar(i, sampleCount);
        }
        delay(3);
    }
    printProgressBar(sampleCount, sampleCount);
    Serial.println();

    offsets.gyroX = sumX / sampleCount;
    offsets.gyroY = sumY / sampleCount;
    offsets.gyroZ = sumZ / sampleCount;

    Serial.printf("Offset Gyro -> X: %.3f, Y: %.3f, Z: %.3f dps\n", 
                  offsets.gyroX, offsets.gyroY, offsets.gyroZ);
}

void MPU9250Calibrator::calibrateAccel(uint16_t sampleCount) {
    Serial.println("\n--- [2/3] ACCELEROMETER CALIBRATION ---");
    Serial.println("Make sure the sensor is placed flat horizontally (Z-axis pointing upwards / +1.0g).");
    delay(2000);

    float sumX = 0, sumY = 0, sumZ = 0;

    for (uint16_t i = 0; i < sampleCount; ++i) {
        if (sensor.accelUpdate() == 0) {
            sumX += sensor.accelX();
            sumY += sensor.accelY();
            sumZ += sensor.accelZ();
        }
        if (i % (sampleCount / 20) == 0) {
            printProgressBar(i, sampleCount);
        }
        delay(3);
    }
    printProgressBar(sampleCount, sampleCount);
    Serial.println();

    offsets.accelX = sumX / sampleCount;
    offsets.accelY = sumY / sampleCount;
    offsets.accelZ = (sumZ / sampleCount) - 1.0f; // Menghilangkan komponen gravitasi 1g

    Serial.printf("Offset Accel -> X: %.4f, Y: %.4f, Z: %.4f g\n", 
                  offsets.accelX, offsets.accelY, offsets.accelZ);
}

void MPU9250Calibrator::calibrateMag(uint32_t durationMs) {
    Serial.println("\n--- [3/3] MAGNETOMETER CALIBRATION (COMPASS) ---");
    Serial.println("ROTATE the sensor in ALL DIRECTIONS (8-shaped motion / sphere) until finished!");
    
    for (int i = 3; i > 0; --i) {
        Serial.printf("Starting in %d...\n", i);
        delay(1000);
    }

    sensor.magUpdate();
    float minX = sensor.magX(), maxX = minX;
    float minY = sensor.magY(), maxY = minY;
    float minZ = sensor.magZ(), maxZ = minZ;

    uint32_t startMs = millis();
    while (millis() - startMs < durationMs) {
        if (sensor.magUpdate() == 0) {
            float x = sensor.magX();
            float y = sensor.magY();
            float z = sensor.magZ();

            if (x < minX) minX = x;
            if (x > maxX) maxX = x;
            if (y < minY) minY = y;
            if (y > maxY) maxY = y;
            if (z < minZ) minZ = z;
            if (z > maxZ) maxZ = z;
        }

        uint32_t elapsed = millis() - startMs;
        if (elapsed % 500 < 20) {
            printProgressBar(elapsed, durationMs);
        }
        delay(20);
    }
    printProgressBar(durationMs, durationMs);
    Serial.println();

    // Sesuai konvensi MPU9250_asukiaaa: magOffset = -(Max + Min) / 2
    offsets.magX = -((maxX + minX) / 2.0f);
    offsets.magY = -((maxY + minY) / 2.0f);
    offsets.magZ = -((maxZ + minZ) / 2.0f);

    // Terapkan langsung ke driver library
    sensor.magXOffset = offsets.magX;
    sensor.magYOffset = offsets.magY;
    sensor.magZOffset = offsets.magZ;

    Serial.printf("Offset Mag -> X: %.2f, Y: %.2f, Z: %.2f uT\n", 
                  offsets.magX, offsets.magY, offsets.magZ);
}

void MPU9250Calibrator::update() {
    sensor.accelUpdate();
    sensor.gyroUpdate();
    sensor.magUpdate();
}

float MPU9250Calibrator::getAccelX() const { return sensor.accelX() - offsets.accelX; }
float MPU9250Calibrator::getAccelY() const { return sensor.accelY() - offsets.accelY; }
float MPU9250Calibrator::getAccelZ() const { return sensor.accelZ() - offsets.accelZ; }

float MPU9250Calibrator::getGyroX() const { return sensor.gyroX() - offsets.gyroX; }
float MPU9250Calibrator::getGyroY() const { return sensor.gyroY() - offsets.gyroY; }
float MPU9250Calibrator::getGyroZ() const { return sensor.gyroZ() - offsets.gyroZ; }

float MPU9250Calibrator::getMagX() const { return sensor.magX(); } // sudah terkompensasi magXOffset
float MPU9250Calibrator::getMagY() const { return sensor.magY(); }
float MPU9250Calibrator::getMagZ() const { return sensor.magZ(); }

void MPU9250Calibrator::printCalibrationCode() const {
    Serial.println("\n========================================================");
    Serial.println("  CALIBRATION RESULTS - COPY TO YOUR MAIN CODE");
    Serial.println("========================================================");
    Serial.println("// Initialize Sensor Offsets");
    Serial.printf("const float ACCEL_OFFSET_X = %.4ff;\n", offsets.accelX);
    Serial.printf("const float ACCEL_OFFSET_Y = %.4ff;\n", offsets.accelY);
    Serial.printf("const float ACCEL_OFFSET_Z = %.4ff;\n\n", offsets.accelZ);

    Serial.printf("const float GYRO_OFFSET_X  = %.3ff;\n", offsets.gyroX);
    Serial.printf("const float GYRO_OFFSET_Y  = %.3ff;\n", offsets.gyroY);
    Serial.printf("const float GYRO_OFFSET_Z  = %.3ff;\n\n", offsets.gyroZ);

    Serial.println("// In the setup() function after beginMag():");
    Serial.printf("mySensor.magXOffset = %.2ff;\n", offsets.magX);
    Serial.printf("mySensor.magYOffset = %.2ff;\n", offsets.magY);
    Serial.printf("mySensor.magZOffset = %.2ff;\n", offsets.magZ);
    Serial.println("========================================================\n");
}

void MPU9250Calibrator::printProgressBar(uint16_t current, uint16_t total) const {
    const int barWidth = 30;
    float progress = (float)current / total;
    int pos = barWidth * progress;

    Serial.print("\r[");
    for (int i = 0; i < barWidth; ++i) {
        if (i < pos) Serial.print("=");
        else if (i == pos) Serial.print(">");
        else Serial.print(" ");
    }
    Serial.printf("] %3d%%", (int)(progress * 100));
}