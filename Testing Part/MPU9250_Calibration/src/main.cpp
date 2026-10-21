#include <Arduino.h>
#include "MPU9250Calibrator.h"

MPU9250Calibrator calibrator;

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("=========================================");
    Serial.println("   MPU9250 CALIBRATION SYSTEM (ESP32)    ");
    Serial.println("=========================================");

    if (!calibrator.begin(21, 22, 400000)) {
        Serial.println("Gagal menginisialisasi sensor. Periksa kabel!");
        while (true) { delay(1000); }
    }

    calibrator.calibrateGyro(1000);
    calibrator.calibrateAccel(1000);
    calibrator.calibrateMag(15000);

    calibrator.printCalibrationCode();

    Serial.println("Start Reading data real-time calibrated...\n");
    delay(2000);
}

void loop() {
    calibrator.update();

    Serial.printf("ACC [g] X: %6.2f | Y: %6.2f | Z: %6.2f  ||  "
                  "GYRO [dps] X: %6.2f | Y: %6.2f | Z: %6.2f  ||  "
                  "MAG [uT] X: %6.1f | Y: %6.1f | Z: %6.1f\n",
                  calibrator.getAccelX(), calibrator.getAccelY(), calibrator.getAccelZ(),
                  calibrator.getGyroX(), calibrator.getGyroY(), calibrator.getGyroZ(),
                  calibrator.getMagX(), calibrator.getMagY(), calibrator.getMagZ());

    delay(100);
}