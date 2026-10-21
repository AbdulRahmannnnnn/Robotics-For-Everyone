#ifndef MPU9250_CALIBRATOR_H
#define MPU9250_CALIBRATOR_H

#include <Arduino.h>
#include <Wire.h>
#include <MPU9250_asukiaaa.h>

struct CalibrationOffsets {
    // Accelerometer Bias (g)
    float accelX = 0.0f;
    float accelY = 0.0f;
    float accelZ = 0.0f;

    // Gyroscope Bias (deg/s)
    float gyroX = 0.0f;
    float gyroY = 0.0f;
    float gyroZ = 0.0f;

    // Magnetometer Hard-Iron Bias (uT)
    float magX = 0.0f;
    float magY = 0.0f;
    float magZ = 0.0f;
};

class MPU9250Calibrator {
public:
    MPU9250Calibrator();

    bool begin(uint8_t sdaPin = 21, uint8_t sclPin = 22, uint32_t i2cClock = 400000);

    // Proses Kalibrasi
    void calibrateGyro(uint16_t sampleCount = 1000);
    void calibrateAccel(uint16_t sampleCount = 1000);
    void calibrateMag(uint32_t durationMs = 15000);

    // Update & Pembacaan Data Terkalibrasi
    void update();
    float getAccelX() const;
    float getAccelY() const;
    float getAccelZ() const;

    float getGyroX() const;
    float getGyroY() const;
    float getGyroZ() const;

    float getMagX() const;
    float getMagY() const;
    float getMagZ() const;

    // Tampilkan Hasil Kode Siap Pakai
    void printCalibrationCode() const;

    CalibrationOffsets offsets;

private:
    MPU9250_asukiaaa sensor;
    TwoWire* wireInstance;

    void printProgressBar(uint16_t current, uint16_t total) const;
};

#endif // MPU9250_CALIBRATOR_H