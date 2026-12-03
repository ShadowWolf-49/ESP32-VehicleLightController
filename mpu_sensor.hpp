#pragma once

#include <Arduino.h>
#include <cstdint>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "config.hpp"

// ============================================================================
// RAM-Cached Snapshot of Active MPU6050 Calibration Offsets
// ============================================================================
struct MpuCalibrationData {
    bool  calibrated    = false; // True once valid offsets have been loaded or calibrated
    float gravity       = 9.81f; // Local measured gravity magnitude (m/s^2)
    float accelBiasX    = 0.0f;  // Accelerometer X-axis drift offset (m/s^2)
    float accelBiasY    = 0.0f;  // Accelerometer Y-axis drift offset (m/s^2)
    float accelBiasZ    = 0.0f;  // Accelerometer Z-axis gravity-compensated offset (m/s^2)
    float gyroBiasX     = 0.0f;  // Gyroscope X-axis zero-rate offset (rad/s)
    float gyroBiasY     = 0.0f;  // Gyroscope Y-axis zero-rate offset (rad/s)
    float gyroBiasZ     = 0.0f;  // Gyroscope Z-axis zero-rate offset (rad/s)
    float mountPitchRad = 0.0f;  // Static chassis mounting pitch angle (radians)
    float mountPitchDeg = 0.0f;  // Static chassis mounting pitch angle (degrees)
};

// ============================================================================
// 6-Axis IMU (MPU6050) Telemetry & Auto-Brake / Auto-Cancel Controller
// ============================================================================
struct MpuController {
    /**
     * @brief Initializes I2C communication with the MPU6050, loads NVS calibration
     *        offsets (or runs initial calibration), and starts the telemetry task.
     */
    esp_err_t begin(UBaseType_t taskPriority = kMpuTaskPriority,
                    uint32_t stackSize = kMpuTaskStack,
                    BaseType_t coreId = kMpuTaskCore) const;

    /**
     * @brief Triggers a 6-axis static calibration routine safely while pausing
     *        background I2C polling, saves offsets to NVS, and emits CMD_CALIBRATED.
     */
    bool calibrate() const;

    /**
     * @brief Keeps MPU brake interlocks synced with physical brake pedal state.
     */
    void setPhysicalBrakePressed(bool pressed) const noexcept;

    /**
     * @brief Keeps MPU yaw integrator synced with current turn signal state.
     */
    void setActiveTurnSignal(EventType signalCmd) const noexcept;

    /**
     * @brief Places the MPU6050 hardware registers into low-power sleep or wakes it up
     *        safely via mailbox so I2C transactions never collide across tasks.
     */
    void setSleep(bool sleep) const noexcept;

    /**
     * @brief Status and RAM-cached calibration queries for web dashboard & diagnostics.
     */
    bool isAvailable() const noexcept;
    bool isBrakeActive() const noexcept;
    float mountPitchDeg() const noexcept;
    MpuCalibrationData getCalibrationData() const noexcept;
    String getCalibrationJson() const;
    UBaseType_t stackWordsRemaining() const noexcept;
};

// Global MPU controller instance (Defined in mpu_sensor.cpp)
extern MpuController mpuSensor;
