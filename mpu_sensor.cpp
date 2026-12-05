#include "mpu_sensor.hpp"
#include "inputs.hpp"
#include "logging.hpp"
#include "storage.hpp"
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Preferences.h>
#include <Wire.h>
#include <cmath>
#include <cstdio>
#include "freertos/task.h"

namespace {
    constexpr const char* TAG           = "MPU";
    constexpr const char* NVS_NAMESPACE = "IMU_Cal";

    // ========================================================================
    // 1. Module-Private Hardware, Calibration & FreeRTOS Mailboxes
    // ========================================================================
    Adafruit_MPU6050 s_mpu;
    TaskHandle_t     s_taskHandle = nullptr;

    // 1-item FreeRTOS mailboxes for lock-free cross-core state sharing (zero volatile)
    QueueHandle_t s_calRequestedMailbox = nullptr; // bool: true when calibration is queued
    QueueHandle_t s_calibratingMailbox  = nullptr; // bool: true while calibration owns I2C bus
    QueueHandle_t s_brakeStateMailbox   = nullptr; // bool: true while MPU auto-brake is active
    QueueHandle_t s_physBrakeMailbox    = nullptr; // bool: true while physical brake pedal is held
    QueueHandle_t s_signalModeMailbox   = nullptr; // EventType: current active turn signal command
    QueueHandle_t s_calDataMailbox      = nullptr; // MpuCalibrationData: RAM cache of active offsets
    QueueHandle_t s_sleepCmdMailbox     = nullptr; // bool: true when supervisor requests MPU sleep

    bool s_available      = false;
    bool s_brakeAvailable = false;
    bool s_mpuSleeping    = false;

    // Active calibration biases and pitch state (used by telemetry task)
    float s_measuredGravity     = 9.81f;
    float s_accelBiasX          = 0.0f;
    float s_accelBiasY          = 0.0f;
    float s_accelBiasZ          = 0.0f;
    float s_gyroBiasX           = 0.0f;
    float s_gyroBiasY           = 0.0f;
    float s_gyroBiasZ           = 0.0f;
    float s_staticMountPitchRad = 0.0f;
    float s_staticMountPitchDeg = 0.0f;
    float s_vehiclePitchRad     = 0.0f;

    // Dynamic brake detection state (owned exclusively by telemetry task)
    float     s_filteredAccelY           = 0.0f;
    bool      s_brakeCandidate           = false;
    bool      s_emergencyCandidate       = false;
    bool      s_emergencyTriggeredInStop = false;
    bool      s_brakeReleaseCandidate    = false;
    uint32_t  s_brakeCandidateStart      = 0;
    uint32_t  s_emergCandidateStart      = 0;
    uint32_t  s_brakeReleaseStart        = 0;
    EventType s_lastMpuBrakeCmd          = CMD_AUTO_BRAKE_OFF;


    // Dynamic yaw turn-cancel state (owned exclusively by telemetry task)
    float    s_accumulatedYaw  = 0.0f;
    bool     s_turnInitiated   = false;
    uint32_t s_straightStartMs = 0;

    // ========================================================================
    // 2. Mailbox, Math & Event Queue Helpers
    // ========================================================================
    /**
     * @brief Peeks the current value stored in a 1-item FreeRTOS mailbox queue.
     */
    template <typename T>
    T peekMailbox(QueueHandle_t mailbox, T defaultVal) {
        T val = defaultVal;
        if (mailbox != nullptr) {
            xQueuePeek(mailbox, &val, 0);
        }
        return val;
    }

    /**
     * @brief Atomically overwrites the value stored in a 1-item FreeRTOS mailbox queue.
     */
    template <typename T>
    void writeMailbox(QueueHandle_t mailbox, T val) {
        if (mailbox != nullptr) {
            xQueueOverwrite(mailbox, &val);
        }
    }

    /**
     * @brief Syncs active calibration offsets into the RAM mailbox for instant web reads.
     */
    void publishCalibrationCache(bool isCalibrated) {
        MpuCalibrationData snapshot;
        snapshot.calibrated    = isCalibrated;
        snapshot.gravity       = s_measuredGravity;
        snapshot.accelBiasX    = s_accelBiasX;
        snapshot.accelBiasY    = s_accelBiasY;
        snapshot.accelBiasZ    = s_accelBiasZ;
        snapshot.gyroBiasX     = s_gyroBiasX;
        snapshot.gyroBiasY     = s_gyroBiasY;
        snapshot.gyroBiasZ     = s_gyroBiasZ;
        snapshot.mountPitchRad = s_staticMountPitchRad;
        snapshot.mountPitchDeg = s_staticMountPitchDeg;
        writeMailbox(s_calDataMailbox, snapshot);
    }

    /**
     * @brief Computes 3D Euclidean vector magnitude (sqrt(x^2 + y^2 + z^2)).
     */
    float vectorMagnitude(float x, float y, float z) {
        return sqrtf((x * x) + (y * y) + (z * z));
    }

    /**
     * @brief Pushes an MPU-generated EventType onto the central InputController queue.
     */
    void sendMpuEvent(EventType type) {
        QueueHandle_t q = inputs.queueHandle();
        if (q == nullptr) return;

        const ButtonEvent evt{type, 0};
        if (xQueueSend(q, &evt, 0) != pdTRUE) {
            sysLog.warn(TAG, "Event queue full! Dropped MPU event ID: %u", static_cast<unsigned>(type));
        }
    }

    // ========================================================================
    // 3. Static 6-Axis Calibration Routine
    // ========================================================================
    /**
     * @brief Captures static accel/gyro drift biases, validates chassis stability
     *        and mounting pitch limits, and commits offsets to NVS flash & RAM cache.
     */
    /**
     * @brief Captures static accel/gyro drift biases, validates chassis stability
     *        and mounting pitch limits, and commits offsets to NVS flash & RAM cache.
     */
    bool runCalibrationRoutine() {
        // Clamp sample count safely to [200..1000] in case a user enters an out-of-range value
        uint16_t sampleCount = mpuCalSamples;
        if (sampleCount < kMpuMinCalSamples) sampleCount = kMpuMinCalSamples;
        if (sampleCount > kMpuMaxCalSamples) sampleCount = kMpuMaxCalSamples;

        sysLog.info(TAG, "Static calibration starting (%u samples). Keep vehicle level and stationary...", sampleCount);
        vTaskDelay(pdMS_TO_TICKS(100));

        sensors_event_t accel, gyro, temp;
        float sumAX = 0.0f, sumAY = 0.0f, sumAZ = 0.0f;
        float sumGX = 0.0f, sumGY = 0.0f, sumGZ = 0.0f;
        float sumGravity = 0.0f;
        float minGravity = 1000.0f;
        float maxGravity = 0.0f;

        for (uint16_t i = 0; i < sampleCount; ++i) {
            s_mpu.getEvent(&accel, &gyro, &temp);

            sumAX += accel.acceleration.x;
            sumAY += accel.acceleration.y;
            sumAZ += accel.acceleration.z;
            sumGX += gyro.gyro.x;
            sumGY += gyro.gyro.y;
            sumGZ += gyro.gyro.z;

            const float gMag = vectorMagnitude(accel.acceleration.x, accel.acceleration.y, accel.acceleration.z);
            sumGravity += gMag;
            if (gMag < minGravity) minGravity = gMag;
            if (gMag > maxGravity) maxGravity = gMag;

            vTaskDelay(pdMS_TO_TICKS(10));
        }

        s_accelBiasX      = sumAX / sampleCount;
        s_accelBiasY      = sumAY / sampleCount;
        s_accelBiasZ      = sumAZ / sampleCount;
        s_gyroBiasX       = sumGX / sampleCount;
        s_gyroBiasY       = sumGY / sampleCount;
        s_gyroBiasZ       = sumGZ / sampleCount;
        s_measuredGravity = sumGravity / sampleCount;

        const float motionDelta = maxGravity - minGravity;
        const float dirY        = (vehicleYDirection < 0.0f) ? -1.0f : 1.0f;

        s_staticMountPitchRad = atan2f(s_accelBiasY * dirY, s_accelBiasZ);
        s_staticMountPitchDeg = s_staticMountPitchRad * (180.0f / PI);
        s_vehiclePitchRad     = s_staticMountPitchRad;
        s_accelBiasZ         -= s_measuredGravity;

        sysLog.info(TAG, "Offsets -> Accel: [%.4f, %.4f, %.4f] | Pitch: %.2f deg | Motion: %.4f",
                 s_accelBiasX, s_accelBiasY, s_accelBiasZ, s_staticMountPitchDeg, motionDelta);

        if (motionDelta > 1.0f) {
            sysLog.error(TAG, "Calibration FAILED: Excessive motion detected (%.4f m/s^2)", motionDelta);
            return false;
        }

        if (s_staticMountPitchDeg < kMpuMinMountPitchDeg || s_staticMountPitchDeg > kMpuMaxMountPitchDeg) {
            sysLog.error(TAG, "Calibration FAILED: Mount pitch %.2f deg outside [-45, +45] range", s_staticMountPitchDeg);
            return false;
        }

        if (!storage.lockNvs()) {
            sysLog.error(TAG, "Calibration FAILED: Could not acquire NVS mutex");
            return false;
        }

        Preferences prefs;
        prefs.begin(NVS_NAMESPACE, false);
        prefs.putFloat("gravity",      s_measuredGravity);
        prefs.putFloat("biasAX",       s_accelBiasX);
        prefs.putFloat("biasAY",       s_accelBiasY);
        prefs.putFloat("biasAZ",       s_accelBiasZ);
        prefs.putFloat("biasGX",       s_gyroBiasX);
        prefs.putFloat("biasGY",       s_gyroBiasY);
        prefs.putFloat("biasGZ",       s_gyroBiasZ);
        prefs.putFloat("vehiclePitch", s_vehiclePitchRad);
        prefs.putBool("calibrated",    true);
        prefs.end();

        storage.unlockNvs();

        // Update RAM cache & reset dynamic tracking filters
        publishCalibrationCache(true);
        s_filteredAccelY           = 0.0f;
        s_brakeCandidate           = false;
        s_emergencyCandidate       = false;
        s_emergencyTriggeredInStop = false;
        s_brakeAvailable           = true;
        writeMailbox(s_brakeStateMailbox, false);

        sysLog.info(TAG, "Calibration saved to NVS and cached in RAM");
        sendMpuEvent(CMD_CALIBRATED);
        return true;
    }

    // ========================================================================
    // 4. Automated Brake & Turn Signal Cancellation Algorithms
    // ========================================================================
    /**
     * @brief Evaluates gravity-compensated forward acceleration with dual-threshold
     *        hysteresis and physical brake pedal interlocks.
     */
    void updateBrakeDetection(float vehicleAccelY, uint32_t now) {
        const bool brakeActive   = peekMailbox(s_brakeStateMailbox, false);
        const bool physicalBrake = peekMailbox(s_physBrakeMailbox, false);

        if (!brakeActive) {
            if (vehicleAccelY <= mpuBrakeOnThreshold) {
                if (!s_brakeCandidate) {
                    s_brakeCandidate      = true;
                    s_brakeCandidateStart = now;
                }

                // Check for severe emergency braking threshold first
                if (vehicleAccelY <= mpuEmergencyThreshold) {
                    if (!s_emergencyCandidate) {
                        s_emergencyCandidate  = true;
                        s_emergCandidateStart = now;
                    }

                    if (now - s_emergCandidateStart >= mpuEmergencyConfirmMs) {
                        writeMailbox(s_brakeStateMailbox, true);
                        s_brakeCandidate           = false;
                        s_emergencyCandidate       = false;
                        s_emergencyTriggeredInStop = true;

                        if (s_lastMpuBrakeCmd != CMD_EMERGENCY_BRAKE) {
                            s_lastMpuBrakeCmd = CMD_EMERGENCY_BRAKE;
                            sendMpuEvent(CMD_EMERGENCY_BRAKE);
                            sysLog.warn(TAG, "EMERGENCY brake triggered (%.2f m/s^2)", vehicleAccelY);
                        }
                        return;
                    }
                } else {
                    s_emergencyCandidate = false;
                }

                // Standard deceleration debounce check
                if (now - s_brakeCandidateStart >= mpuBrakeConfirmMs) {
                    writeMailbox(s_brakeStateMailbox, true);
                    s_brakeCandidate        = false;
                    s_brakeReleaseCandidate = false;

                    if (!physicalBrake && s_lastMpuBrakeCmd != CMD_AUTO_BRAKE_ON) {
                        s_lastMpuBrakeCmd = CMD_AUTO_BRAKE_ON;
                        sendMpuEvent(CMD_AUTO_BRAKE_ON);
                        sysLog.info(TAG, "Auto-brake ON (%.2f m/s^2)", vehicleAccelY);
                    } else {
                        s_lastMpuBrakeCmd = CMD_AUTO_BRAKE_ON;
                    }
                }
            } else {
                s_brakeCandidate     = false;
                s_emergencyCandidate = false;
            }
        } else {
            // Escalate from standard auto-brake to emergency strobe once per braking event
            if (!s_emergencyTriggeredInStop && vehicleAccelY <= mpuEmergencyThreshold) {
                if (!s_emergencyCandidate) {
                    s_emergencyCandidate  = true;
                    s_emergCandidateStart = now;
                }

                if (now - s_emergCandidateStart >= mpuEmergencyConfirmMs) {
                    s_emergencyCandidate       = false;
                    s_emergencyTriggeredInStop = true;
                    s_brakeReleaseCandidate    = false;

                    if (s_lastMpuBrakeCmd != CMD_EMERGENCY_BRAKE) {
                        s_lastMpuBrakeCmd = CMD_EMERGENCY_BRAKE;
                        sendMpuEvent(CMD_EMERGENCY_BRAKE);
                        sysLog.warn(TAG, "EMERGENCY brake escalated (%.2f m/s^2)", vehicleAccelY);
                    }
                }
            } else if (vehicleAccelY > mpuEmergencyThreshold) {
                s_emergencyCandidate = false;
            }

            // Evaluate hysteresis recovery to release automated brake light
            if (vehicleAccelY >= mpuBrakeOffThreshold) {
                if (!s_brakeReleaseCandidate) {
                    s_brakeReleaseCandidate = true;
                    s_brakeReleaseStart     = now;
                }

                if (now - s_brakeReleaseStart >= mpuBrakeReleaseMs) {
                  s_emergencyTriggeredInStop = false;

                  if (!physicalBrake) {
                      writeMailbox(s_brakeStateMailbox, false);
                      s_brakeCandidate        = false;
                      s_brakeReleaseCandidate = false;
                      s_emergencyCandidate    = false;

                      if (s_lastMpuBrakeCmd != CMD_AUTO_BRAKE_OFF) {
                          s_lastMpuBrakeCmd = CMD_AUTO_BRAKE_OFF;
                          sendMpuEvent(CMD_AUTO_BRAKE_OFF);
                          sysLog.info(TAG, "Auto-brake OFF (%.2f m/s^2)", vehicleAccelY);
                      }
                  } else {
                      s_brakeReleaseCandidate = false;
                      if (s_lastMpuBrakeCmd == CMD_EMERGENCY_BRAKE) {
                          s_lastMpuBrakeCmd = CMD_AUTO_BRAKE_OFF;
                          sendMpuEvent(CMD_AUTO_BRAKE_OFF);
                          sysLog.info(TAG, "Emergency strobe re-armed (%.2f m/s^2)", vehicleAccelY);
                      }
                  }
              }
            } else {
                s_brakeReleaseCandidate = false;
            }
        }
    }

    /**
     * @brief Integrates Z-axis gyro yaw rate to auto-cancel active turn signals
     *        once a cornering maneuver completes, resetting accumulated yaw if
     *        the vehicle drives straight for mpuTurnResetMs.
     */
    void updateTurnDetection(float correctedGyroZ, float dt, uint32_t now) {
        const EventType activeSig = peekMailbox(s_signalModeMailbox, CMD_OFF);

        if (activeSig == CMD_LEFT || activeSig == CMD_RIGHT) {
            const float gyroZDeg = correctedGyroZ * (180.0f / PI);

            if (!s_turnInitiated && fabsf(gyroZDeg) >= 10.0f) {
                s_turnInitiated   = true;
                s_straightStartMs = 0;
            }

            if (s_turnInitiated) {
                // Reset accumulated yaw if vehicle drives straight (< 5 deg/s) for mpuTurnResetMs
                if (mpuTurnResetMs > 0 && fabsf(gyroZDeg) < 5.0f) {
                    if (s_straightStartMs == 0) {
                        s_straightStartMs = now;
                    } else if (now - s_straightStartMs >= mpuTurnResetMs) {
                        s_accumulatedYaw  = 0.0f;
                        s_turnInitiated   = false;
                        s_straightStartMs = 0;
                        sysLog.debug(TAG, "Turn yaw reset after straight driving");
                        return;
                    }
                } else {
                    s_straightStartMs = 0;
                }

                s_accumulatedYaw += gyroZDeg * dt;

                if ((activeSig == CMD_LEFT && s_accumulatedYaw >= mpuYawCancelDeg) ||
                    (activeSig == CMD_RIGHT && s_accumulatedYaw <= -mpuYawCancelDeg)) {

                    writeMailbox(s_signalModeMailbox, CMD_OFF);
                    inputs.notifySignalsOff();
                    sendMpuEvent(CMD_OFF);

                    sysLog.info(TAG, "Turn auto-canceled (Net Yaw: %.1f deg)", s_accumulatedYaw);
                    s_accumulatedYaw  = 0.0f;
                    s_turnInitiated   = false;
                    s_straightStartMs = 0;
                }
            }
        } else if (s_accumulatedYaw != 0.0f || s_turnInitiated || s_straightStartMs != 0) {
            s_accumulatedYaw  = 0.0f;
            s_turnInitiated   = false;
            s_straightStartMs = 0;
        }
    }

    // ========================================================================
    // 5. Background FreeRTOS Telemetry Task
    // ========================================================================
    void runTelemetryTask(void* arg) {
        uint32_t lastUpdateMs = millis();

        while (true) {
            // Run queued calibration asynchronously on the telemetry task thread
            if (peekMailbox(s_calRequestedMailbox, false)) {
                writeMailbox(s_calRequestedMailbox, false);
                writeMailbox(s_calibratingMailbox, true);
                runCalibrationRoutine();
                writeMailbox(s_calibratingMailbox, false);
                lastUpdateMs = millis();
                continue;
            }

            // Apply low-power register sleep/wake requested by SystemSupervisor
            const bool wantSleep = peekMailbox(s_sleepCmdMailbox, false);
            if (wantSleep != s_mpuSleeping) {
                s_mpuSleeping = wantSleep;
                if (s_available) {
                    s_mpu.enableSleep(s_mpuSleeping);
                    if (!s_mpuSleeping) {
                        vTaskDelay(pdMS_TO_TICKS(30)); // Allow MPU6050 gyro/accel pipelines to stabilize
                    }
                }
                lastUpdateMs = millis();
            }

            if (s_mpuSleeping) {
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }

            // Peek calibration mailbox to yield I2C bus cleanly during calibration
            if (peekMailbox(s_calibratingMailbox, false)) {
                vTaskDelay(pdMS_TO_TICKS(50));
                lastUpdateMs = millis();
                continue;
            }

            if (!s_available) {
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }

            const uint32_t now = millis();
            float dt = (now - lastUpdateMs) / 1000.0f;
            lastUpdateMs = now;
            if (dt <= 0.0f || dt > 0.5f) {
                dt = 0.01f;
            }

            const EventType sig     = peekMailbox(s_signalModeMailbox, CMD_OFF);
            const bool turnActive   = (sig == CMD_LEFT || sig == CMD_RIGHT);
            const bool brakeEnabled = (useMPU && useMPUBrake && s_brakeAvailable);
            const bool turnEnabled  = (useMPU && useMPUTurnSignal && turnActive);

            if (!brakeEnabled && peekMailbox(s_brakeStateMailbox, false)) {
                writeMailbox(s_brakeStateMailbox, false);
                s_filteredAccelY           = 0.0f;
                s_brakeCandidate           = false;
                s_emergencyCandidate       = false;
                s_brakeReleaseCandidate    = false;
                s_emergencyTriggeredInStop = false;
                if (s_lastMpuBrakeCmd != CMD_AUTO_BRAKE_OFF) {
                    s_lastMpuBrakeCmd = CMD_AUTO_BRAKE_OFF;
                    sendMpuEvent(CMD_AUTO_BRAKE_OFF);
                    sysLog.info(TAG, "Auto-brake cleared (MPU brake disabled)");
                }
            }

            if (brakeEnabled || turnEnabled) {
                sensors_event_t a, g, temp;
                s_mpu.getEvent(&a, &g, &temp);

                if (brakeEnabled) {
                    const float dirY        = (vehicleYDirection < 0.0f) ? -1.0f : 1.0f;
                    const float corrAccelY  = (a.acceleration.y - s_accelBiasY) * dirY;
                    const float corrAccelZ  = a.acceleration.z - s_accelBiasZ;
                    const float corrGyroX   = (g.gyro.x - s_gyroBiasX) * dirY;
                    const float livePitch   = atan2f(corrAccelY, corrAccelZ);

                    s_vehiclePitchRad = kMpuComplementaryAlpha * (s_vehiclePitchRad + (corrGyroX * dt))
                                      + (1.0f - kMpuComplementaryAlpha) * livePitch;

                    const float dynAccelY = corrAccelY - (s_measuredGravity * sinf(s_vehiclePitchRad));
                    s_filteredAccelY      = (dynAccelY * kMpuAccelFilterAlpha)
                                          + (s_filteredAccelY * (1.0f - kMpuAccelFilterAlpha));

                    updateBrakeDetection(s_filteredAccelY, now);
                }

                if (turnEnabled) {
                    updateTurnDetection(g.gyro.z - s_gyroBiasZ, dt, now);
                }
            }

            // Adaptive cadence: 10 ms during active turn/braking, 100 ms while cruising
            const bool brakeActive = peekMailbox(s_brakeStateMailbox, false);
            const uint32_t delayMs = (turnEnabled || brakeActive || s_brakeCandidate) ? 10 : 100;
            vTaskDelay(pdMS_TO_TICKS(delayMs));
        }
    }
} // namespace

// ============================================================================
// 6. Public MpuController Interface (Global Instance)
// ============================================================================
MpuController mpuSensor;

esp_err_t MpuController::begin(UBaseType_t taskPriority, uint32_t stackSize, BaseType_t coreId) const {
    if (!useMPU) {
        sysLog.info(TAG, "MPU6050 telemetry disabled via useMPU = false");
        s_available      = false;
        s_brakeAvailable = false;
        return ESP_OK;
    }

    // 1. Create 1-item FreeRTOS mailboxes for thread-safe cross-core state
    s_calRequestedMailbox = xQueueCreate(1, sizeof(bool));
    s_calibratingMailbox  = xQueueCreate(1, sizeof(bool));
    s_brakeStateMailbox   = xQueueCreate(1, sizeof(bool));
    s_physBrakeMailbox    = xQueueCreate(1, sizeof(bool));
    s_signalModeMailbox   = xQueueCreate(1, sizeof(EventType));
    s_calDataMailbox      = xQueueCreate(1, sizeof(MpuCalibrationData));
    s_sleepCmdMailbox     = xQueueCreate(1, sizeof(bool));

    if (!s_calRequestedMailbox || !s_calibratingMailbox || !s_brakeStateMailbox ||
        !s_physBrakeMailbox || !s_signalModeMailbox || !s_calDataMailbox || !s_sleepCmdMailbox) {
        sysLog.error(TAG, "Failed to create MPU state mailboxes");
        return ESP_ERR_NO_MEM;
    }

    writeMailbox(s_calRequestedMailbox, false);
    writeMailbox(s_calibratingMailbox, false);
    writeMailbox(s_brakeStateMailbox, false);
    writeMailbox(s_physBrakeMailbox, false);
    writeMailbox(s_signalModeMailbox, CMD_OFF);
    writeMailbox(s_sleepCmdMailbox, false);
    publishCalibrationCache(false);

    // 2. Initialize MPU6050 over I2C
    if (!s_mpu.begin()) {
        sysLog.warn(TAG, "MPU6050 not detected on I2C bus. Telemetry features disabled.");
        s_available      = false;
        s_brakeAvailable = false;
        return ESP_ERR_NOT_FOUND;
    }

    s_available = true;
    s_mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    s_mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    s_mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    // 3. Load NVS calibration into RAM cache or run cold-boot calibration
    if (!storage.lockNvs()) {
        sysLog.error(TAG, "Failed to acquire NVS mutex in MpuController::begin()");
        return ESP_ERR_TIMEOUT;
    }

    Preferences prefs;
    prefs.begin(NVS_NAMESPACE, false);
    const bool isCalibrated = prefs.getBool("calibrated", false);

    if (!isCalibrated) {
        prefs.end();
        storage.unlockNvs();
        if (!runCalibrationRoutine()) {
            sysLog.error(TAG, "Cold-boot calibration failed. Auto-brake disabled until calibrated.");
            s_brakeAvailable = false;
        }
    } else {
        s_measuredGravity     = prefs.getFloat("gravity", 9.81f);
        s_accelBiasX          = prefs.getFloat("biasAX", 0.0f);
        s_accelBiasY          = prefs.getFloat("biasAY", 0.0f);
        s_accelBiasZ          = prefs.getFloat("biasAZ", 0.0f);
        s_gyroBiasX           = prefs.getFloat("biasGX", 0.0f);
        s_gyroBiasY           = prefs.getFloat("biasGY", 0.0f);
        s_gyroBiasZ           = prefs.getFloat("biasGZ", 0.0f);
        s_vehiclePitchRad     = prefs.getFloat("vehiclePitch", 0.0f);
        s_staticMountPitchRad = s_vehiclePitchRad;
        s_staticMountPitchDeg = s_vehiclePitchRad * (180.0f / PI);
        prefs.end();
        storage.unlockNvs();

        publishCalibrationCache(true);
        s_brakeAvailable = true;
        sysLog.info(TAG, "Loaded NVS calibration into RAM (Mount pitch: %.2f deg)", s_staticMountPitchDeg);
    }

    // 4. Launch telemetry task pinned to configured Core
    BaseType_t res = xTaskCreatePinnedToCore(&runTelemetryTask, "mpu_telem_task", stackSize, nullptr, taskPriority, &s_taskHandle, coreId);
    if (res != pdPASS) {
        sysLog.error(TAG, "Failed to create telemetry task");
        return ESP_ERR_NO_MEM;
    }

    sysLog.info(TAG, "Telemetry task started on Core %d", coreId);
    return ESP_OK;
}


bool MpuController::calibrate() const {
    if (!useMPU || !s_available) {
        sysLog.warn(TAG, "Cannot calibrate: MPU6050 disabled or not connected");
        return false;
    }

    if (peekMailbox(s_calibratingMailbox, false) || peekMailbox(s_calRequestedMailbox, false)) {
        sysLog.warn(TAG, "Calibration already in progress");
        return false;
    }

    writeMailbox(s_calRequestedMailbox, true);
    sysLog.info(TAG, "Calibration queued in background");
    return true;
}


void MpuController::setPhysicalBrakePressed(bool pressed) const noexcept {
    writeMailbox(s_physBrakeMailbox, pressed);
}

void MpuController::setActiveTurnSignal(EventType signalCmd) const noexcept {
    writeMailbox(s_signalModeMailbox, signalCmd);
}

bool MpuController::isAvailable() const noexcept {
    return useMPU && s_available;
}

bool MpuController::isBrakeActive() const noexcept {
    return useMPU && peekMailbox(s_brakeStateMailbox, false);
}

float MpuController::mountPitchDeg() const noexcept {
    return getCalibrationData().mountPitchDeg;
}

MpuCalibrationData MpuController::getCalibrationData() const noexcept {
    return peekMailbox(s_calDataMailbox, MpuCalibrationData{});
}

void MpuController::setSleep(bool sleep) const noexcept {
    writeMailbox(s_sleepCmdMailbox, sleep);
}

String MpuController::getCalibrationJson() const {
    const MpuCalibrationData d = getCalibrationData();
    char buf[256];
    snprintf(buf, sizeof(buf),
             "{\"available\":%s,\"calibrated\":%s,\"gravity\":%.4f,"
             "\"accelBias\":[%.4f,%.4f,%.4f],\"gyroBias\":[%.4f,%.4f,%.4f],"
             "\"mountPitchDeg\":%.2f}",
             isAvailable() ? "true" : "false",
             d.calibrated ? "true" : "false",
             d.gravity,
             d.accelBiasX, d.accelBiasY, d.accelBiasZ,
             d.gyroBiasX, d.gyroBiasY, d.gyroBiasZ,
             d.mountPitchDeg);
    return String(buf);
}

UBaseType_t MpuController::stackWordsRemaining() const noexcept {
    return (s_taskHandle != nullptr) ? uxTaskGetStackHighWaterMark(s_taskHandle) : 0;
}