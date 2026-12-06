#pragma once

#include <Arduino.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "config.hpp"

struct FactoryDefaults {
    HazardOffStyle hazardOffStyle;
    bool           useIgnition;
    uint32_t       debounceDelayMs;
    uint32_t       comboWindowMs;
    uint32_t       calIgnWindowMs;
    bool           useLogging;
    LogLevel       logLevel;
    LogTarget      logTarget;
    bool           useMPU;
    bool           useMPUBrake;
    bool           useMPUTurnSignal;
    float          vehicleYDirection;
    uint16_t       mpuCalSamples;
    float          mpuBrakeOnThreshold;
    float          mpuBrakeOffThreshold;
    float          mpuEmergencyThreshold;
    uint32_t       mpuBrakeConfirmMs;
    uint32_t       mpuEmergencyConfirmMs;
    uint32_t       mpuBrakeReleaseMs;
    float          mpuYawCancelDeg;
    uint32_t       mpuTurnResetMs;
    uint32_t       blinkerRateMs;
    uint32_t       hazardRateMs;
    uint32_t       blinkerShortPressMaxMs;
    uint32_t       blinkerMedPressMaxMs;
    uint32_t       blinkerShortDurationMs;
    uint32_t       blinkerMedDurationMs;
    uint32_t       brakeFlashRateMs;
    uint32_t       brakeFlashDurationMs;
    uint32_t       emergencyFlashRateMs;
    uint32_t       emergencyFlashDurationMs;
    uint8_t        hazardBrakeDutyPercent;
    bool           useRunningLights;
    bool           useBrakelights;
    String         apSsid;
    String         apPass;
    bool           autoLaunchWebOnIgn;
    uint32_t       portalTimeoutMs;
    bool           useLightSleep;
    uint32_t       sleepDelayMs;
    bool           useExtUart;
};

// ============================================================================
// Persistent Non-Volatile Storage (NVS) Configuration Manager
// ============================================================================
struct ConfigStorage {
    /**
     * @brief Acquires the shared cross-core NVS mutex (creates it on first use).
     */
    bool lockNvs(TickType_t ticksToWait = portMAX_DELAY) const noexcept;

    /**
     * @brief Releases the shared cross-core NVS mutex.
     */
    void unlockNvs() const noexcept;

    /**
     * @brief On first boot, commits all factory defaults to NVS flash.
     *        On all subsequent boots, loads saved settings from NVS into RAM.
     */
    esp_err_t begin() const;

    /**
     * @brief Saves all current RAM runtime configuration variables into NVS flash.
     */
    void save() const;

    /**
     * @brief Loads saved runtime configuration variables from NVS flash into RAM.
     */
    void load() const;

    /**
     * @brief Restores all runtime configuration variables to factory defaults
     *        and overwrites NVS flash.
     */
    void resetDefaults() const;

    /**
     * @brief Returns a copy of the captured boot-time factory defaults.
     */
    FactoryDefaults getDefaults() const;
};

// Global storage manager instance (Defined in storage.cpp)
extern ConfigStorage storage;
