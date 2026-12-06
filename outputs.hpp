#pragma once

#include <cstdint>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "config.hpp"

struct OutputDiagState {
    bool frontLeft      = false;
    bool frontRight     = false;
    bool rearLeft       = false;
    bool rearRight      = false;
    bool running        = false;
    bool horn           = false;
    bool relay7         = false;
    bool relay8         = false;
    bool brakeRequested = false;
    bool hazardActive   = false;
};

struct OutputStackStats {
    UBaseType_t blinkerWords = 0;
    UBaseType_t hazardWords  = 0;
    UBaseType_t brakeWords   = 0;
    UBaseType_t hornWords    = 0;
    UBaseType_t runningWords = 0;
};

// ============================================================================
// Multi-Task FreeRTOS Lighting & Relay Output Controller
// ============================================================================
struct OutputController {
    esp_err_t begin() const;

    // Turn Signal Commands
    void setLeftBlinker() const noexcept;
    void setLeftBlinkerTimed(uint32_t pressDurationMs) const noexcept;
    void setRightBlinker() const noexcept;
    void setRightBlinkerTimed(uint32_t pressDurationMs) const noexcept;
    void setBlinkersOff() const noexcept;

    // Hazard Commands
    void setHazardActive(bool active) const noexcept;

    // Brake Commands
    void setBrakeActive(bool active) const noexcept;
    void setEmergencyBrake(bool active) const noexcept;

    // Horn & Running Light Commands
    void setHornActive(bool active) const noexcept;
    void setIgnition(bool on) const noexcept;

    // Auxiliary Relay 7 & 8 Commands (GPIO 12 / GPIO 13)
    void setRelay7Active(bool active) const noexcept;
    void setRelay8Active(bool active) const noexcept;

    // UART2 All-Corner Lamps Override & Calibration Flash
    void allLampsOn() const noexcept;
    void allLampsOff() const noexcept;
    void flashAllCorners(uint8_t flashes, uint32_t onMs, uint32_t offMs) const;

    // Emergency / Sleep / OTA Full Shutdown
    void allOff() const noexcept;

    // Live Diagnostics & FreeRTOS Stack Headroom
    OutputDiagState  getDiagState() const noexcept;
    OutputStackStats stackWordsRemaining() const noexcept;
};

extern OutputController outputs;
