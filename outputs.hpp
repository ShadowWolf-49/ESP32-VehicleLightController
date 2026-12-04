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

// ============================================================================
// Multi-Task FreeRTOS Lighting & Relay Output Controller
// ============================================================================
struct OutputStackStats {
    UBaseType_t blinkerWords  = 0;
    UBaseType_t hazardWords   = 0;
    UBaseType_t brakeWords    = 0;
    UBaseType_t hornWords     = 0;
    UBaseType_t ignitionWords = 0;
    UBaseType_t auxRelayWords = 0;
};

struct OutputController {
    /**
     * @brief Configures all output GPIOs to safe OFF, creates FreeRTOS command/state
     *        mailboxes, and launches the 5 independent subsystem tasks (Blinkers,
     *        Hazards, Brakes, Horn, and Ignition Running Lights).
     */
    esp_err_t begin() const;

    // Blinker Task Commands
    void setLeftSignal() const noexcept;
    void setRightSignal() const noexcept;
    void handleLeftRelease(uint32_t durationMs) const noexcept;
    void handleRightRelease(uint32_t durationMs) const noexcept;
    void setBlinkersOff() const noexcept;

    // Hazard Task Commands
    void setHazardsOn() const noexcept;
    void setHazardsOff() const noexcept;

    // Brake Task Commands
    void setBrakeActive(bool active) const noexcept;
    void setEmergencyBrake(bool active) const noexcept;

    // Horn Task Commands (Controls OutHorn relay only)
    void setHorn(bool active) const noexcept;

    // Ignition Task Commands (Controls OutRunning relay only)
    void setIgnition(bool ignitionOn) const noexcept;

    // Auxiliary Relay 7 & 8 Commands (Controls OutRelay7 / OutRelay8)
    void setRelay7(bool active) const noexcept;
    void setRelay8(bool active) const noexcept;

    // Visual Calibration Confirmation (3x all-corner flash on CMD_CALIBRATED)
    void triggerCalibrationFlash() const noexcept;

    // Immediately turns all 6 output channels OFF (used before reboot / OTA)
    void allOff() const noexcept;

    // Snapshot of current output states for Live Diagnostics
    OutputDiagState getDiagState() const noexcept;

    // Minimum free stack words across all 5 output tasks for Live Diagnostics
    OutputStackStats stackWordsRemaining() const noexcept;
};

// Global output controller instance (Defined in outputs.cpp)
extern OutputController outputs;
