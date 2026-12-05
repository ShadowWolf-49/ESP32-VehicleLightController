#include "config.hpp"

namespace {
    const char* formatFirmwareVersion() {
        static char buf[20];
        snprintf(buf, sizeof(buf), "v%u.%u.%u",
                 kFwVersionMajor, kFwVersionMinor, kFwVersionPatch);
        return buf;
    }
} // namespace

const char* const kFirmwareVersion = formatFirmwareVersion();

// ============================================================================
// 1. Hardware GPIO input Pin Assignments
// ============================================================================
Button Left         = {.value = 18};
Button Right        = {.value = 19};
Button Hazard       = {.value = 5};
Button Horn         = {.value = 16};
Button Brake        = {.value = 17};
Button Ignition     = {.value = 4};

// Order MUST match kMaskLeft (bit 0) through kMaskIgnition (bit 5) in config.hpp
Button* buttons[NUM_BUTTONS] = {
    &Left, &Right, &Hazard, &Horn, &Brake, &Ignition
};

// ============================================================================
// 2. Hardware Output Pin Assignments & Default Settings
// ============================================================================
OutputPin OutFrontLeft   = {.value = 32};
OutputPin OutFrontRight  = {.value = 33};
OutputPin OutRearLeft    = {.value = 25};
OutputPin OutRearRight   = {.value = 26};
OutputPin OutRunning     = {.value = 27};
OutputPin OutHorn        = {.value = 14};
OutputPin OutRelay7      = {.value = 12};
OutputPin OutRelay8      = {.value = 13};

OutputPin* outputPins[NUM_OUTPUTS] = {
    &OutFrontLeft, &OutFrontRight, &OutRearLeft, &OutRearRight,
    &OutRunning, &OutHorn, &OutRelay7, &OutRelay8
};

// ============================================================================
// 3. Default Runtime Features
// ============================================================================
bool           useIgnition              = false;                  // Default: Disable Lock out non-hazard inputs when Ignition is OFF
bool           useLogging               = true;                   // Default: Enable formatted logging
bool           useMPU                   = false;                  // Default: Disable MPU6050 sensor and telemetry task
bool           useMPUBrake              = true;                   // Default: Enable accelerometer-based automatic brake lights
bool           useMPUTurnSignal         = true;                   // Default: Enable gyroscope yaw-based turn signal auto-cancel
bool           useRunningLights         = true;                   // Default: Enable running light relay energizes with Ignition ON
bool           useBrakelights           = true;                   // Default: Enable brake light outputs
bool           useLightSleep            = false;                  // Default: Enable ESP32 Light Sleep when parked and idle
bool           useExtUart               = true;                   // Default: Enable external ESP32 UART2 communication

// ============================================================================
// 4. Default Runtime Settings
// ============================================================================
HazardOffStyle hazardOffStyle           = HAZARD_IGNORE_TURNS;    // Default: Hazards take priority over Left/Right
uint32_t       comboWindowMs            = 80;                     // Default: 80 ms simultaneous button combo window
uint32_t       calIgnWindowMs           = 250;                    // Default: 250 ms window after Ignition ON for Calibration combo
LogLevel       logLevel                 = LOG_LEVEL_DEBUG;        // Default: Record Error, Warn, Info, and Debug
LogTarget      logTarget                = LOG_TO_BOTH;            // Default: Output to Buffer and Serial
float          vehicleYDirection        = 1.0f;                   // Default: +Y axis points toward front of vehicle
uint16_t       mpuCalSamples            = 200;                    // Default: 200 samples (2.0 seconds, range 200..1000)
float          mpuBrakeOnThreshold      = -2.5f;                  // Default: -2.5 m/s^2 standard brake trigger
float          mpuBrakeOffThreshold     = -1.0f;                  // Default: -1.0 m/s^2 hysteresis release threshold
float          mpuEmergencyThreshold    = -6.5f;                  // Default: -6.5 m/s^2 emergency brake strobe trigger
uint32_t       mpuBrakeConfirmMs        = 120;                    // Default: 120 ms standard brake debounce
uint32_t       mpuEmergencyConfirmMs    = 80;                     // Default: 80 ms emergency brake debounce
uint32_t       mpuBrakeReleaseMs        = 250;                    // Default: 250 ms brake release hold delay
float          mpuYawCancelDeg          = 65.0f;                  // Default: 65.0 degrees turn completion threshold
uint32_t       mpuTurnResetMs           = 3000;                   // Default: 3.0 sec straight driving resets accumulated turn yaw (0 = off)
uint32_t       blinkerRateMs            = 400;                    // Default: 400 ms ON / 400 ms OFF blinker rate
uint32_t       hazardRateMs             = 400;                    // Default: 400 ms ON / 400 ms OFF hazard flash rate
uint32_t       blinkerShortPressMaxMs   = 500;                    // Default: Tap <= 500 ms triggers short duration
uint32_t       blinkerMedPressMaxMs     = 3000;                   // Default: Press 501..3000 ms triggers medium duration (>3000 ms = indefinite)
uint32_t       blinkerShortDurationMs   = 3200;                   // Default: 3.2 sec (4 full blinks @ 400 ms rate)
uint32_t       blinkerMedDurationMs     = 16000;                  // Default: 16 sec (20 full blinks @ 400 ms rate)
uint32_t       brakeFlashRateMs         = 100;                    // Default: 100 ms ON / 100 ms OFF initial brake flash
uint32_t       brakeFlashDurationMs     = 600;                    // Default: Flash for 600 ms then transition to solid brake
uint32_t       emergencyFlashRateMs     = 60;                     // Default: 60 ms ON / 60 ms OFF rapid emergency strobe
uint32_t       emergencyFlashDurationMs = 2000;                   // Default: Strobe for 2000 ms then transition to solid brake
uint8_t        hazardBrakeDutyPercent   = 85;                     // Default: 85% ON / 15% OFF brake modulation across full hazard cycle
uint32_t       sleepDelayMs             = 3000;                   // Default: 3.0 sec idle delay before entering Light Sleep
String         AP_SSID                  = "Vehicle_Light_Config"; // Default: Wi-Fi Access Point SSID for configuration portal
String         AP_PASS                  = "12345678";             // Default: Wi-Fi Access Point WPA2 password (min 8 chars)
bool           autoLaunchWebOnIgn       = true;                   // Default: Auto-launch Wi-Fi portal when Ignition turns ON
uint32_t       portalTimeoutMs          = 300000;                 // Default: 5.0 min (300,000 ms) auto-shutdown timeout (min 180,000 ms)

