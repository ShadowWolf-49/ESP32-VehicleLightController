#include "config.hpp"
#include <cstdio>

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
// 1. Hardware GPIO Input Pin Assignments
// ============================================================================
Button Left     = {.value = kPinBtnLeft};
Button Right    = {.value = kPinBtnRight};
Button Hazard   = {.value = kPinBtnHazard};
Button Horn     = {.value = kPinBtnHorn};
Button Brake    = {.value = kPinBtnBrake};
Button Ignition = {.value = kPinBtnIgnition};

Button* buttons[NUM_BUTTONS] = {
    &Left, &Right, &Hazard, &Horn, &Brake, &Ignition
};

// ============================================================================
// 2. Hardware Output Pin Assignments
// ============================================================================
OutputPin OutFrontLeft  = {.value = kPinFrontLeft};
OutputPin OutFrontRight = {.value = kPinFrontRight};
OutputPin OutRearLeft   = {.value = kPinRearLeft};
OutputPin OutRearRight  = {.value = kPinRearRight};
OutputPin OutRunning    = {.value = kPinRunning};
OutputPin OutHorn       = {.value = kPinHorn};
OutputPin OutRelay7     = {.value = kPinRelay7};
OutputPin OutRelay8     = {.value = kPinRelay8};

OutputPin* outputPins[NUM_OUTPUTS] = {
    &OutFrontLeft, &OutFrontRight, &OutRearLeft, &OutRearRight,
    &OutRunning, &OutHorn, &OutRelay7, &OutRelay8
};

// ============================================================================
// 3. Default Runtime Feature Toggles
// ============================================================================
bool           useIgnition              = false;
bool           useRunningLights         = true;
bool           useBrakelights           = true;
bool           useMPU                   = false;
bool           useMPUBrake              = true;
bool           useMPUTurnSignal         = true;
bool           useLightSleep            = false;
bool           useLogging               = true;
bool           useExtUart               = true;

// ============================================================================
// 4. Default Runtime Settings
// ============================================================================
LogLevel       logLevel                 = LOG_LEVEL_DEBUG;
LogTarget      logTarget                = LOG_TO_BOTH;

String         AP_SSID                  = "Vehicle_Light_Config";
String         AP_PASS                  = "12345678";
bool           autoLaunchWebOnIgn       = true;
uint32_t       portalTimeoutMs          = 300000;

HazardOffStyle hazardOffStyle           = HAZARD_IGNORE_TURNS;
uint32_t       debounceDelayMs          = 20;
uint32_t       comboWindowMs            = 80;
uint32_t       calIgnWindowMs           = 250;
uint32_t       sleepDelayMs             = 3000;

uint32_t       blinkerRateMs            = 400;
uint32_t       hazardRateMs             = 400;
uint32_t       blinkerShortPressMaxMs   = 500;
uint32_t       blinkerMedPressMaxMs     = 3000;
uint32_t       blinkerShortDurationMs   = 3200;
uint32_t       blinkerMedDurationMs     = 16000;

uint32_t       brakeFlashRateMs         = 100;
uint32_t       brakeFlashDurationMs     = 600;
uint32_t       emergencyFlashRateMs     = 60;
uint32_t       emergencyFlashDurationMs = 2000;
uint8_t        hazardBrakeDutyPercent   = 85;

float          vehicleYDirection        = 1.0f;
uint16_t       mpuCalSamples            = 200;
float          mpuBrakeOnThreshold      = -2.5f;
float          mpuBrakeOffThreshold     = -1.0f;
float          mpuEmergencyThreshold    = -6.5f;
uint32_t       mpuBrakeConfirmMs        = 120;
uint32_t       mpuEmergencyConfirmMs    = 80;
uint32_t       mpuBrakeReleaseMs        = 250;
float          mpuYawCancelDeg          = 65.0f;
uint32_t       mpuTurnResetMs           = 3000;
