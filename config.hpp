#pragma once

#include <Arduino.h>
#include <cstdint>
#include "freertos/FreeRTOS.h"

// ============================================================================
// 0. Firmware Identity & Semantic Version
// ============================================================================
constexpr const char* kProgramName    = "ESP32 Multi-Core Vehicle Light Controller";
constexpr uint8_t     kFwVersionMajor = 1;
constexpr uint8_t     kFwVersionMinor = 1;
constexpr uint8_t     kFwVersionPatch = 2;

// Formatted version string helper (Defined in config.cpp, e.g., "v1.1.2")
extern const char* const kFirmwareVersion;

// ============================================================================
// 1. Hardware Pin Assignments (ESP32 WROOM-32E 8-Channel Relay Board)
// ============================================================================
constexpr uint8_t kPinBtnLeft       = 18; // GPIO 18: Left Turn button (INPUT_PULLUP)
constexpr uint8_t kPinBtnRight      = 19; // GPIO 19: Right Turn button (INPUT_PULLUP)
constexpr uint8_t kPinBtnHazard     = 5;  // GPIO 5: Hazard button (INPUT_PULLUP)
constexpr uint8_t kPinBtnHorn       = 16; // GPIO 16: Horn button (INPUT_PULLUP)
constexpr uint8_t kPinBtnBrake      = 17; // GPIO 17: Brake switch (INPUT_PULLUP)
constexpr uint8_t kPinBtnIgnition   = 4;  // GPIO 4: Ignition sense (INPUT_PULLUP)

constexpr uint8_t kPinFrontLeft     = 32; // GPIO 32: Front Left turn indicator
constexpr uint8_t kPinFrontRight    = 33; // GPIO 33: Front Right turn indicator
constexpr uint8_t kPinRearLeft      = 25; // GPIO 25: Rear Left turn / brake light
constexpr uint8_t kPinRearRight     = 26; // GPIO 26: Rear Right turn / brake light
constexpr uint8_t kPinRunning       = 27; // GPIO 27: Running / position lights
constexpr uint8_t kPinHorn          = 14; // GPIO 14: Horn relay
constexpr uint8_t kPinRelay7        = 12; // GPIO 12: Auxiliary Relay 7
constexpr uint8_t kPinRelay8        = 13; // GPIO 13: Auxiliary Relay 8

constexpr uint8_t kPinMpuSda        = 21; // GPIO 21: I2C SDA
constexpr uint8_t kPinMpuScl        = 22; // GPIO 22: I2C SCL

constexpr uint32_t kExtUartBaudRate = 115200; // External ESP32-to-ESP32 UART2 baud rate
constexpr uint8_t  kExtUartRxPin    = 15;     // GPIO 15: UART2 RX pin (internal pull-up)
constexpr uint8_t  kExtUartTxPin    = 23;     // GPIO 23: UART2 TX output pin

// ============================================================================
// 2. Enumerations & Event Queue Payload
// ============================================================================
enum EventType : uint8_t {
    CMD_NONE = 0,
    CMD_LEFT,
    CMD_LEFT_TIME,
    CMD_RIGHT,
    CMD_RIGHT_TIME,
    CMD_HAZARD_ON,
    CMD_HAZARD_OFF,
    CMD_OFF,
    CMD_HORN_ON,
    CMD_HORN_OFF,
    CMD_CALIBRATE,
    CMD_CALIBRATED,
    CMD_WEB,
    CMD_BRAKE_ON,
    CMD_BRAKE_OFF,
    CMD_AUTO_BRAKE_ON,
    CMD_AUTO_BRAKE_OFF,
    CMD_EMERGENCY_BRAKE,
    CMD_IGNITION_ON,
    CMD_IGNITION_OFF,
    CMD_SLEEP_ENTER,
    CMD_WAKE_UP,
    CMD_RELAY7_ON,
    CMD_RELAY7_OFF,
    CMD_RELAY8_ON,
    CMD_RELAY8_OFF,
    CMD_ALL_LAMPS_ON,
    CMD_ALL_LAMPS_OFF
};

struct ButtonEvent {
    EventType type       = CMD_NONE;
    uint32_t  durationMs = 0;
};

enum HazardOffStyle : uint8_t {
    HAZARD_IGNORE_TURNS   = 1, // Keep hazard active; ignore Left/Right turn inputs
    HAZARD_SWITCH_TO_TURN = 2, // Cancel hazard and immediately switch to pressed Left/Right turn
    HAZARD_CANCEL_ALL_OFF = 3  // Cancel hazard and turn all directional signals OFF
};

enum LogLevel : uint8_t {
    LOG_LEVEL_ERROR = 0, // Only critical errors
    LOG_LEVEL_WARN  = 1, // Errors and warnings
    LOG_LEVEL_INFO  = 2, // Errors, warnings, and general status info
    LOG_LEVEL_DEBUG = 3  // All messages including verbose debug diagnostics
};

enum LogTarget : uint8_t {
    LOG_TO_SERIAL = 0,   // Print exclusively to Serial Monitor (UART0)
    LOG_TO_BUFFER = 1,   // Store exclusively in 30-line RAM ring buffer (Web Portal)
    LOG_TO_BOTH   = 2    // Output to both Serial Monitor and 30-line RAM ring buffer
};

// ============================================================================
// 3. Lightweight Pin Wrappers & Hardware Arrays (Defined in config.cpp)
// ============================================================================
struct Button {
    const uint8_t value;
    operator uint8_t() const { return value; }
};

constexpr size_t NUM_BUTTONS = 6;

extern Button Left;
extern Button Right;
extern Button Hazard;
extern Button Horn;
extern Button Brake;
extern Button Ignition;
extern Button* buttons[NUM_BUTTONS];

struct OutputPin {
    const uint8_t value;
    operator uint8_t() const { return value; }
};

constexpr size_t NUM_OUTPUTS = 8;

extern OutputPin OutFrontLeft;
extern OutputPin OutFrontRight;
extern OutputPin OutRearLeft;
extern OutputPin OutRearRight;
extern OutputPin OutRunning;
extern OutputPin OutHorn;
extern OutputPin OutRelay7;
extern OutputPin OutRelay8;
extern OutputPin* outputPins[NUM_OUTPUTS];

// ============================================================================
// 4. Electrical Polarity, Bitmasks & Multi-Button Combos
// ============================================================================
constexpr bool     kActiveLowButtons      = true;
constexpr bool     kEnableInternalPullups = true;
constexpr bool     kActiveHighOutputs     = true;
constexpr bool     kEnableSerialMonitor   = true;
constexpr uint32_t kSerialBaudRate        = 115200;

constexpr size_t   kLogBufferCapacity     = 30;
constexpr size_t   kLogLineMaxLength      = 128;

constexpr uint8_t  kMaskLeft              = (1 << 0);
constexpr uint8_t  kMaskRight             = (1 << 1);
constexpr uint8_t  kMaskHazard            = (1 << 2);
constexpr uint8_t  kMaskHorn              = (1 << 3);
constexpr uint8_t  kMaskBrake             = (1 << 4);
constexpr uint8_t  kMaskIgnition          = (1 << 5);

constexpr uint8_t  kMomentaryMask         = kMaskLeft | kMaskRight | kMaskHazard | kMaskHorn;
constexpr uint8_t  kStateSwitchMask       = kMaskBrake | kMaskIgnition;
constexpr uint8_t  kComboCalibrate        = kMaskLeft | kMaskRight | kMaskHazard;
constexpr uint8_t  kComboEnableWeb        = kMaskHorn | kMaskHazard;

constexpr uint32_t    kPollIntervalMs     = 10;
constexpr UBaseType_t kButtonQueueLength  = 20;
constexpr UBaseType_t kLogQueueLength     = 32;
constexpr uint32_t    kCalFlashPeriodMs   = 70;
constexpr uint8_t     kCalFlashCount      = 3;
// ============================================================================
// 5. Fixed Sensor Fusion, Watchdog & Safety Limits (Compile-Time)
// ============================================================================
constexpr uint32_t kWatchdogTimeoutMs     = 3000;  // 3.0s Hardware Task Watchdog panic timeout
constexpr float    kMpuAccelFilterAlpha   = 0.25f; // Low-pass smoothing factor for forward deceleration
constexpr float    kMpuComplementaryAlpha = 0.98f; // Gyroscope weight in pitch complementary filter
constexpr uint16_t kMpuMinCalSamples      = 200;   // Minimum static calibration samples allowed (~2.0s)
constexpr uint16_t kMpuMaxCalSamples      = 1000;  // Maximum static calibration samples allowed (~10.0s)
constexpr float    kMpuMinMountPitchDeg   = -45.0f;// Minimum allowed static mounting pitch angle (deg)
constexpr float    kMpuMaxMountPitchDeg   = 45.0f; // Maximum allowed static mounting pitch angle (deg)

// ============================================================================
// 6. FreeRTOS Task Priorities, Stack Sizes & Core Allocation
// ============================================================================
constexpr UBaseType_t kInputTaskPriority      = 10;
constexpr uint32_t    kInputTaskStack         = 4096;
constexpr BaseType_t  kInputTaskCore          = 1;

constexpr UBaseType_t kBlinkerTaskPriority    = 9;
constexpr uint32_t    kBlinkerTaskStack       = 3072;
constexpr BaseType_t  kBlinkerTaskCore        = 0;

constexpr UBaseType_t kHazardTaskPriority     = 9;
constexpr uint32_t    kHazardTaskStack        = 3072;
constexpr BaseType_t  kHazardTaskCore         = 0;

constexpr UBaseType_t kBrakeTaskPriority      = 9;
constexpr uint32_t    kBrakeTaskStack         = 3072;
constexpr BaseType_t  kBrakeTaskCore          = 0;

constexpr UBaseType_t kMpuTaskPriority        = 8;
constexpr uint32_t    kMpuTaskStack           = 4096;
constexpr BaseType_t  kMpuTaskCore            = 1;

constexpr UBaseType_t kHornTaskPriority       = 7;
constexpr uint32_t    kHornTaskStack          = 2048;
constexpr BaseType_t  kHornTaskCore           = 0;

constexpr UBaseType_t kEventTaskPriority      = 6;
constexpr uint32_t    kEventTaskStack         = 4096;
constexpr BaseType_t  kEventTaskCore          = 1;

constexpr UBaseType_t kRunningTaskPriority    = 5;
constexpr uint32_t    kRunningTaskStack       = 2048;
constexpr BaseType_t  kRunningTaskCore        = 0;

constexpr UBaseType_t kIgnitionTaskPriority   = kRunningTaskPriority;
constexpr uint32_t    kIgnitionTaskStack      = kRunningTaskStack;
constexpr BaseType_t  kIgnitionTaskCore       = kRunningTaskCore;

constexpr UBaseType_t kAuxRelayTaskPriority   = 5;
constexpr uint32_t    kAuxRelayTaskStack      = 2048;
constexpr BaseType_t  kAuxRelayTaskCore       = 0;

constexpr UBaseType_t kUartTaskPriority       = 5;
constexpr uint32_t    kUartTaskStack          = 3072;
constexpr BaseType_t  kUartTaskCore           = 0;

constexpr UBaseType_t kSupervisorTaskPriority = 4;
constexpr uint32_t    kSupervisorTaskStack    = 3072;
constexpr BaseType_t  kSupervisorTaskCore     = 1;

constexpr UBaseType_t kCore0WdtTaskPriority   = 3;
constexpr uint32_t    kCore0WdtTaskStack      = 2048;
constexpr BaseType_t  kCore0WdtTaskCore       = 0;

constexpr UBaseType_t kWebTaskPriority        = 3;
constexpr uint32_t    kWebTaskStack           = 8192;
constexpr BaseType_t  kWebTaskCore            = 0;

constexpr UBaseType_t kLogTaskPriority        = 2;
constexpr uint32_t    kLogTaskStack           = 4096;
constexpr BaseType_t  kLogTaskCore            = 0;

// ============================================================================
// 7. Runtime Configurable Settings (Defined in config.cpp, Persisted in NVS)
// ============================================================================
extern bool           useIgnition;
extern bool           useRunningLights;
extern bool           useBrakelights;
extern bool           useMPU;
extern bool           useMPUBrake;
extern bool           useMPUTurnSignal;
extern bool           useLightSleep;
extern bool           useLogging;
extern bool           useExtUart;

extern LogLevel       logLevel;
extern LogTarget      logTarget;

extern String         AP_SSID;
extern String         AP_PASS;
extern bool           autoLaunchWebOnIgn;
extern uint32_t       portalTimeoutMs;

extern HazardOffStyle hazardOffStyle;
extern uint32_t       debounceDelayMs;
extern uint32_t       comboWindowMs;
extern uint32_t       calIgnWindowMs;
extern uint32_t       sleepDelayMs;

extern uint32_t       blinkerRateMs;
extern uint32_t       hazardRateMs;
extern uint32_t       blinkerShortPressMaxMs;
extern uint32_t       blinkerMedPressMaxMs;
extern uint32_t       blinkerShortDurationMs;
extern uint32_t       blinkerMedDurationMs;

extern uint32_t       brakeFlashRateMs;
extern uint32_t       brakeFlashDurationMs;
extern uint32_t       emergencyFlashRateMs;
extern uint32_t       emergencyFlashDurationMs;
extern uint8_t        hazardBrakeDutyPercent;

extern float          vehicleYDirection;
extern uint16_t       mpuCalSamples;
extern float          mpuBrakeOnThreshold;
extern float          mpuBrakeOffThreshold;
extern float          mpuEmergencyThreshold;
extern uint32_t       mpuBrakeConfirmMs;
extern uint32_t       mpuEmergencyConfirmMs;
extern uint32_t       mpuBrakeReleaseMs;
extern float          mpuYawCancelDeg;
extern uint32_t       mpuTurnResetMs;
