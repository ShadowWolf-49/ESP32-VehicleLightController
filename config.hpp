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
constexpr uint8_t     kFwVersionPatch = 1;

// Formatted version string helper (Defined in config.cpp, e.g., "v1.1.1")
extern const char* const kFirmwareVersion;

// ============================================================================
// 1. Global Command Event Types & Queue Message Payload
// ============================================================================
enum EventType : uint8_t {
    CMD_LEFT,            // Left turn signal activated
    CMD_LEFT_TIME,       // Left button released (durationMs holds total press time)
    CMD_RIGHT,           // Right turn signal activated
    CMD_RIGHT_TIME,      // Right button released (durationMs holds total press time)
    CMD_HAZARD_ON,       // Hazard lights activated
    CMD_HAZARD_OFF,      // Reserved explicit hazard off command
    CMD_OFF,             // Quick-off command: turns off active Left, Right, or Hazard
    CMD_HORN_ON,         // Horn pressed
    CMD_HORN_OFF,        // Horn released
    CMD_CALIBRATE,       // Calibration combo triggered (Left + Right + Hazard)
    CMD_WEB,             // Web portal combo triggered (Horn + Hazard)
    CMD_BRAKE_ON,        // Physical brake switch engaged
    CMD_BRAKE_OFF,       // Physical brake switch released
    CMD_AUTO_BRAKE_ON,   // MPU6050 deceleration auto-brake engaged
    CMD_AUTO_BRAKE_OFF,  // MPU6050 deceleration auto-brake released
    CMD_EMERGENCY_BRAKE, // Severe deceleration triggered by MPU6050
    CMD_CALIBRATED,      // MPU6050 calibration succeeded (flash corners 3x)
    CMD_IGNITION_ON,     // Ignition switched ON
    CMD_IGNITION_OFF,    // Ignition switched OFF
    CMD_SLEEP_ENTER,     // Main ESP32 is entering Light Sleep (sent over UART2)
    CMD_WAKE_UP,         // Main ESP32 has woken from Light Sleep (sent over UART2)
    CMD_RELAY7_ON,       // Auxiliary Relay 7 (GPIO 12) ON
    CMD_RELAY7_OFF,      // Auxiliary Relay 7 (GPIO 12) OFF
    CMD_RELAY8_ON,       // Auxiliary Relay 8 (GPIO 13) ON
    CMD_RELAY8_OFF       // Auxiliary Relay 8 (GPIO 13) OFF
};

struct ButtonEvent {
    EventType type;          // Which command occurred
    uint32_t durationMs = 0; // Hold time in ms (populated for CMD_LEFT_TIME / CMD_RIGHT_TIME)
};

// ============================================================================
// 2. Global Enums
// ============================================================================
enum HazardOffStyle : uint8_t {
    HAZARD_IGNORE_TURNS   = 1, // Ignore Left/Right (Hazards stay on until Hazard button is pressed again)
    HAZARD_SWITCH_TO_TURN = 2, // Switch directly from Hazards to Left or Right turn signal
    HAZARD_CANCEL_ALL_OFF = 3  // Cancel Hazards and turn all signals off (CMD_OFF)
};

// ============================================================================
// 3. Lightweight Pin Wrapper
// ============================================================================
// Wraps a GPIO pin number in a type-safe struct with zero extra RAM overhead.
// Implicit conversion to uint8_t allows passing a Button directly to GPIO APIs.
struct Button {
    const uint8_t value;
    operator uint8_t() const { return value; }
};

// ============================================================================
// 4. Logging Levels, Targets & Circular Buffer Constants
// ============================================================================
enum LogLevel : uint8_t {
    LOG_LEVEL_ERROR = 0, // Only log.error()
    LOG_LEVEL_WARN  = 1, // log.error() and log.warn()
    LOG_LEVEL_INFO  = 2, // log.error(), log.warn(), and log.info()
    LOG_LEVEL_DEBUG = 3  // All logs including log.debug()
};

enum LogTarget : uint8_t {
    LOG_TO_SERIAL = 0, // Print directly to Serial monitor
    LOG_TO_BUFFER = 1, // Store only the last 30 events in the RAM circular buffer
    LOG_TO_BOTH   = 2  // Print to Serial AND store in the 30-event buffer
};

// USB / UART0 Serial Monitor & RAM Circular Log Buffer Constants:
// Configures baud rate, maximum stored log entries, and max formatted line length.
constexpr uint32_t kSerialBaudRate    = 115200; // Serial monitor baud rate
constexpr size_t   kLogBufferCapacity = 30;     // Max recent log lines retained in RAM
constexpr size_t   kLogLineMaxLength  = 128;    // Max character length per formatted log line

// External ESP32-to-ESP32 UART2 Pin Assignments (Serial2):
// RX uses G34 (GPIO 34, input-only with Light Sleep LOW-level wake support; add 10k pull-up to 3V3)
// TX uses G23 - LED (GPIO 23, clean output with no boot-strapping conflicts)
constexpr uint32_t kExtUartBaudRate   = 115200; // External ESP32-to-ESP32 UART2 baud rate
constexpr uint8_t  kExtUartRxPin      = 15;     // G15: UART2 RX pin
constexpr uint8_t  kExtUartTxPin      = 23;     // G23 - LED: Clean UART2 TX output pin
// ============================================================================
// 5. Hardware Button Count & Global Button Instances (Defined in config.cpp)
// ============================================================================
constexpr size_t NUM_BUTTONS = 6; // Total active inputs in the buttons array

extern Button Left;
extern Button Right;
extern Button Hazard;
extern Button Horn;
extern Button Brake;
extern Button Ignition;

// Array of pointers to all buttons, indexed 0..5 matching the bitmasks below
extern Button* buttons[NUM_BUTTONS];

// ============================================================================
// 6. Electrical Polarity & Pull-Up Configuration
// ============================================================================
constexpr bool kActiveLowButtons      = true; // true = switch connects GPIO to GND when pressed
constexpr bool kEnableInternalPullups = true; // true = enable internal pull-up (or pull-down) resistors

// ============================================================================
// 7. Logical Bitmasks & Multi-Button Combo Definitions
// ============================================================================
// Each bit position matches the button's index in buttons[NUM_BUTTONS]
constexpr uint8_t kMaskLeft     = (1 << 0); // Index 0: Left turn signal
constexpr uint8_t kMaskRight    = (1 << 1); // Index 1: Right turn signal
constexpr uint8_t kMaskHazard   = (1 << 2); // Index 2: Hazard switch
constexpr uint8_t kMaskHorn     = (1 << 3); // Index 3: Horn button
constexpr uint8_t kMaskBrake    = (1 << 4); // Index 4: Brake pedal/lever switch
constexpr uint8_t kMaskIgnition = (1 << 5); // Index 5: Ignition key/toggle switch
constexpr uint8_t kMaskSpare1   = (1 << 6); // Reserved for future expansion
constexpr uint8_t kMaskSpare2   = (1 << 7); // Reserved for future expansion

// Group mask for spring-return momentary pushbuttons
constexpr uint8_t kMomentaryMask   = kMaskLeft | kMaskRight | kMaskHazard | kMaskHorn;

// Group mask for continuous/maintained switches (held while active)
constexpr uint8_t kStateSwitchMask = kMaskBrake | kMaskIgnition;

// Multi-button combinations
constexpr uint8_t kComboCalibrate  = kMaskLeft | kMaskRight | kMaskHazard; // Trigger MPU6050 calibration
constexpr uint8_t kComboEnableWeb  = kMaskHorn | kMaskHazard;              // Enable Wi-Fi/Web portal

// ============================================================================
// 8. Hardware Polling & Queue Length Constants
// ============================================================================
constexpr uint32_t    kPollIntervalMs    = 10; // Sampling & debounce interval (ms) while active
constexpr UBaseType_t kButtonQueueLength = 20; // Max unread ButtonEvent items in the FreeRTOS queue
constexpr UBaseType_t kLogQueueLength    = 32; // Max pending log lines in the FreeRTOS log queue

// ============================================================================
// 9. Output Pin Wrapper & Global Output Instances (Defined in config.cpp)
// ============================================================================
struct OutputPin {
    const uint8_t value;
    operator uint8_t() const { return value; }
};

constexpr size_t NUM_OUTPUTS = 8;

extern OutputPin OutFrontLeft;   // Front-left turn signal lamp
extern OutputPin OutFrontRight;  // Front-right turn signal lamp
extern OutputPin OutRearLeft;    // Rear-left combined turn / brake lamp
extern OutputPin OutRearRight;   // Rear-right combined turn / brake lamp
extern OutputPin OutRunning;     // Running light relay output (controlled solely by Ignition)
extern OutputPin OutHorn;        // Horn relay output (controlled solely by Horn)
extern OutputPin OutRelay7;      // Auxiliary Relay 7 output (GPIO 12)
extern OutputPin OutRelay8;      // Auxiliary Relay 8 output (GPIO 13)

extern OutputPin* outputPins[NUM_OUTPUTS];

constexpr bool kActiveHighOutputs     = true; // true = HIGH energizes MOSFET/relay driver
constexpr uint32_t kCalFlashPeriodMs  = 70;   // Half-period (ms) for 3x calibration confirmation flash
constexpr uint8_t  kCalFlashCount     = 3;    // Number of flashes on CMD_CALIBRATED


// ============================================================================
// 10. Compile-Time MPU6050 Physics, Filter & Safety Bounds
// ============================================================================
constexpr uint16_t kMpuMinCalSamples      = 200;    // Minimum allowed calibration sample count (2.0 sec)
constexpr uint16_t kMpuMaxCalSamples      = 1000;   // Maximum allowed calibration sample count (10.0 sec)
constexpr float    kMpuMinMountPitchDeg   = -45.0f; // Minimum valid mounting pitch angle (deg)
constexpr float    kMpuMaxMountPitchDeg   = 45.0f;  // Maximum valid mounting pitch angle (deg)
constexpr float    kMpuComplementaryAlpha = 0.98f;  // Gyro vs. accel complementary filter weight
constexpr float    kMpuAccelFilterAlpha   = 0.25f;  // Low-pass smoothing factor for forward accel


// ============================================================================
// 11. FreeRTOS Task Stack Sizes, Priorities & Core Assignments
// ============================================================================
// Input Button Processing Task (inputs.cpp)
constexpr uint32_t    kInputTaskStack    = 3072; // Stack size (bytes)
constexpr UBaseType_t kInputTaskPriority = 10;   // High priority for responsive switch polling
constexpr BaseType_t  kInputTaskCore     = 1;    // Pinned to Core 1

// MPU6050 Telemetry Task (mpu_sensor.cpp)
constexpr uint32_t    kMpuTaskStack      = 4096; // Stack size (bytes)
constexpr UBaseType_t kMpuTaskPriority   = 8;    // Medium-high priority for I2C sensor fusion
constexpr BaseType_t  kMpuTaskCore       = 1;    // Pinned to Core 1

// Asynchronous Serial & Ring-Buffer Logger Task (logging.cpp)
constexpr uint32_t    kLogTaskStack      = 3072; // Stack size (bytes)
constexpr UBaseType_t kLogTaskPriority   = 2;    // Low priority so Serial never preempts inputs/MPU
constexpr BaseType_t  kLogTaskCore       = 0;    // Pinned to Core 0

// Main Event Dispatcher Task (main.cpp)
constexpr uint32_t    kEventTaskStack    = 4096; // Stack size (bytes)
constexpr UBaseType_t kEventTaskPriority = 6;    // Medium priority between MPU (8) and Logger (2)
constexpr BaseType_t  kEventTaskCore     = 1;    // Pinned to Core 1

// Output Lighting & Relay Tasks (outputs.cpp)
constexpr uint32_t    kBlinkerTaskStack     = 2560; // Stack size (bytes) for turn signal task
constexpr UBaseType_t kBlinkerTaskPriority  = 9;    // High priority for crisp blinker timing
constexpr BaseType_t  kBlinkerTaskCore      = 0;    // Pinned to Core 0

constexpr uint32_t    kHazardTaskStack      = 2560; // Stack size (bytes) for hazard flasher task
constexpr UBaseType_t kHazardTaskPriority   = 9;    // High priority for crisp hazard timing
constexpr BaseType_t  kHazardTaskCore       = 0;    // Pinned to Core 0

constexpr uint32_t    kBrakeTaskStack       = 2560; // Stack size (bytes) for brake & strobe/PWM task
constexpr UBaseType_t kBrakeTaskPriority    = 9;    // High priority for brake flash & duty-cycle timing
constexpr BaseType_t  kBrakeTaskCore        = 0;    // Pinned to Core 0

constexpr uint32_t    kHornTaskStack        = 2048; // Stack size (bytes) for horn relay task
constexpr UBaseType_t kHornTaskPriority     = 7;    // Medium priority for horn relay
constexpr BaseType_t  kHornTaskCore         = 0;    // Pinned to Core 0

constexpr uint32_t    kIgnitionTaskStack    = 2048; // Stack size (bytes) for running light relay task
constexpr UBaseType_t kIgnitionTaskPriority = 5;    // Normal priority for running light relay
constexpr BaseType_t  kIgnitionTaskCore     = 0;    // Pinned to Core 0

constexpr uint32_t    kAuxRelayTaskStack    = 2048; // Stack size (bytes) for Relay 7 & 8 task
constexpr UBaseType_t kAuxRelayTaskPriority = 5;    // Normal priority for auxiliary relays
constexpr BaseType_t  kAuxRelayTaskCore     = 0;    // Pinned to Core 0

// Wi-Fi AP & Web Configuration Portal Task (web_portal.cpp)
constexpr uint32_t    kWebTaskStack      = 6144; // Stack size (bytes) for HTTP server & JSON serialization
constexpr UBaseType_t kWebTaskPriority   = 3;    // Low priority above Logger (2) so Wi-Fi never preempts lighting
constexpr BaseType_t  kWebTaskCore       = 0;    // Pinned to Core 0 alongside Wi-Fi/TCP-IP stack

// Power Profile & Light-Sleep Supervisor Task (supervisor.cpp)
constexpr uint32_t    kSupervisorTaskStack    = 3072; // Stack size (bytes) for power & light-sleep manager
constexpr UBaseType_t kSupervisorTaskPriority = 4;    // Above Logger (2) & Web (3), below Event Dispatcher (6)
constexpr BaseType_t  kSupervisorTaskCore     = 1;    // Pinned to Core 1 alongside Inputs & Dispatcher

// Core 0 Hardware Task Watchdog Heartbeat Task (supervisor.cpp)
constexpr uint32_t    kCore0WdtTaskStack      = 1536; // Stack size (bytes) for Core 0 scheduler heartbeat
constexpr UBaseType_t kCore0WdtTaskPriority   = 1;    // Lowest priority on Core 0 to verify scheduler health
constexpr BaseType_t  kCore0WdtTaskCore       = 0;    // Pinned to Core 0
constexpr uint32_t    kWatchdogTimeoutMs      = 3000; // Hardware Task Watchdog panic timeout (3.0 sec)

// ============================================================================
// 12. Runtime Features (Defined in config.cpp)
// ============================================================================
// Running Light Relay Toggle:
// false = Running light relay stays OFF regardless of Ignition state
// true  = Running light relay energizes when Ignition is ON
extern bool useRunningLights;

// Brake Light Output Toggle:
// false = Brake light outputs are disabled (neither physical pedal nor MPU triggers brake lights)
// true  = Brake lights respond to physical pedal and MPU auto-brake
extern bool useBrakelights;

// Master Serial & Buffer Logging Toggle:
// false = Disables Serial initialization and skips all sysLog.* calls (zero overhead)
// true  = Enables formatted logging filtered by logLevel and routed by logTarget
extern bool useLogging;

// Ignition Lockout Behavior:
// false = All buttons, brake, and combos work regardless of Ignition state
// true  = When Ignition is OFF, only Hazard works (Brake, Left, Right, Horn, and
//         combos are blocked); CMD_CALIBRATE only triggers if Left+Right+Hazard are
//         held when Ignition turns ON
extern bool useIgnition;

// Master MPU6050 Telemetry Subsystem Toggle:
// false = Completely disables MPU6050 I2C initialization, calibration, and telemetry task (zero overhead)
// true  = Initializes MPU6050 sensor and spawns the background telemetry task
extern bool useMPU;

// Automatic Telemetry Brake Light Toggle:
// false = Brake lights only respond to physical Brake switch
// true  = MPU6050 accelerometer triggers brake/emergency lights on deceleration
extern bool useMPUBrake;

// Automatic Turn Signal Yaw Cancellation Toggle:
// false = Turn signals only cancel manually (or via lane-change blink duration)
// true  = MPU6050 gyroscope auto-cancels turn signals after completing a corner
extern bool useMPUTurnSignal;

// ESP32 Automatic Light-Sleep Standby Toggle:
// false = Controller stays fully awake when parked/idle
// true  = Enters ultra-low-power Light Sleep after sleepDelayMs when idle:
//         - With useIgnition == true: sleeps when Ignition, Hazards & timed Portal are OFF
//           (wakes on Ignition or Hazard)
//         - With useIgnition == false: sleeps when all buttons, lights & timed Portal are OFF
//           (wakes on Left, Right, Hazard, Horn, or Brake)
extern bool useLightSleep;

// External ESP32-to-ESP32 UART2 (Serial2) Communication Toggle:
// false = Disables Serial2 initialization, UART2 task, and GPIO 34 Light Sleep wakeup
// true  = Enables UART2 communication on GPIO 34 (RX) / GPIO 23 (TX)
extern bool useExtUart;

// ============================================================================
// 13. Runtime Configurable Behavior (Defined in config.cpp)
// ============================================================================
// Hazard Override Behavior when Left or Right is pressed while Hazards are active:
// HAZARD_IGNORE_TURNS   (1) = Ignore Left/Right (Hazards stay on until Hazard button is pressed again)
// HAZARD_SWITCH_TO_TURN (2) = Switch directly from Hazards to Left or Right turn signal
// HAZARD_CANCEL_ALL_OFF (3) = Cancel Hazards and turn all signals off (CMD_OFF)
extern HazardOffStyle hazardOffStyle;

// Simultaneous Button Combo Detection Window (milliseconds):
// Time to wait after the first button press to see if additional buttons are
// pressed together (e.g., Horn+Hazard for CMD_WEB). Increase if using stiff
// switches or wearing gloves; decrease for snappier single-button response.
extern uint32_t comboWindowMs;

// Ignition-On Calibration Combo Grace Window (milliseconds):
// When useIgnition is true, CMD_CALIBRATE (Left+Right+Hazard) is only allowed if
// all three buttons are held when Ignition turns ON or pressed within this window.
extern uint32_t calIgnWindowMs;

// Minimum Severity Level to Record:
// LOG_LEVEL_ERROR (0), LOG_LEVEL_WARN (1), LOG_LEVEL_INFO (2), LOG_LEVEL_DEBUG (3)
extern LogLevel logLevel;

// Log Output Destination:
// LOG_TO_SERIAL (0) = Print live to Serial monitor
// LOG_TO_BUFFER (1) = Store only the last 30 events in the RAM ring buffer
// LOG_TO_BOTH   (2) = Print live to Serial AND store in the 30-event buffer
extern LogTarget logTarget;

// Sensor Mounting Orientation Along Vehicle Forward Axis:
// +1.0f = Sensor +Y axis points toward the front of the vehicle
// -1.0f = Sensor +Y axis points toward the rear of the vehicle
extern float vehicleYDirection;

// Static Calibration Sample Count (samples @ 10 ms/sample = 2.0 to 10.0 sec):
// Higher counts average out mild engine/chassis vibration during calibration.
// Clamped automatically between kMpuMinCalSamples (200) and kMpuMaxCalSamples (1000).
extern uint16_t mpuCalSamples;

// Standard Auto-Brake Engage Threshold (m/s^2, negative = slowing down):
// Forward deceleration required to trigger CMD_AUTO_BRAKE_ON (default -2.5f).
extern float mpuBrakeOnThreshold;

// Standard Auto-Brake Release Threshold (m/s^2, negative = slowing down):
// Hysteresis recovery threshold required to trigger CMD_AUTO_BRAKE_OFF (default -1.0f).
// Must be higher (closer to 0.0f) than mpuBrakeOnThreshold to prevent light flicker.
extern float mpuBrakeOffThreshold;

// Emergency Brake Strobe Threshold (m/s^2, negative = slowing down):
// Severe forward deceleration required to trigger CMD_EMERGENCY_BRAKE (default -6.5f).
extern float mpuEmergencyThreshold;

// Standard Auto-Brake Debounce Timer (milliseconds):
// How long deceleration must remain past mpuBrakeOnThreshold before brake lights turn ON.
extern uint32_t mpuBrakeConfirmMs;

// Emergency Brake Debounce Timer (milliseconds):
// How long severe deceleration must remain past mpuEmergencyThreshold before strobe triggers.
extern uint32_t mpuEmergencyConfirmMs;

// Standard Auto-Brake Release Hold Timer (milliseconds):
// How long forward acceleration must stay above mpuBrakeOffThreshold before brake lights turn OFF.
extern uint32_t mpuBrakeReleaseMs;

// Automatic Turn Signal Cancellation Angle (degrees):
// Cumulative vehicle yaw rotation required to auto-cancel an active turn signal.
extern float mpuYawCancelDeg;

// Straight-Line Turn Yaw Reset Timeout (milliseconds):
// If steering straightens out (|gyroZ| < 5 deg/s) continuously for this duration
// after starting a curve, accumulated yaw resets to 0 deg (0 = disabled).
extern uint32_t mpuTurnResetMs;

// Turn Signal Blinker Half-Period Rate (milliseconds):
// Controls flash cadence for Left and Right turn signals (time ON / time OFF).
extern uint32_t blinkerRateMs;

// Hazard Light Half-Period Rate (milliseconds):
// Controls flash cadence for Hazard lights independently of turn signals (time ON / time OFF).
extern uint32_t hazardRateMs;

// 3-Tier Turn Signal Press Duration Thresholds (milliseconds):
// Release <= blinkerShortPressMaxMs -> Runs for blinkerShortDurationMs
// Release <= blinkerMedPressMaxMs   -> Runs for blinkerMedDurationMs
// Release >  blinkerMedPressMaxMs   -> Latches ON indefinitely until canceled
extern uint32_t blinkerShortPressMaxMs;
extern uint32_t blinkerMedPressMaxMs;

// 3-Tier Turn Signal Auto-Cancel Run Durations (milliseconds):
extern uint32_t blinkerShortDurationMs;
extern uint32_t blinkerMedDurationMs;

// Standard Brake Light Initial Flash Settings:
// Flashes at brakeFlashRateMs half-period for brakeFlashDurationMs, then goes solid ON.
// Set brakeFlashDurationMs = 0 for immediate solid brake lights.
extern uint32_t brakeFlashRateMs;
extern uint32_t brakeFlashDurationMs;

// Emergency Brake Light Flash Settings:
// Flashes rapidly at emergencyFlashRateMs half-period for emergencyFlashDurationMs, then goes solid ON.
extern uint32_t emergencyFlashRateMs;
extern uint32_t emergencyFlashDurationMs;

// Brake Light Duty Cycle While Hazards Are Active (0 to 100 percent):
// Brake lights modulate at hazardBrakeDutyPercent% ON and (100 - hazardBrakeDutyPercent)% OFF
// whenever Hazards are active so brake illumination remains distinct from hazard flashes.
extern uint8_t hazardBrakeDutyPercent;

// Idle Delay Before Entering Light Sleep (milliseconds):
// Wait time after Ignition, Hazards, and Web Portal are all inactive before
// entering ESP32 Light Sleep when useLightSleep is true.
extern uint32_t sleepDelayMs;

// Wi-Fi Configuration Portal Access Point Credentials, Auto-Launch & Timeout:
// Broadcast SSID, WPA2 password (minimum 8 characters), Ignition-ON auto-launch toggle,
// and inactivity auto-shutdown duration (milliseconds; 0 = never auto-close on timeout,
// otherwise minimum 180,000 ms / 180 sec).
extern String   AP_SSID;
extern String   AP_PASS;
extern bool     autoLaunchWebOnIgn;
extern uint32_t portalTimeoutMs;
