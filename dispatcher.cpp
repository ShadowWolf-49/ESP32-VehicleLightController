#include "dispatcher.hpp"
#include "logging.hpp"
#include "inputs.hpp"
#include "mpu_sensor.hpp"
#include "outputs.hpp"
#include "web_portal.hpp"
#include "supervisor.hpp"
#include "uart.hpp"
#include "freertos/task.h"

namespace {
    constexpr const char* TAG = "DISPATCHER";
    TaskHandle_t s_eventTaskHandle = nullptr;

    // ========================================================================
    // 1. Central Command Event Router
    // ========================================================================

    /**
     * @brief Dispatches a single ButtonEvent received from the FreeRTOS queue
     *        to the appropriate subsystem (MPU interlocks, 5 output tasks, web, etc.).
     */
    void handleEvent(const ButtonEvent& evt) {
        switch (evt.type) {
            // ----------------------------------------------------------------
            // Turn Signals & Hazards
            // ----------------------------------------------------------------
            case CMD_LEFT:
                sysLog.info(TAG, "CMD_LEFT");
                mpuSensor.setActiveTurnSignal(CMD_LEFT);
                outputs.setHazardsOff();
                outputs.setLeftSignal();
                break;

            case CMD_LEFT_TIME:
                sysLog.info(TAG, "CMD_LEFT_TIME (%lu ms)", evt.durationMs);
                outputs.handleLeftRelease(evt.durationMs);
                break;

            case CMD_RIGHT:
                sysLog.info(TAG, "CMD_RIGHT");
                mpuSensor.setActiveTurnSignal(CMD_RIGHT);
                outputs.setHazardsOff();
                outputs.setRightSignal();
                break;

            case CMD_RIGHT_TIME:
                sysLog.info(TAG, "CMD_RIGHT_TIME (%lu ms)", evt.durationMs);
                outputs.handleRightRelease(evt.durationMs);
                break;

            case CMD_HAZARD_ON:
                sysLog.info(TAG, "CMD_HAZARD_ON");
                mpuSensor.setActiveTurnSignal(CMD_HAZARD_ON);
                outputs.setBlinkersOff();
                outputs.setHazardsOn();
                break;

            case CMD_HAZARD_OFF:
                sysLog.info(TAG, "CMD_HAZARD_OFF");
                mpuSensor.setActiveTurnSignal(CMD_OFF);
                outputs.setHazardsOff();
                break;

            case CMD_OFF:
                sysLog.info(TAG, "CMD_OFF (All signals off)");
                mpuSensor.setActiveTurnSignal(CMD_OFF);
                outputs.setBlinkersOff();
                outputs.setHazardsOff();
                break;

            // ----------------------------------------------------------------
            // Horn & Brake (Physical Switch + MPU6050 Auto-Brake)
            // ----------------------------------------------------------------
            case CMD_HORN_ON:
                sysLog.info(TAG, "CMD_HORN_ON");
                outputs.setHorn(true);
                break;

            case CMD_HORN_OFF:
                sysLog.info(TAG, "CMD_HORN_OFF");
                outputs.setHorn(false);
                break;

            case CMD_BRAKE_ON:
                sysLog.info(TAG, "CMD_BRAKE_ON (Physical pedal)");
                mpuSensor.setPhysicalBrakePressed(true);
                outputs.setBrakeActive(true);
                extUart.sendCommand(CMD_BRAKE_ON);
                break;

            case CMD_BRAKE_OFF:
                sysLog.info(TAG, "CMD_BRAKE_OFF (Physical pedal)");
                mpuSensor.setPhysicalBrakePressed(false);
                if (!useMPUBrake || !mpuSensor.isBrakeActive()) {
                    outputs.setBrakeActive(false);
                }
                extUart.sendCommand(CMD_BRAKE_OFF);
                break;

            case CMD_AUTO_BRAKE_ON:
                sysLog.info(TAG, "CMD_AUTO_BRAKE_ON (MPU deceleration)");
                outputs.setBrakeActive(true);
                break;

            case CMD_AUTO_BRAKE_OFF:
                sysLog.info(TAG, "CMD_AUTO_BRAKE_OFF (MPU deceleration)");
                outputs.setEmergencyBrake(false);
                if (!inputs.isBrakePressed()) {
                    outputs.setBrakeActive(false);
                }
                break;

            case CMD_EMERGENCY_BRAKE:
                sysLog.warn(TAG, "CMD_EMERGENCY_BRAKE");
                outputs.setEmergencyBrake(true);
                break;

            // ----------------------------------------------------------------
            // Ignition & System Modes
            // ----------------------------------------------------------------
            case CMD_IGNITION_ON:
                sysLog.info(TAG, "CMD_IGNITION_ON");
                outputs.setIgnition(useIgnition);
                extUart.sendCommand(CMD_IGNITION_ON);
                if (autoLaunchWebOnIgn) {
                    webPortal.start();
                }
                break;

            case CMD_IGNITION_OFF:
                sysLog.info(TAG, "CMD_IGNITION_OFF");
                mpuSensor.setActiveTurnSignal(CMD_OFF);
                outputs.setIgnition(false);
                extUart.sendCommand(CMD_IGNITION_OFF);
                if (useIgnition) {
                    outputs.setBlinkersOff();
                    outputs.setBrakeActive(false);
                    outputs.setEmergencyBrake(false);
                    outputs.setRelay7(false);
                    outputs.setRelay8(false);
                    webPortal.stop();
                }
                break;

            case CMD_CALIBRATE:
                if (useMPU) {
                    sysLog.info(TAG, "CMD_CALIBRATE (Running MPU calibration...)");
                    mpuSensor.calibrate();
                } else {
                    sysLog.info(TAG, "CMD_CALIBRATE (MPU disabled via useMPU)");
                }
                break;

            case CMD_CALIBRATED:
                sysLog.info(TAG, "CMD_CALIBRATED");
                outputs.triggerCalibrationFlash();
                break;

            case CMD_WEB:
                sysLog.info(TAG, "CMD_WEB");
                webPortal.start();
                break;

            case CMD_RELAY7_ON:
                sysLog.info(TAG, "CMD_RELAY7_ON");
                outputs.setRelay7(true);
                break;

            case CMD_RELAY7_OFF:
                sysLog.info(TAG, "CMD_RELAY7_OFF");
                outputs.setRelay7(false);
                break;

            case CMD_RELAY8_ON:
                sysLog.info(TAG, "CMD_RELAY8_ON");
                outputs.setRelay8(true);
                break;

            case CMD_RELAY8_OFF:
                sysLog.info(TAG, "CMD_RELAY8_OFF");
                outputs.setRelay8(false);
                break;

            case CMD_SLEEP_ENTER:
                sysLog.info(TAG, "CMD_SLEEP_ENTER");
                extUart.sendCommand(CMD_SLEEP_ENTER);
                extUart.prepareForSleep();
                break;

            case CMD_WAKE_UP:
                sysLog.info(TAG, "CMD_WAKE_UP");
                extUart.resumeFromSleep();
                extUart.sendCommand(CMD_WAKE_UP);
                break;
        }
    }

    // ========================================================================
    // 2. Background Event Consumer FreeRTOS Task
    // ========================================================================

    /**
     * @brief Sleeps on the central FreeRTOS queue at 0% CPU until an input or
     *        MPU command arrives, then routes it via handleEvent().
     */
    void runEventTask(void* arg) {
        ButtonEvent evt;
        while (true) {
            if (inputs.receiveEvent(evt)) {
                handleEvent(evt);
            }
        }
    }

} // namespace

// ============================================================================
// 3. Public EventDispatcher Interface (Global Instance)
// ============================================================================
EventDispatcher events;

esp_err_t EventDispatcher::begin(UBaseType_t taskPriority, uint32_t stackSize, BaseType_t coreId) const {
    BaseType_t res = xTaskCreatePinnedToCore(
        &runEventTask,
        "event_ctrl_task",
        stackSize,
        nullptr,
        taskPriority,
        &s_eventTaskHandle,
        coreId
    );

    if (res != pdPASS) {
        sysLog.error(TAG, "Failed to create event dispatcher task!");
        return ESP_ERR_NO_MEM;
    }

    sysLog.info(TAG, "Event dispatcher task started on Core %d", coreId);
    return ESP_OK;
}

UBaseType_t EventDispatcher::stackWordsRemaining() const noexcept {
    return (s_eventTaskHandle != nullptr) ? uxTaskGetStackHighWaterMark(s_eventTaskHandle) : 0;
}

TaskStackList EventDispatcher::allStackWordsRemaining() const noexcept {
    static constexpr TaskStackInfo kTaskTable[] = {
        {"Inputs Task Stack",        kInputTaskCore,      []() noexcept { return inputs.stackWordsRemaining(); }},
        {"MPU6050 Telemetry Stack",  kMpuTaskCore,        []() noexcept { return mpuSensor.stackWordsRemaining(); }},
        {"Event Dispatcher Stack",   kEventTaskCore,      []() noexcept { return events.stackWordsRemaining(); }},
        {"Power Supervisor Stack",   kSupervisorTaskCore, []() noexcept { return supervisor.stackWordsRemaining().supervisorWords; }},
        {"Blinkers Task Stack",      kBlinkerTaskCore,    []() noexcept { return outputs.stackWordsRemaining().blinkerWords; }},
        {"Hazards Task Stack",       kHazardTaskCore,     []() noexcept { return outputs.stackWordsRemaining().hazardWords; }},
        {"Brakes Task Stack",        kBrakeTaskCore,      []() noexcept { return outputs.stackWordsRemaining().brakeWords; }},
        {"Horn Relay Task Stack",    kHornTaskCore,       []() noexcept { return outputs.stackWordsRemaining().hornWords; }},
        {"Running Lights Stack",     kIgnitionTaskCore,   []() noexcept { return outputs.stackWordsRemaining().ignitionWords; }},
        {"Aux Relays Stack",         kAuxRelayTaskCore,   []() noexcept { return outputs.stackWordsRemaining().auxRelayWords; }},
        {"Web Portal Task Stack",    kWebTaskCore,        []() noexcept { return webPortal.stackWordsRemaining(); }},
        {"Logger Worker Stack",      kLogTaskCore,        []() noexcept { return sysLog.stackWordsRemaining(); }},
        {"External UART2 Stack",     0,                   []() noexcept { return extUart.stackWordsRemaining(); }},
        {"Watchdog Heartbeat Stack", kCore0WdtTaskCore,   []() noexcept { return supervisor.stackWordsRemaining().core0WdtWords; }}
    };

    return TaskStackList{kTaskTable, sizeof(kTaskTable) / sizeof(kTaskTable[0])};
}