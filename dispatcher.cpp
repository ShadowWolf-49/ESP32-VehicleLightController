#include "dispatcher.hpp"
#include "inputs.hpp"
#include "outputs.hpp"
#include "mpu_sensor.hpp"
#include "web_portal.hpp"
#include "supervisor.hpp"
#include "uart.hpp"
#include "logging.hpp"
#include "freertos/task.h"

namespace {
    constexpr const char* TAG = "DISPATCH";

    TaskHandle_t s_taskHandle = nullptr;

    void processEvent(const ButtonEvent& evt) {
        switch (evt.type) {
            // ----------------------------------------------------------------
            // Turn Signals & Hazards
            // ----------------------------------------------------------------
            case CMD_LEFT:
                outputs.setHazardActive(false);
                outputs.setLeftBlinker();
                mpuSensor.setActiveTurnSignal(CMD_LEFT);
                sysLog.info(TAG, "Left Turn -> ON");
                break;

            case CMD_LEFT_TIME:
                outputs.setLeftBlinkerTimed(evt.durationMs);
                sysLog.debug(TAG, "Left Turn timed release (%lu ms press)", evt.durationMs);
                break;

            case CMD_RIGHT:
                outputs.setHazardActive(false);
                outputs.setRightBlinker();
                mpuSensor.setActiveTurnSignal(CMD_RIGHT);
                sysLog.info(TAG, "Right Turn -> ON");
                break;

            case CMD_RIGHT_TIME:
                outputs.setRightBlinkerTimed(evt.durationMs);
                sysLog.debug(TAG, "Right Turn timed release (%lu ms press)", evt.durationMs);
                break;

            case CMD_HAZARD_ON:
                mpuSensor.setActiveTurnSignal(CMD_OFF);
                outputs.setHazardActive(true);
                extUart.sendCommand(CMD_HAZARD_ON, 0);
                sysLog.info(TAG, "Hazards -> ON");
                break;

            case CMD_HAZARD_OFF:
                outputs.setHazardActive(false);
                extUart.sendCommand(CMD_HAZARD_OFF, 0);
                sysLog.info(TAG, "Hazards -> OFF");
                break;

            case CMD_OFF:
                mpuSensor.setActiveTurnSignal(CMD_OFF);
                outputs.setBlinkersOff();
                outputs.setHazardActive(false);
                extUart.sendCommand(CMD_OFF, 0);
                sysLog.info(TAG, "Turn Signals / Hazards -> OFF");
                break;

            // ----------------------------------------------------------------
            // Horn & Brake (Physical Switch + MPU6050 Auto-Brake)
            // ----------------------------------------------------------------
            case CMD_HORN_ON:
                outputs.setHornActive(true);
                sysLog.info(TAG, "Horn -> ON");
                break;

            case CMD_HORN_OFF:
                outputs.setHornActive(false);
                sysLog.info(TAG, "Horn -> OFF");
                break;

            case CMD_BRAKE_ON:
                mpuSensor.setPhysicalBrakePressed(true);
                extUart.sendCommand(CMD_BRAKE_ON, 0);
                if (!useIgnition || (inputs.getRawMask() & kMaskIgnition) != 0) {
                    outputs.setBrakeActive(true);
                }
                sysLog.debug(TAG, "Physical Brake -> ON");
                break;

            case CMD_BRAKE_OFF:
                mpuSensor.setPhysicalBrakePressed(false);
                extUart.sendCommand(CMD_BRAKE_OFF, 0);
                if (!useMPUBrake || !mpuSensor.isBrakeActive()) {
                    outputs.setBrakeActive(false);
                }
                sysLog.debug(TAG, "Physical Brake -> OFF");
                break;

            case CMD_AUTO_BRAKE_ON:
                if (!useIgnition || (inputs.getRawMask() & kMaskIgnition) != 0) {
                    outputs.setBrakeActive(true);
                }
                break;

            case CMD_AUTO_BRAKE_OFF:
                outputs.setEmergencyBrake(false);
                if (!inputs.isBrakePressed()) {
                    outputs.setBrakeActive(false);
                }
                break;

            case CMD_EMERGENCY_BRAKE:
                if (!useIgnition || (inputs.getRawMask() & kMaskIgnition) != 0) {
                    outputs.setEmergencyBrake(true);
                }
                break;
            // ----------------------------------------------------------------
            // Ignition, Calibration, Portal, Relays & Power States
            // ----------------------------------------------------------------
            case CMD_IGNITION_ON:
                outputs.setIgnition(useIgnition);
                extUart.sendCommand(CMD_IGNITION_ON, 0);
                if (autoLaunchWebOnIgn) {
                    webPortal.start();
                }
                sysLog.info(TAG, "Ignition -> ON");
                break;

            case CMD_IGNITION_OFF:
                outputs.setIgnition(false);
                extUart.sendCommand(CMD_IGNITION_OFF, 0);
                if (useIgnition) {
                    outputs.setBrakeActive(false);
                    outputs.setEmergencyBrake(false);
                    if (!outputs.getDiagState().hazardActive) {
                        inputs.notifySignalsOff();
                        mpuSensor.setActiveTurnSignal(CMD_OFF);
                        outputs.setBlinkersOff();
                    }
                }
                if (webPortal.isRunning() && webPortal.getPortalTimeoutMs() > 0) {
                    webPortal.stop();
                }
                sysLog.info(TAG, "Ignition -> OFF");
                break;

            case CMD_CALIBRATE:
                if (mpuSensor.calibrate()) {
                    sysLog.info(TAG, "MPU6050 calibration triggered");
                }
                break;

            case CMD_CALIBRATED:
                outputs.flashAllCorners(3, 70, 70);
                sysLog.info(TAG, "MPU6050 calibration confirmed (3x flash)");
                break;

            case CMD_WEB:
                webPortal.start();
                sysLog.info(TAG, "Web Portal requested via button combo");
                break;

            case CMD_SLEEP_ENTER:
                extUart.sendCommand(CMD_SLEEP_ENTER, 0);
                extUart.prepareForSleep();
                sysLog.debug(TAG, "Dispatched CMD_SLEEP_ENTER to UART2");
                break;

            case CMD_WAKE_UP:
                extUart.resumeFromSleep();
                extUart.sendCommand(CMD_WAKE_UP, 0);
                sysLog.debug(TAG, "Dispatched CMD_WAKE_UP to UART2");
                break;

            case CMD_RELAY7_ON:
                outputs.setRelay7Active(true);
                sysLog.info(TAG, "Auxiliary Relay 7 -> ON");
                break;

            case CMD_RELAY7_OFF:
                outputs.setRelay7Active(false);
                sysLog.info(TAG, "Auxiliary Relay 7 -> OFF");
                break;

            case CMD_RELAY8_ON:
                outputs.setRelay8Active(true);
                sysLog.info(TAG, "Auxiliary Relay 8 -> ON");
                break;

            case CMD_RELAY8_OFF:
                outputs.setRelay8Active(false);
                sysLog.info(TAG, "Auxiliary Relay 8 -> OFF");
                break;

            case CMD_ALL_LAMPS_ON:
                outputs.allLampsOn();
                sysLog.info(TAG, "All 4 corner lights -> ON");
                break;

            case CMD_ALL_LAMPS_OFF:
                outputs.allLampsOff();
                sysLog.info(TAG, "All 4 corner lights -> OFF");
                break;

            default:
                break;
        }
    }

    void runEventTask(void* arg) {
        QueueHandle_t q = inputs.queueHandle();
        ButtonEvent evt;

        while (true) {
            if (q != nullptr && xQueueReceive(q, &evt, portMAX_DELAY) == pdTRUE) {
                processEvent(evt);
            } else {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        }
    }

} // namespace

// ============================================================================
// Public EventDispatcher Interface (Global Instance)
// ============================================================================
EventDispatcher events;

esp_err_t EventDispatcher::begin(UBaseType_t taskPriority, uint32_t stackSize, BaseType_t coreId) const {
    if (inputs.queueHandle() == nullptr) {
        sysLog.error(TAG, "Cannot start EventDispatcher: input event queue is null!");
        return ESP_ERR_INVALID_STATE;
    }

    BaseType_t res = xTaskCreatePinnedToCore(
        &runEventTask,
        "event_ctrl_task",
        stackSize,
        nullptr,
        taskPriority,
        &s_taskHandle,
        coreId
    );
    if (res != pdPASS) {
        sysLog.error(TAG, "Failed to create event dispatcher task!");
        return ESP_ERR_NO_MEM;
    }

    sysLog.info(TAG, "Event dispatcher running on Core %d", coreId);
    return ESP_OK;
}

UBaseType_t EventDispatcher::stackWordsRemaining() const noexcept {
    return (s_taskHandle != nullptr) ? uxTaskGetStackHighWaterMark(s_taskHandle) : 0;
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
        {"Running Lights Stack",     kRunningTaskCore,    []() noexcept { return outputs.stackWordsRemaining().runningWords; }},
        {"Web Portal Task Stack",    kWebTaskCore,        []() noexcept { return webPortal.stackWordsRemaining(); }},
        {"Logger Worker Stack",      kLogTaskCore,        []() noexcept { return sysLog.stackWordsRemaining(); }},
        {"External UART2 Stack",     kUartTaskCore,       []() noexcept { return extUart.stackWordsRemaining(); }},
        {"Watchdog Heartbeat Stack", kCore0WdtTaskCore,   []() noexcept { return supervisor.stackWordsRemaining().core0WdtWords; }}
    };

    return TaskStackList{kTaskTable, sizeof(kTaskTable) / sizeof(kTaskTable[0])};
}
