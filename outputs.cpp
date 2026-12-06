#include "outputs.hpp"
#include "inputs.hpp"
#include "mpu_sensor.hpp"
#include "logging.hpp"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace {
    constexpr const char* TAG = "OUTPUTS";

    // ========================================================================
    // 1. Module-Private Mailboxes, Mutexes & Task Handles
    // ========================================================================
    enum ActiveSide : uint8_t {
        SIDE_NONE  = 0,
        SIDE_LEFT  = 1,
        SIDE_RIGHT = 2
    };

    enum BlinkCmdType : uint8_t {
        BLINK_CMD_NONE = 0,
        BLINK_CMD_LEFT,
        BLINK_CMD_LEFT_TIME,
        BLINK_CMD_RIGHT,
        BLINK_CMD_RIGHT_TIME,
        BLINK_CMD_OFF
    };

    struct BlinkCmd {
        BlinkCmdType type       = BLINK_CMD_NONE;
        uint32_t     durationMs = 0;
    };

    struct BrakeCmdState {
        bool     active    = false;
        bool     emergency = false;
        uint32_t seq       = 0;
    };

    struct BlinkerOutState {
        bool leftActive  = false;
        bool rightActive = false;
        bool phaseOn     = false;
    };

    struct HazardOutState {
        bool     active       = false;
        bool     flashOn      = false;
        uint32_t phaseStartMs = 0;
    };

    struct BrakeOutState {
        bool requested = false;
        bool flashOn   = false;
    };

    SemaphoreHandle_t s_gpioMutex          = nullptr;
    SemaphoreHandle_t s_brakeCmdMutex      = nullptr;

    QueueHandle_t     s_blinkerCmdQueue    = nullptr; // 4-item FIFO queue of BlinkCmd
    QueueHandle_t     s_hazardCmdMailbox   = nullptr; // bool
    QueueHandle_t     s_brakeCmdMailbox    = nullptr; // BrakeCmdState
    QueueHandle_t     s_hornCmdMailbox     = nullptr; // bool
    QueueHandle_t     s_ignCmdMailbox      = nullptr; // bool
    QueueHandle_t     s_relay7CmdMailbox   = nullptr; // bool
    QueueHandle_t     s_relay8CmdMailbox   = nullptr; // bool
    QueueHandle_t     s_allLampsOutMailbox = nullptr; // bool
    QueueHandle_t     s_calFlashMailbox    = nullptr; // bool

    QueueHandle_t     s_blinkerOutMailbox  = nullptr; // BlinkerOutState
    QueueHandle_t     s_hazardOutMailbox   = nullptr; // HazardOutState
    QueueHandle_t     s_brakeOutMailbox    = nullptr; // BrakeOutState
    QueueHandle_t     s_hornOutMailbox     = nullptr; // bool
    QueueHandle_t     s_relay7OutMailbox   = nullptr; // bool
    QueueHandle_t     s_relay8OutMailbox   = nullptr; // bool

    TaskHandle_t      s_blinkerTaskHandle  = nullptr;
    TaskHandle_t      s_hazardTaskHandle   = nullptr;
    TaskHandle_t      s_brakeTaskHandle    = nullptr;
    TaskHandle_t      s_hornTaskHandle     = nullptr;
    TaskHandle_t      s_runningTaskHandle  = nullptr;

    uint32_t          s_brakeCmdSeq        = 0;

    // ========================================================================
    // 2. Mailbox, GPIO & Priority Arbitrator Helpers
    // ========================================================================
    template <typename T>
    T peekMailbox(QueueHandle_t mailbox, T defaultVal) {
        T val = defaultVal;
        if (mailbox != nullptr) {
            xQueuePeek(mailbox, &val, 0);
        }
        return val;
    }

    template <typename T>
    void writeMailbox(QueueHandle_t mailbox, T val) {
        if (mailbox != nullptr) {
            xQueueOverwrite(mailbox, &val);
        }
    }

    void writePin(uint8_t pin, bool active) noexcept {
        const uint8_t level = kActiveHighOutputs ? (active ? HIGH : LOW) : (active ? LOW : HIGH);
        digitalWrite(pin, level);
    }

    void applyCornerLights() {
        if (s_gpioMutex == nullptr) return;
        if (xSemaphoreTake(s_gpioMutex, pdMS_TO_TICKS(10)) != pdTRUE) return;

        if (peekMailbox(s_calFlashMailbox, false)) {
            xSemaphoreGive(s_gpioMutex);
            return;
        }

        if (peekMailbox(s_allLampsOutMailbox, false)) {
            writePin(kPinFrontLeft,  true);
            writePin(kPinFrontRight, true);
            writePin(kPinRearLeft,   true);
            writePin(kPinRearRight,  true);
            xSemaphoreGive(s_gpioMutex);
            return;
        }

        const HazardOutState  haz   = peekMailbox(s_hazardOutMailbox,  HazardOutState{});
        const BlinkerOutState blink = peekMailbox(s_blinkerOutMailbox, BlinkerOutState{});
        const BrakeOutState   brake = peekMailbox(s_brakeOutMailbox,   BrakeOutState{});

        bool fl = false;
        bool fr = false;
        bool rl = brake.requested && brake.flashOn;
        bool rr = brake.requested && brake.flashOn;

        if (haz.active) {
            fl = haz.flashOn;
            fr = haz.flashOn;
            rl = brake.requested ? brake.flashOn : haz.flashOn;
            rr = brake.requested ? brake.flashOn : haz.flashOn;
        } else if (blink.leftActive || blink.rightActive) {
            if (blink.leftActive) {
                fl = blink.phaseOn;
                rl = blink.phaseOn;
            }
            if (blink.rightActive) {
                fr = blink.phaseOn;
                rr = blink.phaseOn;
            }
        }

        writePin(kPinFrontLeft,  fl);
        writePin(kPinFrontRight, fr);
        writePin(kPinRearLeft,   rl);
        writePin(kPinRearRight,  rr);

        xSemaphoreGive(s_gpioMutex);
    }

    // ========================================================================
    // 3. Dedicated Core 0 Actuator Tasks
    // ========================================================================
    void runBlinkerTask(void* arg) {
        ActiveSide side         = SIDE_NONE;
        bool       flashOn      = false;
        bool       timedMode    = false;
        uint32_t   cancelAtMs   = 0;
        uint32_t   lastToggleMs = 0;

        while (true) {
            const uint32_t now = millis();
            BlinkCmd cmd;

            while (s_blinkerCmdQueue != nullptr && xQueueReceive(s_blinkerCmdQueue, &cmd, 0) == pdTRUE) {
                if (cmd.type == BLINK_CMD_OFF) {
                    side      = SIDE_NONE;
                    flashOn   = false;
                    timedMode = false;
                    writeMailbox(s_blinkerOutMailbox, BlinkerOutState{false, false, false});
                    applyCornerLights();
                } else if (cmd.type == BLINK_CMD_LEFT || cmd.type == BLINK_CMD_RIGHT) {
                    side         = (cmd.type == BLINK_CMD_LEFT) ? SIDE_LEFT : SIDE_RIGHT;
                    flashOn      = true;
                    timedMode    = false;
                    lastToggleMs = now;
                    writeMailbox(s_blinkerOutMailbox, BlinkerOutState{side == SIDE_LEFT, side == SIDE_RIGHT, true});
                    applyCornerLights();
                } else if (cmd.type == BLINK_CMD_LEFT_TIME || cmd.type == BLINK_CMD_RIGHT_TIME) {
                    const ActiveSide reqSide = (cmd.type == BLINK_CMD_LEFT_TIME) ? SIDE_LEFT : SIDE_RIGHT;
                    if (side == reqSide) {
                        if (cmd.durationMs <= blinkerShortPressMaxMs) {
                            timedMode  = true;
                            cancelAtMs = now + blinkerShortDurationMs;
                            sysLog.info(TAG, "Short blinker duration set (%lu ms)", blinkerShortDurationMs);
                        } else if (cmd.durationMs <= blinkerMedPressMaxMs) {
                            timedMode  = true;
                            cancelAtMs = now + blinkerMedDurationMs;
                            sysLog.info(TAG, "Medium blinker duration set (%lu ms)", blinkerMedDurationMs);
                        } else {
                            timedMode = false;
                            sysLog.info(TAG, "Indefinite blinker latched");
                        }
                    }
                }
            }

            if (side != SIDE_NONE) {
                if (timedMode && static_cast<int32_t>(now - cancelAtMs) >= 0) {
                    side      = SIDE_NONE;
                    flashOn   = false;
                    timedMode = false;
                    writeMailbox(s_blinkerOutMailbox, BlinkerOutState{false, false, false});
                    applyCornerLights();
                    inputs.notifySignalsOff();
                    mpuSensor.setActiveTurnSignal(CMD_OFF);
                    sysLog.info(TAG, "Timed blinker auto-canceled");
                } else if ((now - lastToggleMs) >= blinkerRateMs) {
                    flashOn      = !flashOn;
                    lastToggleMs = now;
                    writeMailbox(s_blinkerOutMailbox, BlinkerOutState{side == SIDE_LEFT, side == SIDE_RIGHT, flashOn});
                    applyCornerLights();
                }
            }

            vTaskDelay(pdMS_TO_TICKS((side != SIDE_NONE) ? 10 : 25));
        }
    }
    void runHazardTask(void* arg) {
        bool     active       = false;
        bool     flashOn      = false;
        uint32_t phaseStartMs = 0;

        while (true) {
            const bool     wantHazard = peekMailbox(s_hazardCmdMailbox, false);
            const uint32_t now        = millis();

            if (!wantHazard) {
                if (active) {
                    active       = false;
                    flashOn      = false;
                    phaseStartMs = 0;
                    writeMailbox(s_hazardOutMailbox, HazardOutState{false, false, 0});
                    applyCornerLights();
                }
            } else {
                if (!active) {
                    active       = true;
                    flashOn      = true;
                    phaseStartMs = now;
                    writeMailbox(s_hazardOutMailbox, HazardOutState{true, true, phaseStartMs});
                    applyCornerLights();
                } else if ((now - phaseStartMs) >= hazardRateMs) {
                    flashOn      = !flashOn;
                    phaseStartMs = now;
                    writeMailbox(s_hazardOutMailbox, HazardOutState{true, flashOn, phaseStartMs});
                    applyCornerLights();
                }
            }

            vTaskDelay(pdMS_TO_TICKS(active ? 10 : 25));
        }
    }

    void runBrakeTask(void* arg) {
        uint32_t      lastSeq   = 0;
        bool          active    = false;
        bool          emergency = false;
        uint32_t      startMs   = 0;
        BrakeOutState prevOut;

        while (true) {
            const BrakeCmdState  cmd = peekMailbox(s_brakeCmdMailbox, BrakeCmdState{});
            const HazardOutState haz = peekMailbox(s_hazardOutMailbox, HazardOutState{});
            const uint32_t       now = millis();

            if (cmd.seq != lastSeq) {
                lastSeq   = cmd.seq;
                active    = cmd.active;
                emergency = cmd.emergency;
                if (active) {
                    startMs = now;
                }
            }

            BrakeOutState nextOut;
            nextOut.requested = active && useBrakelights;

            if (!nextOut.requested) {
                nextOut.flashOn = false;
            } else if (haz.active) {
                // Phase-locked to hazard_task's full ON+OFF cycle to prevent relay chatter
                const uint32_t halfMs      = (hazardRateMs > 0) ? hazardRateMs : 400;
                const uint32_t fullCycleMs = halfMs * 2;
                const uint8_t  duty        = (hazardBrakeDutyPercent < 15) ? 15 : ((hazardBrakeDutyPercent > 85) ? 85 : hazardBrakeDutyPercent);
                const uint32_t onTimeMs    = (fullCycleMs * duty) / 100;

                uint32_t phaseElapsed = now - haz.phaseStartMs;
                if (phaseElapsed > halfMs) phaseElapsed = halfMs;
                const uint32_t cyclePos = haz.flashOn ? phaseElapsed : (halfMs + phaseElapsed);

                nextOut.flashOn = (cyclePos < onTimeMs);
            } else {
                const uint32_t rateMs = emergency ? emergencyFlashRateMs : brakeFlashRateMs;
                const uint32_t durMs  = emergency ? emergencyFlashDurationMs : brakeFlashDurationMs;
                const uint32_t elap   = now - startMs;

                if (rateMs > 0 && (durMs == 0 || elap < durMs)) {
                    nextOut.flashOn = ((elap / rateMs) % 2) == 0;
                } else {
                    nextOut.flashOn = true;
                }
            }

            if (nextOut.requested != prevOut.requested || nextOut.flashOn != prevOut.flashOn) {
                prevOut = nextOut;
                writeMailbox(s_brakeOutMailbox, nextOut);
                applyCornerLights();
            }

            vTaskDelay(pdMS_TO_TICKS(nextOut.requested ? 10 : 25));
        }
    }

    void runHornTask(void* arg) {
        bool currentOut = false;
        while (true) {
            const bool wantHorn = peekMailbox(s_hornCmdMailbox, false);
            if (wantHorn != currentOut) {
                currentOut = wantHorn;
                writePin(kPinHorn, currentOut);
                writeMailbox(s_hornOutMailbox, currentOut);
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    void runRunningTask(void* arg) {
        bool currentOut = false;
        while (true) {
            const bool ignOn   = peekMailbox(s_ignCmdMailbox, false);
            const bool wantRun = useIgnition && useRunningLights && ignOn;
            if (wantRun != currentOut) {
                currentOut = wantRun;
                writePin(kPinRunning, currentOut);
            }
            vTaskDelay(pdMS_TO_TICKS(25));
        }
    }

} // namespace

// ============================================================================
// 4. Public OutputController Interface (Global Instance)
// ============================================================================
OutputController outputs;

esp_err_t OutputController::begin() const {
    const uint8_t allPins[] = {
        kPinFrontLeft, kPinFrontRight, kPinRearLeft, kPinRearRight,
        kPinRunning, kPinHorn, kPinRelay7, kPinRelay8
    };
    for (uint8_t pin : allPins) {
        pinMode(pin, OUTPUT);
        writePin(pin, false);
    }

    s_gpioMutex          = xSemaphoreCreateMutex();
    s_brakeCmdMutex      = xSemaphoreCreateMutex();
    s_blinkerCmdQueue    = xQueueCreate(4, sizeof(BlinkCmd));
    s_hazardCmdMailbox   = xQueueCreate(1, sizeof(bool));
    s_brakeCmdMailbox    = xQueueCreate(1, sizeof(BrakeCmdState));
    s_hornCmdMailbox     = xQueueCreate(1, sizeof(bool));
    s_ignCmdMailbox      = xQueueCreate(1, sizeof(bool));
    s_relay7CmdMailbox   = xQueueCreate(1, sizeof(bool));
    s_relay8CmdMailbox   = xQueueCreate(1, sizeof(bool));
    s_allLampsOutMailbox = xQueueCreate(1, sizeof(bool));
    s_calFlashMailbox    = xQueueCreate(1, sizeof(bool));

    s_blinkerOutMailbox  = xQueueCreate(1, sizeof(BlinkerOutState));
    s_hazardOutMailbox   = xQueueCreate(1, sizeof(HazardOutState));
    s_brakeOutMailbox    = xQueueCreate(1, sizeof(BrakeOutState));
    s_hornOutMailbox     = xQueueCreate(1, sizeof(bool));
    s_relay7OutMailbox   = xQueueCreate(1, sizeof(bool));
    s_relay8OutMailbox   = xQueueCreate(1, sizeof(bool));

    if (!s_gpioMutex || !s_brakeCmdMutex || !s_blinkerCmdQueue || !s_hazardCmdMailbox ||
        !s_brakeCmdMailbox || !s_hornCmdMailbox || !s_ignCmdMailbox || !s_relay7CmdMailbox ||
        !s_relay8CmdMailbox || !s_allLampsOutMailbox || !s_calFlashMailbox ||
        !s_blinkerOutMailbox || !s_hazardOutMailbox || !s_brakeOutMailbox ||
        !s_hornOutMailbox || !s_relay7OutMailbox || !s_relay8OutMailbox) {
        sysLog.error(TAG, "Failed to create output mailboxes or mutexes!");
        return ESP_ERR_NO_MEM;
    }

    writeMailbox(s_hazardCmdMailbox,   false);
    writeMailbox(s_brakeCmdMailbox,    BrakeCmdState{});
    writeMailbox(s_hornCmdMailbox,     false);
    writeMailbox(s_ignCmdMailbox,      false);
    writeMailbox(s_relay7CmdMailbox,   false);
    writeMailbox(s_relay8CmdMailbox,   false);
    writeMailbox(s_allLampsOutMailbox, false);
    writeMailbox(s_calFlashMailbox,    false);

    writeMailbox(s_blinkerOutMailbox,  BlinkerOutState{});
    writeMailbox(s_hazardOutMailbox,   HazardOutState{});
    writeMailbox(s_brakeOutMailbox,    BrakeOutState{});
    writeMailbox(s_hornOutMailbox,     false);
    writeMailbox(s_relay7OutMailbox,   false);
    writeMailbox(s_relay8OutMailbox,   false);

    if (xTaskCreatePinnedToCore(&runBlinkerTask, "blinker_task", kBlinkerTaskStack, nullptr, kBlinkerTaskPriority, &s_blinkerTaskHandle, kBlinkerTaskCore) != pdPASS ||
        xTaskCreatePinnedToCore(&runHazardTask,  "hazard_task",  kHazardTaskStack,  nullptr, kHazardTaskPriority,  &s_hazardTaskHandle,  kHazardTaskCore)  != pdPASS ||
        xTaskCreatePinnedToCore(&runBrakeTask,   "brake_task",   kBrakeTaskStack,   nullptr, kBrakeTaskPriority,   &s_brakeTaskHandle,   kBrakeTaskCore)   != pdPASS ||
        xTaskCreatePinnedToCore(&runHornTask,    "horn_task",    kHornTaskStack,    nullptr, kHornTaskPriority,    &s_hornTaskHandle,    kHornTaskCore)    != pdPASS ||
        xTaskCreatePinnedToCore(&runRunningTask, "running_task", kRunningTaskStack, nullptr, kRunningTaskPriority, &s_runningTaskHandle, kRunningTaskCore) != pdPASS) {
        sysLog.error(TAG, "Failed to create one or more output tasks!");
        return ESP_ERR_NO_MEM;
    }

    sysLog.info(TAG, "Output actuator tasks initialized on Core %d", kBlinkerTaskCore);
    return ESP_OK;
}
void OutputController::setLeftBlinker() const noexcept {
    if (s_blinkerCmdQueue != nullptr) {
        const BlinkCmd cmd{BLINK_CMD_LEFT, 0};
        xQueueSend(s_blinkerCmdQueue, &cmd, 0);
    }
}

void OutputController::setLeftBlinkerTimed(uint32_t pressDurationMs) const noexcept {
    if (s_blinkerCmdQueue != nullptr) {
        const BlinkCmd cmd{BLINK_CMD_LEFT_TIME, pressDurationMs};
        xQueueSend(s_blinkerCmdQueue, &cmd, 0);
    }
}

void OutputController::setRightBlinker() const noexcept {
    if (s_blinkerCmdQueue != nullptr) {
        const BlinkCmd cmd{BLINK_CMD_RIGHT, 0};
        xQueueSend(s_blinkerCmdQueue, &cmd, 0);
    }
}

void OutputController::setRightBlinkerTimed(uint32_t pressDurationMs) const noexcept {
    if (s_blinkerCmdQueue != nullptr) {
        const BlinkCmd cmd{BLINK_CMD_RIGHT_TIME, pressDurationMs};
        xQueueSend(s_blinkerCmdQueue, &cmd, 0);
    }
}

void OutputController::setBlinkersOff() const noexcept {
    if (s_blinkerCmdQueue != nullptr) {
        xQueueReset(s_blinkerCmdQueue);
        const BlinkCmd cmd{BLINK_CMD_OFF, 0};
        xQueueSend(s_blinkerCmdQueue, &cmd, 0);
    }
}

void OutputController::setHazardActive(bool active) const noexcept {
    if (active) {
        setBlinkersOff();
    }
    writeMailbox(s_hazardCmdMailbox, active);
}

void OutputController::setBrakeActive(bool active) const noexcept {
    if (s_brakeCmdMutex != nullptr && xSemaphoreTake(s_brakeCmdMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        const BrakeCmdState cur = peekMailbox(s_brakeCmdMailbox, BrakeCmdState{});
        if (active || !cur.emergency) {
            writeMailbox(s_brakeCmdMailbox, BrakeCmdState{active, active ? cur.emergency : false, ++s_brakeCmdSeq});
        }
        xSemaphoreGive(s_brakeCmdMutex);
    }
}

void OutputController::setEmergencyBrake(bool active) const noexcept {
    if (s_brakeCmdMutex != nullptr && xSemaphoreTake(s_brakeCmdMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        writeMailbox(s_brakeCmdMailbox, BrakeCmdState{active, active, ++s_brakeCmdSeq});
        xSemaphoreGive(s_brakeCmdMutex);
    }
}

void OutputController::setHornActive(bool active) const noexcept {
    writeMailbox(s_hornCmdMailbox, active);
}

void OutputController::setIgnition(bool on) const noexcept {
    writeMailbox(s_ignCmdMailbox, on);
}

void OutputController::setRelay7Active(bool active) const noexcept {
    writeMailbox(s_relay7CmdMailbox, active);
    writePin(kPinRelay7, active);
    writeMailbox(s_relay7OutMailbox, active);
}

void OutputController::setRelay8Active(bool active) const noexcept {
    writeMailbox(s_relay8CmdMailbox, active);
    writePin(kPinRelay8, active);
    writeMailbox(s_relay8OutMailbox, active);
}

void OutputController::allLampsOn() const noexcept {
    writeMailbox(s_allLampsOutMailbox, true);
    applyCornerLights();
}

void OutputController::allLampsOff() const noexcept {
    setBlinkersOff();
    setHazardActive(false);
    setBrakeActive(false);
    setEmergencyBrake(false);

    writeMailbox(s_allLampsOutMailbox, false);
    writeMailbox(s_blinkerOutMailbox,  BlinkerOutState{});
    writeMailbox(s_hazardOutMailbox,   HazardOutState{});
    writeMailbox(s_brakeOutMailbox,    BrakeOutState{});

    applyCornerLights();
}

void OutputController::flashAllCorners(uint8_t flashes, uint32_t onMs, uint32_t offMs) const {
    setBlinkersOff();
    setHazardActive(false);
    writeMailbox(s_calFlashMailbox, true);

    for (uint8_t i = 0; i < flashes; ++i) {
        if (s_gpioMutex != nullptr && xSemaphoreTake(s_gpioMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            writePin(kPinFrontLeft,  true);
            writePin(kPinFrontRight, true);
            writePin(kPinRearLeft,   true);
            writePin(kPinRearRight,  true);
            xSemaphoreGive(s_gpioMutex);
        }
        vTaskDelay(pdMS_TO_TICKS(onMs));

        if (s_gpioMutex != nullptr && xSemaphoreTake(s_gpioMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            writePin(kPinFrontLeft,  false);
            writePin(kPinFrontRight, false);
            writePin(kPinRearLeft,   false);
            writePin(kPinRearRight,  false);
            xSemaphoreGive(s_gpioMutex);
        }
        if (i + 1 < flashes) {
            vTaskDelay(pdMS_TO_TICKS(offMs));
        }
    }

    writeMailbox(s_calFlashMailbox, false);
    applyCornerLights();
}

void OutputController::allOff() const noexcept {
    setBlinkersOff();
    setHazardActive(false);
    setBrakeActive(false);
    setEmergencyBrake(false);
    setHornActive(false);
    setRelay7Active(false);
    setRelay8Active(false);

    writeMailbox(s_allLampsOutMailbox, false);
    writeMailbox(s_calFlashMailbox,    false);
    writeMailbox(s_blinkerOutMailbox,  BlinkerOutState{});
    writeMailbox(s_hazardOutMailbox,   HazardOutState{});
    writeMailbox(s_brakeOutMailbox,    BrakeOutState{});
    writeMailbox(s_hornOutMailbox,     false);
    writeMailbox(s_relay7OutMailbox,   false);
    writeMailbox(s_relay8OutMailbox,   false);

    if (s_gpioMutex != nullptr && xSemaphoreTake(s_gpioMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        writePin(kPinFrontLeft,  false);
        writePin(kPinFrontRight, false);
        writePin(kPinRearLeft,   false);
        writePin(kPinRearRight,  false);
        writePin(kPinRunning,    false);
        writePin(kPinHorn,       false);
        writePin(kPinRelay7,     false);
        writePin(kPinRelay8,     false);
        xSemaphoreGive(s_gpioMutex);
    } else {
        writePin(kPinFrontLeft,  false);
        writePin(kPinFrontRight, false);
        writePin(kPinRearLeft,   false);
        writePin(kPinRearRight,  false);
        writePin(kPinRunning,    false);
        writePin(kPinHorn,       false);
        writePin(kPinRelay7,     false);
        writePin(kPinRelay8,     false);
    }
}

OutputDiagState OutputController::getDiagState() const noexcept {
    OutputDiagState st;
    const BlinkerOutState blk      = peekMailbox(s_blinkerOutMailbox,  BlinkerOutState{});
    const BrakeOutState   brk      = peekMailbox(s_brakeOutMailbox,    BrakeOutState{});
    const HazardOutState  haz      = peekMailbox(s_hazardOutMailbox,   HazardOutState{});
    const bool            allLamps = peekMailbox(s_allLampsOutMailbox, false);

    st.hazardActive   = haz.active;
    st.brakeRequested = brk.requested;
    st.horn           = peekMailbox(s_hornOutMailbox,   false);
    st.relay7         = peekMailbox(s_relay7OutMailbox, false);
    st.relay8         = peekMailbox(s_relay8OutMailbox, false);
    st.running        = useIgnition && useRunningLights && peekMailbox(s_ignCmdMailbox, false);

    if (allLamps) {
        st.frontLeft  = true;
        st.frontRight = true;
        st.rearLeft   = true;
        st.rearRight  = true;
    } else if (haz.active) {
        st.frontLeft  = haz.flashOn;
        st.frontRight = haz.flashOn;
        st.rearLeft   = brk.requested ? brk.flashOn : haz.flashOn;
        st.rearRight  = brk.requested ? brk.flashOn : haz.flashOn;
    } else {
        st.frontLeft  = blk.leftActive  && blk.phaseOn;
        st.frontRight = blk.rightActive && blk.phaseOn;
        st.rearLeft   = (blk.leftActive  && blk.phaseOn) || (!blk.leftActive  && brk.requested && brk.flashOn);
        st.rearRight  = (blk.rightActive && blk.phaseOn) || (!blk.rightActive && brk.requested && brk.flashOn);
    }
    return st;
}

OutputStackStats OutputController::stackWordsRemaining() const noexcept {
    OutputStackStats stats;
    stats.blinkerWords = (s_blinkerTaskHandle != nullptr) ? uxTaskGetStackHighWaterMark(s_blinkerTaskHandle) : 0;
    stats.hazardWords  = (s_hazardTaskHandle  != nullptr) ? uxTaskGetStackHighWaterMark(s_hazardTaskHandle)  : 0;
    stats.brakeWords   = (s_brakeTaskHandle   != nullptr) ? uxTaskGetStackHighWaterMark(s_brakeTaskHandle)   : 0;
    stats.hornWords    = (s_hornTaskHandle    != nullptr) ? uxTaskGetStackHighWaterMark(s_hornTaskHandle)    : 0;
    stats.runningWords = (s_runningTaskHandle != nullptr) ? uxTaskGetStackHighWaterMark(s_runningTaskHandle) : 0;
    return stats;
}
