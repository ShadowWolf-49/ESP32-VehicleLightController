#include "outputs.hpp"
#include "inputs.hpp"
#include "logging.hpp"
#include "mpu_sensor.hpp"
#include "driver/gpio.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace {
    constexpr const char* TAG = "OUTPUTS";

    // ========================================================================
    // 1. Module-Private Task Handles, Mailboxes & Priority Arbitrator State
    // ========================================================================
    TaskHandle_t s_blinkerTaskHandle  = nullptr; // Handle for blinker_task
    TaskHandle_t s_hazardTaskHandle   = nullptr; // Handle for hazard_task
    TaskHandle_t s_brakeTaskHandle    = nullptr; // Handle for brake_task
    TaskHandle_t s_hornTaskHandle     = nullptr; // Handle for horn_task
    TaskHandle_t s_ignitionTaskHandle = nullptr; // Handle for ignition_task
    TaskHandle_t s_auxRelayTaskHandle = nullptr; // Handle for aux_relay_task

    SemaphoreHandle_t s_gpioMutex     = nullptr; // Mutex protecting shared corner GPIO updates
    SemaphoreHandle_t s_brakeCmdMutex = nullptr; // Mutex protecting atomic BrakeCommand read-modify-write

    // Command Mailboxes (Incoming requests sent from EventDispatcher to each task)
    enum BlinkerCmdType : uint8_t {
        BLINK_CMD_OFF,           // Cancel active turn signal immediately
        BLINK_CMD_LEFT,          // Start left turn signal
        BLINK_CMD_RIGHT,         // Start right turn signal
        BLINK_CMD_LEFT_RELEASE,  // Left button released (durationMs sets short/med/indefinite)
        BLINK_CMD_RIGHT_RELEASE  // Right button released (durationMs sets short/med/indefinite)
    };

    struct BlinkerCommand {
        BlinkerCmdType type       = BLINK_CMD_OFF;
        uint32_t       durationMs = 0;
        uint8_t        seq        = 0;
    };

    struct BrakeCommand {
        bool standardActive  = false; // True when physical pedal or MPU auto-brake is active
        bool emergencyActive = false; // True when MPU severe deceleration is active
    };

    QueueHandle_t s_blinkerCmdMailbox  = nullptr; // 1-item mailbox holding BlinkerCommand
    QueueHandle_t s_hazardCmdMailbox   = nullptr; // 1-item mailbox holding bool (hazards ON)
    QueueHandle_t s_brakeCmdMailbox    = nullptr; // 1-item mailbox holding BrakeCommand
    QueueHandle_t s_hornCmdMailbox     = nullptr; // 1-item mailbox holding bool (horn relay ON)
    QueueHandle_t s_ignitionCmdMailbox = nullptr; // 1-item mailbox holding bool (ignition ON)
    QueueHandle_t s_relay7CmdMailbox   = nullptr; // 1-item mailbox holding bool (Relay 7 ON)
    QueueHandle_t s_relay8CmdMailbox   = nullptr; // 1-item mailbox holding bool (Relay 8 ON)

    // Resolved Output State Mailboxes (Written by each task, read by corner arbitrator)
    struct BlinkerOutState {
        bool leftActive  = false; // True while Left turn mode is active (ON or OFF phase)
        bool rightActive = false; // True while Right turn mode is active (ON or OFF phase)
        bool phaseOn     = false; // Current flash phase (true = lamp lit, false = dark)
    };

    struct HazardOutState {
        bool     active       = false; // True while hazard mode is engaged
        bool     flashOn      = false; // Current flash phase (true = lamp lit, false = dark)
        uint32_t phaseStartMs = 0;     // Exact timestamp when current ON or OFF half-period started
    };

    struct BrakeOutState {
        bool requested = false; // True whenever braking is actively demanded
        bool outputLit = false; // Current resolved ON/OFF state (solid, flashing, or PWM slice)
    };

    QueueHandle_t s_blinkerOutMailbox = nullptr; // 1-item mailbox holding BlinkerOutState
    QueueHandle_t s_hazardOutMailbox  = nullptr; // 1-item mailbox holding HazardOutState
    QueueHandle_t s_brakeOutMailbox   = nullptr; // 1-item mailbox holding BrakeOutState
    QueueHandle_t s_calFlashMailbox   = nullptr; // 1-item mailbox holding bool (3x cal flash active)
    // ========================================================================
    // 2. Mailbox, GPIO & Priority Arbitrator Helpers
    // ========================================================================

    /**
     * @brief Peeks the current value stored in a 1-item FreeRTOS mailbox queue.
     */
    template <typename T>
    T peekMailbox(QueueHandle_t mailbox, T defaultVal) {
        T val = defaultVal;
        if (mailbox != nullptr) {
            xQueuePeek(mailbox, &val, 0);
        }
        return val;
    }

    /**
     * @brief Atomically overwrites the value stored in a 1-item FreeRTOS mailbox queue.
     */
    template <typename T>
    void writeMailbox(QueueHandle_t mailbox, T val) {
        if (mailbox != nullptr) {
            xQueueOverwrite(mailbox, &val);
        }
    }

    /**
     * @brief Writes a logical ON/OFF state to a physical OutputPin respecting kActiveHighOutputs.
     */
    void writePin(const OutputPin& pin, bool on) {
        const uint32_t level = (on == kActiveHighOutputs) ? 1 : 0;
        gpio_set_level(static_cast<gpio_num_t>(pin.value), level);
    }

    /**
     * @brief Applies priority rules across the 4 outside corner lights (FL, FR, RL, RR):
     *        1. Calibration 3x flash override (flashes all 4 corners simultaneously)
     *        2. Hazards (overrides blinkers on all 4 corners; when braking is requested
     *           during hazards, rear corners modulate continuously at hazardBrakeDutyPercent%
     *           across the entire hazard duration while front corners flash normally)
     *        3. Blinkers (overrides brake lights on the active rear corner during both
     *           ON and OFF flash phases while opposite rear corner shows brake)
     *        4. Brake lights (both rear corners when not overridden by hazards/blinkers)
     */
    void applyCornerLights() {
        if (s_gpioMutex == nullptr) return;

        if (xSemaphoreTake(s_gpioMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            const bool calFlash = peekMailbox(s_calFlashMailbox, false);
            if (calFlash) {
                const bool phaseOn = ((millis() / kCalFlashPeriodMs) % 2) == 0;
                writePin(OutFrontLeft, phaseOn);
                writePin(OutFrontRight, phaseOn);
                writePin(OutRearLeft, phaseOn);
                writePin(OutRearRight, phaseOn);
                xSemaphoreGive(s_gpioMutex);
                return;
            }

            const HazardOutState  haz   = peekMailbox(s_hazardOutMailbox, HazardOutState{});
            const BlinkerOutState blink = peekMailbox(s_blinkerOutMailbox, BlinkerOutState{});
            const BrakeOutState   brake = peekMailbox(s_brakeOutMailbox, BrakeOutState{});

            bool fl = false;
            bool fr = false;
            bool rl = brake.outputLit;
            bool rr = brake.outputLit;

            // Priority 1: Hazards override blinkers on all 4 corners; when braking is active,
            // rear corners modulate via brake duty cycle for the entire duration of hazards
            // or untill breaking is stopped
            if (haz.active) {
                fl = haz.flashOn;
                fr = haz.flashOn;
                rl = brake.requested ? brake.outputLit : haz.flashOn;
                rr = brake.requested ? brake.outputLit : haz.flashOn;
            }
            // Priority 2: Blinkers override brake lights on the active side (both ON & OFF phases)
            else if (blink.leftActive || blink.rightActive) {
                if (blink.leftActive) {
                    fl = blink.phaseOn;
                    rl = blink.phaseOn; // Overrides brake on left rear so it flashes cleanly
                }
                if (blink.rightActive) {
                    fr = blink.phaseOn;
                    rr = blink.phaseOn; // Overrides brake on right rear so it flashes cleanly
                }
            }

            writePin(OutFrontLeft, fl);
            writePin(OutFrontRight, fr);
            writePin(OutRearLeft, rl);
            writePin(OutRearRight, rr);

            xSemaphoreGive(s_gpioMutex);
        }
    }
    // ========================================================================
    // 3. Task 1: Blinkers Task (3-Tier Duration & Indefinite Latch)
    // ========================================================================

    /**
     * @brief Manages Left/Right turn signal flash timing at blinkerRateMs and
     *        enforces short, medium, or indefinite run durations based on button hold time.
     */
    void runBlinkerTask(void* arg) {
        enum ActiveSide : uint8_t { SIDE_NONE, SIDE_LEFT, SIDE_RIGHT };

        ActiveSide side         = SIDE_NONE;
        bool       phaseOn      = false;
        uint32_t   phaseStartMs = 0;
        uint32_t   runStartMs   = 0;
        uint32_t   runLimitMs   = 0; // 0 = indefinite until canceled

        BlinkerCommand cmd;

        while (true) {
            const uint32_t now = millis();

            // Drain every queued blinker command in FIFO order so back-to-back
            // press + quick-tap release events never overwrite each other
            while (s_blinkerCmdMailbox != nullptr &&
                   xQueueReceive(s_blinkerCmdMailbox, &cmd, 0) == pdTRUE) {

                if (cmd.type == BLINK_CMD_OFF) {
                    side       = SIDE_NONE;
                    phaseOn    = false;
                    runLimitMs = 0;
                    writeMailbox(s_blinkerOutMailbox, BlinkerOutState{false, false, false});
                    applyCornerLights();
                } else if (cmd.type == BLINK_CMD_LEFT || cmd.type == BLINK_CMD_RIGHT) {
                    side         = (cmd.type == BLINK_CMD_LEFT) ? SIDE_LEFT : SIDE_RIGHT;
                    phaseOn      = true;
                    phaseStartMs = now;
                    runStartMs   = now;
                    runLimitMs   = 0; // Latched until release classifies short/medium/indefinite
                    writeMailbox(s_blinkerOutMailbox, BlinkerOutState{
                        side == SIDE_LEFT,
                        side == SIDE_RIGHT,
                        true
                    });
                    applyCornerLights();
                } else if ((cmd.type == BLINK_CMD_LEFT_RELEASE && side == SIDE_LEFT) ||
                           (cmd.type == BLINK_CMD_RIGHT_RELEASE && side == SIDE_RIGHT)) {
                    // Classify button hold time into Short, Medium, or Indefinite duration
                    if (cmd.durationMs <= blinkerShortPressMaxMs) {
                        runLimitMs = blinkerShortDurationMs;
                        sysLog.info(TAG, "Short blinker duration set (%lu ms)", runLimitMs);
                    } else if (cmd.durationMs <= blinkerMedPressMaxMs) {
                        runLimitMs = blinkerMedDurationMs;
                        sysLog.info(TAG, "Medium blinker duration set (%lu ms)", runLimitMs);
                    } else {
                        runLimitMs = 0; // Indefinite until manually or MPU auto-canceled
                        sysLog.info(TAG, "Indefinite blinker latched");
                    }
                }
            }

            if (side != SIDE_NONE) {
                // Check if timed short/medium blinker duration has expired
                if (runLimitMs > 0 && (now - runStartMs >= runLimitMs)) {
                    side       = SIDE_NONE;
                    phaseOn    = false;
                    runLimitMs = 0;
                    writeMailbox(s_blinkerOutMailbox, BlinkerOutState{false, false, false});
                    applyCornerLights();

                    // Keep InputController and MPU yaw integrator synced
                    inputs.notifySignalsOff();
                    mpuSensor.setActiveTurnSignal(CMD_OFF);
                    sysLog.info(TAG, "Timed blinker auto-canceled");
                }
                // Toggle ON/OFF at user-defined blinkerRateMs
                else if (now - phaseStartMs >= blinkerRateMs) {
                    phaseStartMs = now;
                    phaseOn      = !phaseOn;
                    writeMailbox(s_blinkerOutMailbox, BlinkerOutState{
                        side == SIDE_LEFT,
                        side == SIDE_RIGHT,
                        phaseOn
                    });
                    applyCornerLights();
                }
            }

            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    // ========================================================================
    // 4. Task 2: Hazards Task (Overrides Blinkers)
    // ========================================================================
    /**
     * @brief Flashes all 4 corner lights simultaneously at hazardRateMs when active,
     *        overriding any active Left or Right blinker state.
     */
    void runHazardTask(void* arg) {
        bool     wasActive    = false;
        bool     phaseOn      = false;
        uint32_t phaseStartMs = 0;

        while (true) {
            const uint32_t now    = millis();
            const bool     active = peekMailbox(s_hazardCmdMailbox, false);

            if (!active) {
                if (wasActive) {
                    wasActive    = false;
                    phaseOn      = false;
                    phaseStartMs = 0;
                    writeMailbox(s_hazardOutMailbox, HazardOutState{false, false, 0});
                    applyCornerLights();
                }
            } else {
                if (!wasActive) {
                    wasActive    = true;
                    phaseOn      = true;
                    phaseStartMs = now;
                    writeMailbox(s_hazardOutMailbox, HazardOutState{true, true, phaseStartMs});
                    applyCornerLights();
                } else if (now - phaseStartMs >= hazardRateMs) {
                    phaseStartMs = now;
                    phaseOn      = !phaseOn;
                    writeMailbox(s_hazardOutMailbox, HazardOutState{true, phaseOn, phaseStartMs});
                    applyCornerLights();
                }
            }

            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    // ========================================================================
    // 5. Task 3: Brakes Task (Flash-to-Solid, Emergency-to-Solid & Hazard PWM)
    // ========================================================================

    /**
     * @brief Controls brake light behavior across three operating modes:
     *        - Hazards Active: Bypasses initial flash/strobe and modulates brake lights
     *          at hazardBrakeDutyPercent% ON / (100 - %)% OFF across the entire hazard cycle.
     *        - Emergency Brake (Hazards OFF): Flashes rapidly for emergencyFlashDurationMs,
     *          then transitions to solid ON.
     *        - Standard Brake (Hazards OFF): Flashes for brakeFlashDurationMs, then solid ON.
     */
    void runBrakeTask(void* arg) {
        bool          wasBraking   = false;
        bool          wasEmergency = false;
        uint32_t      brakeStartMs = 0;
        uint32_t      emergStartMs = 0;
        BrakeOutState prevOut;

        while (true) {
            const uint32_t       now      = millis();
            const BrakeCommand   cmd      = peekMailbox(s_brakeCmdMailbox, BrakeCommand{});
            const HazardOutState haz      = peekMailbox(s_hazardOutMailbox, HazardOutState{});
            const bool           anyBrake = useBrakelights && (cmd.standardActive || cmd.emergencyActive);

            BrakeOutState nextOut;
            nextOut.requested = anyBrake;

            if (!anyBrake) {
                wasBraking        = false;
                wasEmergency      = false;
                nextOut.outputLit = false;
            }
            // Mode A: While Hazards are active, modulate rear brake lamps at hazardBrakeDutyPercent%
            // locked directly to runHazardTask's live ON/OFF phase so it never drifts.
            else if (haz.active) {
                wasBraking   = true;
                brakeStartMs = now - brakeFlashDurationMs;
                if (cmd.emergencyActive) {
                    wasEmergency = true;
                    emergStartMs = now - emergencyFlashDurationMs;
                } else {
                    wasEmergency = false;
                }

                const uint32_t halfMs      = (hazardRateMs > 0) ? hazardRateMs : 400;
                const uint32_t fullCycleMs = halfMs * 2;
                const uint8_t  duty        = (hazardBrakeDutyPercent < 15) ? 15 : ((hazardBrakeDutyPercent > 85) ? 85 : hazardBrakeDutyPercent);
                const uint32_t onTimeMs    = (fullCycleMs * duty) / 100;

                uint32_t phaseElapsed = now - haz.phaseStartMs;
                if (phaseElapsed > halfMs) phaseElapsed = halfMs;
                const uint32_t cyclePos = haz.flashOn ? phaseElapsed : (halfMs + phaseElapsed);

                nextOut.outputLit = (cyclePos < onTimeMs);
            }
            // Mode B: Normal operation (Hazards OFF) -> Standard or Emergency flash-to-solid
            else {
                if (!wasBraking) {
                    wasBraking   = true;
                    brakeStartMs = now;
                }
                if (cmd.emergencyActive && !wasEmergency) {
                    wasEmergency = true;
                    emergStartMs = now;
                } else if (!cmd.emergencyActive) {
                    wasEmergency = false;
                }

                // Emergency Brake -> Flash at emergencyFlashRateMs for emergencyFlashDurationMs, then solid
                if (cmd.emergencyActive) {
                    const uint32_t elapsed = now - emergStartMs;
                    if (elapsed < emergencyFlashDurationMs && emergencyFlashRateMs > 0) {
                        nextOut.outputLit = ((elapsed / emergencyFlashRateMs) % 2) == 0;
                    } else {
                        nextOut.outputLit = true;
                    }
                }
                // Standard Brake -> Flash at brakeFlashRateMs for brakeFlashDurationMs, then solid
                else {
                    const uint32_t elapsed = now - brakeStartMs;
                    if (elapsed < brakeFlashDurationMs && brakeFlashRateMs > 0) {
                        nextOut.outputLit = ((elapsed / brakeFlashRateMs) % 2) == 0;
                    } else {
                        nextOut.outputLit = true;
                    }
                }
            }

            if (nextOut.requested != prevOut.requested || nextOut.outputLit != prevOut.outputLit) {
                prevOut = nextOut;
                writeMailbox(s_brakeOutMailbox, nextOut);
                applyCornerLights();
            }

            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    // ========================================================================
    // 6. Task 4: Horn Task (Controls OutHorn Relay Only)
    // ========================================================================

    /**
     * @brief Dedicated task controlling solely the OutHorn relay GPIO.
     */
    void runHornTask(void* arg) {
        bool prevHorn = false;
        while (true) {
            const bool hornOn = peekMailbox(s_hornCmdMailbox, false);
            if (hornOn != prevHorn) {
                prevHorn = hornOn;
                writePin(OutHorn, hornOn);
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    // ========================================================================
    // 7. Task 5: Ignition Task (Controls OutRunning Relay Only)
    // ========================================================================

    /**
     * @brief Dedicated task controlling solely the OutRunning running-light relay GPIO.
     */
    void runIgnitionTask(void* arg) {
        bool prevRunning = false;
        while (true) {
            const bool ignOn      = peekMailbox(s_ignitionCmdMailbox, false);
            const bool runningLit = (useRunningLights && ignOn);

            if (runningLit != prevRunning) {
                prevRunning = runningLit;
                writePin(OutRunning, runningLit);
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    void runAuxRelayTask(void* arg) {
        bool prevR7 = false;
        bool prevR8 = false;

        while (true) {
            const bool r7Req = peekMailbox(s_relay7CmdMailbox, false);
            const bool r8Req = peekMailbox(s_relay8CmdMailbox, false);

            const bool r7Lit = (!useIgnition || (inputs.getRawMask() & kMaskIgnition) != 0) && r7Req;
            const bool r8Lit = (!useIgnition || (inputs.getRawMask() & kMaskIgnition) != 0) && r8Req;

            if (r7Lit != prevR7) {
                prevR7 = r7Lit;
                writePin(OutRelay7, r7Lit);
            }
            if (r8Lit != prevR8) {
                prevR8 = r8Lit;
                writePin(OutRelay8, r8Lit);
            }

            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

} // namespace
// ============================================================================
// 8. Public OutputController Interface (Global Instance)
// ============================================================================
OutputController outputs;

esp_err_t OutputController::begin() const {
    // 1. Create GPIO arbitrator mutex, brake command mutex, and 1-item FreeRTOS mailboxes
    s_gpioMutex          = xSemaphoreCreateMutex();
    s_brakeCmdMutex      = xSemaphoreCreateMutex();
    s_blinkerCmdMailbox  = xQueueCreate(4, sizeof(BlinkerCommand));
    s_hazardCmdMailbox   = xQueueCreate(1, sizeof(bool));
    s_brakeCmdMailbox    = xQueueCreate(1, sizeof(BrakeCommand));
    s_hornCmdMailbox     = xQueueCreate(1, sizeof(bool));
    s_ignitionCmdMailbox = xQueueCreate(1, sizeof(bool));
    s_blinkerOutMailbox  = xQueueCreate(1, sizeof(BlinkerOutState));
    s_hazardOutMailbox   = xQueueCreate(1, sizeof(HazardOutState));
    s_brakeOutMailbox    = xQueueCreate(1, sizeof(BrakeOutState));
    s_calFlashMailbox    = xQueueCreate(1, sizeof(bool));
    s_relay7CmdMailbox   = xQueueCreate(1, sizeof(bool));
    s_relay8CmdMailbox   = xQueueCreate(1, sizeof(bool));

    if (!s_gpioMutex || !s_brakeCmdMutex || !s_blinkerCmdMailbox || !s_hazardCmdMailbox ||
        !s_brakeCmdMailbox || !s_hornCmdMailbox || !s_ignitionCmdMailbox ||
        !s_blinkerOutMailbox || !s_hazardOutMailbox || !s_brakeOutMailbox || !s_calFlashMailbox) {
        sysLog.error(TAG, "Failed to create output FreeRTOS mailboxes/mutexes");
        return ESP_ERR_NO_MEM;
    }

    writeMailbox(s_hazardCmdMailbox, false);
    writeMailbox(s_brakeCmdMailbox, BrakeCommand{});
    writeMailbox(s_hornCmdMailbox, false);
    writeMailbox(s_ignitionCmdMailbox, false);
    writeMailbox(s_blinkerOutMailbox, BlinkerOutState{});
    writeMailbox(s_hazardOutMailbox, HazardOutState{});
    writeMailbox(s_brakeOutMailbox, BrakeOutState{});
    writeMailbox(s_calFlashMailbox, false);
    writeMailbox(s_relay7CmdMailbox, false);
    writeMailbox(s_relay8CmdMailbox, false);

    // 2. Configure all 6 output GPIO pins and drive them to safe OFF immediately
    uint64_t pinBitMask = 0;
    for (size_t i = 0; i < NUM_OUTPUTS; ++i) {
        pinBitMask |= (1ULL << outputPins[i]->value);
    }

    gpio_config_t ioConf = {};
    ioConf.intr_type    = GPIO_INTR_DISABLE;
    ioConf.mode         = GPIO_MODE_INPUT_OUTPUT;
    ioConf.pin_bit_mask = pinBitMask;
    ioConf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    ioConf.pull_up_en   = GPIO_PULLUP_DISABLE;

    esp_err_t err = gpio_config(&ioConf);
    if (err != ESP_OK) {
        sysLog.error(TAG, "gpio_config failed: %d", err);
        return err;
    }

    for (size_t i = 0; i < NUM_OUTPUTS; ++i) {
        writePin(*outputPins[i], false);
    }

// 3. Spawn all 6 dedicated output tasks pinned to their configured cores
if (xTaskCreatePinnedToCore(&runBlinkerTask, "blinker_task", kBlinkerTaskStack, nullptr,
                            kBlinkerTaskPriority, &s_blinkerTaskHandle, kBlinkerTaskCore) != pdPASS ||
    xTaskCreatePinnedToCore(&runHazardTask, "hazard_task", kHazardTaskStack, nullptr,
                            kHazardTaskPriority, &s_hazardTaskHandle, kHazardTaskCore) != pdPASS ||
    xTaskCreatePinnedToCore(&runBrakeTask, "brake_task", kBrakeTaskStack, nullptr,
                            kBrakeTaskPriority, &s_brakeTaskHandle, kBrakeTaskCore) != pdPASS ||
    xTaskCreatePinnedToCore(&runHornTask, "horn_task", kHornTaskStack, nullptr,
                            kHornTaskPriority, &s_hornTaskHandle, kHornTaskCore) != pdPASS ||
    xTaskCreatePinnedToCore(&runIgnitionTask, "ignition_task", kIgnitionTaskStack, nullptr,
                            kIgnitionTaskPriority, &s_ignitionTaskHandle, kIgnitionTaskCore) != pdPASS ||
    xTaskCreatePinnedToCore(&runAuxRelayTask, "aux_relay_task", kAuxRelayTaskStack, nullptr,
                            kAuxRelayTaskPriority, &s_auxRelayTaskHandle, kAuxRelayTaskCore) != pdPASS) {
    sysLog.error(TAG, "Failed to create one or more output tasks");
    return ESP_ERR_NO_MEM;
}

    sysLog.info(TAG, "Initialized 5 output tasks (%u channels)", NUM_OUTPUTS);
    return ESP_OK;
}

void enqueueBlinkerCmd(BlinkerCmdType type, uint32_t durationMs = 0) {
    if (s_blinkerCmdMailbox != nullptr) {
        const BlinkerCommand cmd{type, durationMs, 0};
        xQueueSend(s_blinkerCmdMailbox, &cmd, 0);
    }
}

void OutputController::setLeftSignal() const noexcept {
    enqueueBlinkerCmd(BLINK_CMD_LEFT);
}

void OutputController::setRightSignal() const noexcept {
    enqueueBlinkerCmd(BLINK_CMD_RIGHT);
}

void OutputController::handleLeftRelease(uint32_t durationMs) const noexcept {
    enqueueBlinkerCmd(BLINK_CMD_LEFT_RELEASE, durationMs);
}

void OutputController::handleRightRelease(uint32_t durationMs) const noexcept {
    enqueueBlinkerCmd(BLINK_CMD_RIGHT_RELEASE, durationMs);
}

void OutputController::setBlinkersOff() const noexcept {
    if (s_blinkerCmdMailbox != nullptr) {
        xQueueReset(s_blinkerCmdMailbox);
        enqueueBlinkerCmd(BLINK_CMD_OFF);
    }
}

void OutputController::setHazardsOn() const noexcept {
    writeMailbox(s_hazardCmdMailbox, true);
}

void OutputController::setHazardsOff() const noexcept {
    writeMailbox(s_hazardCmdMailbox, false);
}

void OutputController::setBrakeActive(bool active) const noexcept {
    if (s_brakeCmdMutex != nullptr && xSemaphoreTake(s_brakeCmdMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        BrakeCommand cmd   = peekMailbox(s_brakeCmdMailbox, BrakeCommand{});
        cmd.standardActive = active;
        if (!active) {
            cmd.emergencyActive = false;
        }
        writeMailbox(s_brakeCmdMailbox, cmd);
        xSemaphoreGive(s_brakeCmdMutex);
    }
}

void OutputController::setEmergencyBrake(bool active) const noexcept {
    if (s_brakeCmdMutex != nullptr && xSemaphoreTake(s_brakeCmdMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        BrakeCommand cmd    = peekMailbox(s_brakeCmdMailbox, BrakeCommand{});
        cmd.emergencyActive = active;
        if (active) {
            cmd.standardActive = true;
        }
        writeMailbox(s_brakeCmdMailbox, cmd);
        xSemaphoreGive(s_brakeCmdMutex);
    }
}

void OutputController::setHorn(bool active) const noexcept {
    writeMailbox(s_hornCmdMailbox, active);
}

void OutputController::setIgnition(bool ignitionOn) const noexcept {
    writeMailbox(s_ignitionCmdMailbox, ignitionOn);
}

void OutputController::setRelay7(bool active) const noexcept {
    writeMailbox(s_relay7CmdMailbox, active);
}

void OutputController::setRelay8(bool active) const noexcept {
    writeMailbox(s_relay8CmdMailbox, active);
}

void OutputController::triggerCalibrationFlash() const noexcept {
    writeMailbox(s_calFlashMailbox, true);
    const uint32_t totalMs = kCalFlashPeriodMs * kCalFlashCount * 2;
    for (uint32_t elapsed = 0; elapsed < totalMs; elapsed += 10) {
        applyCornerLights();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    writeMailbox(s_calFlashMailbox, false);
    applyCornerLights();
}
void OutputController::allOff() const noexcept {
    // 1. Clear all incoming command mailboxes
    setBlinkersOff();
    setHazardsOff();
    setBrakeActive(false);
    setHorn(false);
    setIgnition(false);
    setRelay7(false);
    setRelay8(false);

    // 2. Immediately zero resolved output state mailboxes so applyCornerLights()
    //    never re-energizes a lamp before the worker tasks wake up
    writeMailbox(s_blinkerOutMailbox, BlinkerOutState{false, false, false});
    writeMailbox(s_hazardOutMailbox, HazardOutState{false, false, 0});
    writeMailbox(s_brakeOutMailbox, BrakeOutState{false, false});
    writeMailbox(s_calFlashMailbox, false);

    // 3. Drive all 6 physical GPIO outputs to safe OFF immediately
    if (s_gpioMutex != nullptr && xSemaphoreTake(s_gpioMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        for (size_t i = 0; i < NUM_OUTPUTS; ++i) {
            writePin(*outputPins[i], false);
        }
        xSemaphoreGive(s_gpioMutex);
    } else {
        for (size_t i = 0; i < NUM_OUTPUTS; ++i) {
            writePin(*outputPins[i], false);
        }
    }
}

OutputDiagState OutputController::getDiagState() const noexcept {
    const int activeLevel      = kActiveHighOutputs ? 1 : 0;
    const BrakeOutState  brake = peekMailbox(s_brakeOutMailbox, BrakeOutState{});
    const HazardOutState haz   = peekMailbox(s_hazardOutMailbox, HazardOutState{});

    OutputDiagState st;
    st.frontLeft      = (gpio_get_level(static_cast<gpio_num_t>(OutFrontLeft.value)) == activeLevel);
    st.frontRight     = (gpio_get_level(static_cast<gpio_num_t>(OutFrontRight.value)) == activeLevel);
    st.rearLeft       = (gpio_get_level(static_cast<gpio_num_t>(OutRearLeft.value)) == activeLevel);
    st.rearRight      = (gpio_get_level(static_cast<gpio_num_t>(OutRearRight.value)) == activeLevel);
    st.running        = (gpio_get_level(static_cast<gpio_num_t>(OutRunning.value)) == activeLevel);
    st.horn           = (gpio_get_level(static_cast<gpio_num_t>(OutHorn.value)) == activeLevel);
    st.relay7         = (gpio_get_level(static_cast<gpio_num_t>(OutRelay7.value)) == activeLevel);
    st.relay8         = (gpio_get_level(static_cast<gpio_num_t>(OutRelay8.value)) == activeLevel);
    st.brakeRequested = brake.requested;
    st.hazardActive   = haz.active;
    return st;
}

OutputStackStats OutputController::stackWordsRemaining() const noexcept {
    OutputStackStats st;
    st.blinkerWords  = (s_blinkerTaskHandle != nullptr)  ? uxTaskGetStackHighWaterMark(s_blinkerTaskHandle)  : 0;
    st.hazardWords   = (s_hazardTaskHandle != nullptr)   ? uxTaskGetStackHighWaterMark(s_hazardTaskHandle)   : 0;
    st.brakeWords    = (s_brakeTaskHandle != nullptr)    ? uxTaskGetStackHighWaterMark(s_brakeTaskHandle)    : 0;
    st.hornWords     = (s_hornTaskHandle != nullptr)     ? uxTaskGetStackHighWaterMark(s_hornTaskHandle)     : 0;
    st.ignitionWords = (s_ignitionTaskHandle != nullptr) ? uxTaskGetStackHighWaterMark(s_ignitionTaskHandle) : 0;
    st.auxRelayWords = (s_auxRelayTaskHandle != nullptr) ? uxTaskGetStackHighWaterMark(s_auxRelayTaskHandle) : 0;
    return st;
}
