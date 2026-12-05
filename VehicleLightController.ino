#include "config.hpp"
#include "storage.hpp"
#include "logging.hpp"
#include "inputs.hpp"
#include "outputs.hpp"
#include "mpu_sensor.hpp"
#include "dispatcher.hpp"
#include "web_portal.hpp"
#include "supervisor.hpp"
#include "uart.hpp"

namespace {
    constexpr const char* TAG = "BOOT";
} // namespace

/**
 * @brief Loads NVS configuration, then initializes all system tasks
 *        (Logger, Outputs, Inputs, MPU6050, Event Dispatcher).
 */
void setup() {
  // 1. Load saved settings from NVS flash (or store factory defaults on first boot)
  storage.begin();

  // 2. Initialize asynchronous Serial and/or 30-entry RAM log buffer
  sysLog.begin();
  sysLog.info(TAG, "Starting %s (%s)...", kProgramName, kFirmwareVersion);

  // 3. Configure output GPIOs to safe OFF and start all 5 output tasks
  if (outputs.begin() != ESP_OK) {
      sysLog.error(TAG, "Fatal: Failed to initialize outputs!");
      while (true) {
          vTaskDelay(pdMS_TO_TICKS(1000));
      }
  }

  // 4. Configure input GPIOs, attach IRAM interrupts, and start the input task
  if (inputs.begin() != ESP_OK) {
      sysLog.error(TAG, "Fatal: Failed to initialize inputs!");
      while (true) {
          vTaskDelay(pdMS_TO_TICKS(1000));
      }
  }

  // 5. Initialize MPU6050 I2C sensor, load NVS calibration, and start telemetry task
  mpuSensor.begin();

  // 6. Launch dedicated event dispatcher task
  if (events.begin() != ESP_OK) {
      sysLog.error(TAG, "Fatal: Failed to initialize event dispatcher!");
      while (true) {
          vTaskDelay(pdMS_TO_TICKS(1000));
      }
  }

  // 7. Launch power profile & ESP32 Light-Sleep supervisor task
  if (supervisor.begin() != ESP_OK) {
    sysLog.error(TAG, "Fatal: Failed to initialize power supervisor!");
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
  }

  // 8. Initialize external ESP32-to-ESP32 UART2 (Serial2) link
  if (extUart.begin() != ESP_OK) {
      sysLog.error(TAG, "Fatal: Failed to initialize Serial2!");
      while (true) {
          vTaskDelay(pdMS_TO_TICKS(1000));
      }
  }

  // 9. Running Lights require useIgnition == true AND physical Ignition ON;
  //    auto-launch Web Portal at boot when standalone (!useIgnition) or Ignition ON
  const uint8_t bootMask = inputs.getRawMask();
  const bool ignPinOn    = (bootMask & kMaskIgnition) != 0;
  const bool brakePinOn  = (bootMask & kMaskBrake) != 0;
  outputs.setIgnition(useIgnition && ignPinOn);
  extUart.sendCommand(ignPinOn ? CMD_IGNITION_ON : CMD_IGNITION_OFF);
  extUart.sendCommand(((!useIgnition || ignPinOn) && brakePinOn) ? CMD_BRAKE_ON : CMD_BRAKE_OFF);

  if (autoLaunchWebOnIgn && (!useIgnition || ignPinOn)) {
      webPortal.start();
  }
}

/**
 * @brief Unused: deletes Arduino's default loopTask immediately to reclaim its
 *        8 KB stack RAM now that events.begin() runs all dispatch logic.
 */
void loop() {
    vTaskDelete(nullptr);
}
