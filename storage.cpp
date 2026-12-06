#include "storage.hpp"
#include "logging.hpp"
#include <Preferences.h>
#include "freertos/semphr.h"

namespace {
    constexpr const char* TAG           = "STORAGE";
    constexpr const char* NVS_NAMESPACE = "VLC_Cfg";
    constexpr const char* INIT_FLAG_KEY = "cfg_init";

    SemaphoreHandle_t s_nvsMutex  = nullptr;
    portMUX_TYPE      s_mutexInit = portMUX_INITIALIZER_UNLOCKED;

    struct FactorySnapshot {
        bool            captured = false;
        FactoryDefaults data;
    };

    FactorySnapshot s_defaults;

    void captureFactoryDefaultsOnce() {
        if (s_defaults.captured) return;

        s_defaults.data.useIgnition              = useIgnition;
        s_defaults.data.useRunningLights         = useRunningLights;
        s_defaults.data.useBrakelights           = useBrakelights;
        s_defaults.data.useMPU                   = useMPU;
        s_defaults.data.useMPUBrake              = useMPUBrake;
        s_defaults.data.useMPUTurnSignal         = useMPUTurnSignal;
        s_defaults.data.useLightSleep            = useLightSleep;
        s_defaults.data.useLogging               = useLogging;
        s_defaults.data.useExtUart               = useExtUart;

        s_defaults.data.logLevel                 = logLevel;
        s_defaults.data.logTarget                = logTarget;

        s_defaults.data.apSsid                   = AP_SSID;
        s_defaults.data.apPass                   = AP_PASS;
        s_defaults.data.autoLaunchWebOnIgn       = autoLaunchWebOnIgn;
        s_defaults.data.portalTimeoutMs          = portalTimeoutMs;

        s_defaults.data.hazardOffStyle           = hazardOffStyle;
        s_defaults.data.debounceDelayMs          = debounceDelayMs;
        s_defaults.data.comboWindowMs            = comboWindowMs;
        s_defaults.data.calIgnWindowMs           = calIgnWindowMs;
        s_defaults.data.sleepDelayMs             = sleepDelayMs;

        s_defaults.data.blinkerRateMs            = blinkerRateMs;
        s_defaults.data.hazardRateMs             = hazardRateMs;
        s_defaults.data.blinkerShortPressMaxMs   = blinkerShortPressMaxMs;
        s_defaults.data.blinkerMedPressMaxMs     = blinkerMedPressMaxMs;
        s_defaults.data.blinkerShortDurationMs   = blinkerShortDurationMs;
        s_defaults.data.blinkerMedDurationMs     = blinkerMedDurationMs;

        s_defaults.data.brakeFlashRateMs         = brakeFlashRateMs;
        s_defaults.data.brakeFlashDurationMs     = brakeFlashDurationMs;
        s_defaults.data.emergencyFlashRateMs     = emergencyFlashRateMs;
        s_defaults.data.emergencyFlashDurationMs = emergencyFlashDurationMs;
        s_defaults.data.hazardBrakeDutyPercent   = hazardBrakeDutyPercent;

        s_defaults.data.vehicleYDirection        = vehicleYDirection;
        s_defaults.data.mpuCalSamples            = mpuCalSamples;
        s_defaults.data.mpuBrakeOnThreshold      = mpuBrakeOnThreshold;
        s_defaults.data.mpuBrakeOffThreshold     = mpuBrakeOffThreshold;
        s_defaults.data.mpuEmergencyThreshold    = mpuEmergencyThreshold;
        s_defaults.data.mpuBrakeConfirmMs        = mpuBrakeConfirmMs;
        s_defaults.data.mpuEmergencyConfirmMs    = mpuEmergencyConfirmMs;
        s_defaults.data.mpuBrakeReleaseMs        = mpuBrakeReleaseMs;
        s_defaults.data.mpuYawCancelDeg          = mpuYawCancelDeg;
        s_defaults.data.mpuTurnResetMs           = mpuTurnResetMs;

        s_defaults.captured = true;
    }

} // namespace

// ============================================================================
// Public ConfigStorage Interface (Global Instance)
// ============================================================================
ConfigStorage storage;

bool ConfigStorage::lockNvs(TickType_t ticksToWait) const noexcept {
    if (s_nvsMutex == nullptr) {
        SemaphoreHandle_t created = xSemaphoreCreateMutex();
        portENTER_CRITICAL(&s_mutexInit);
        if (s_nvsMutex == nullptr) {
            s_nvsMutex = created;
            created = nullptr;
        }
        portEXIT_CRITICAL(&s_mutexInit);
        if (created != nullptr) {
            vSemaphoreDelete(created);
        }
    }
    if (s_nvsMutex == nullptr) return false;
    return xSemaphoreTake(s_nvsMutex, ticksToWait) == pdTRUE;
}

void ConfigStorage::unlockNvs() const noexcept {
    if (s_nvsMutex != nullptr) {
        xSemaphoreGive(s_nvsMutex);
    }
}

FactoryDefaults ConfigStorage::getDefaults() const {
    captureFactoryDefaultsOnce();
    return s_defaults.data;
}

esp_err_t ConfigStorage::begin() const {
    captureFactoryDefaultsOnce();

    if (!lockNvs()) {
        sysLog.error(TAG, "Failed to acquire NVS mutex in begin()");
        return ESP_ERR_TIMEOUT;
    }

    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false)) {
        unlockNvs();
        sysLog.error(TAG, "Failed to open NVS namespace '%s'", NVS_NAMESPACE);
        return ESP_FAIL;
    }

    const bool isInitialized = prefs.getBool(INIT_FLAG_KEY, false);
    prefs.end();
    unlockNvs();

    if (!isInitialized) {
        sysLog.info(TAG, "First boot detected. Writing factory defaults to NVS...");
        save();
    } else {
        load();
    }
    return ESP_OK;
}

void ConfigStorage::save() const {
    if (!lockNvs()) {
        sysLog.error(TAG, "Failed to acquire NVS mutex in save()");
        return;
    }

    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false)) {
        unlockNvs();
        sysLog.error(TAG, "Failed to open NVS namespace for writing");
        return;
    }

    prefs.putBool("useIgn",     useIgnition);
    prefs.putBool("useRun",     useRunningLights);
    prefs.putBool("useBrk",     useBrakelights);
    prefs.putBool("useMpu",     useMPU);
    prefs.putBool("useMpuBrk",  useMPUBrake);
    prefs.putBool("useMpuTurn", useMPUTurnSignal);
    prefs.putBool("useSlp",     useLightSleep);
    prefs.putBool("useLog",     useLogging);
    prefs.putBool("useUart",    useExtUart);

    prefs.putUChar("logLvl",    static_cast<uint8_t>(logLevel));
    prefs.putUChar("logTgt",    static_cast<uint8_t>(logTarget));

    prefs.putString("apSsid",   AP_SSID);
    prefs.putString("apPass",   AP_PASS);
    prefs.putBool("webIgn",     autoLaunchWebOnIgn);
    prefs.putULong("webTmo",    portalTimeoutMs);

    prefs.putUChar("hazStyle",  static_cast<uint8_t>(hazardOffStyle));
    prefs.putULong("debMs",     debounceDelayMs);
    prefs.putULong("comboMs",   comboWindowMs);
    prefs.putULong("calIgnMs",  calIgnWindowMs);
    prefs.putULong("slpDlyMs",  sleepDelayMs);

    prefs.putULong("blkRate",   blinkerRateMs);
    prefs.putULong("hazRate",   hazardRateMs);
    prefs.putULong("blkShPrs",  blinkerShortPressMaxMs);
    prefs.putULong("blkMdPrs",  blinkerMedPressMaxMs);
    prefs.putULong("blkShDur",  blinkerShortDurationMs);
    prefs.putULong("blkMdDur",  blinkerMedDurationMs);

    prefs.putULong("brkFlRt",   brakeFlashRateMs);
    prefs.putULong("brkFlDur",  brakeFlashDurationMs);
    prefs.putULong("emgFlRt",   emergencyFlashRateMs);
    prefs.putULong("emgFlDur",  emergencyFlashDurationMs);
    prefs.putUChar("hazDuty",   hazardBrakeDutyPercent);

    prefs.putFloat("vehYDir",   vehicleYDirection);
    prefs.putUShort("calSamp",  mpuCalSamples);
    prefs.putFloat("brkOnTh",   mpuBrakeOnThreshold);
    prefs.putFloat("brkOffTh",  mpuBrakeOffThreshold);
    prefs.putFloat("emgTh",     mpuEmergencyThreshold);
    prefs.putULong("brkCnfMs",  mpuBrakeConfirmMs);
    prefs.putULong("emgCnfMs",  mpuEmergencyConfirmMs);
    prefs.putULong("brkRelMs",  mpuBrakeReleaseMs);
    prefs.putFloat("yawDeg",    mpuYawCancelDeg);
    prefs.putULong("trnRstMs",  mpuTurnResetMs);

    prefs.putBool(INIT_FLAG_KEY, true);
    prefs.end();
    unlockNvs();
    sysLog.info(TAG, "Configuration saved to NVS Flash");
}
void ConfigStorage::load() const {
    if (!lockNvs()) {
        sysLog.error(TAG, "Failed to acquire NVS mutex in load()");
        return;
    }

    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, true)) {
        unlockNvs();
        sysLog.error(TAG, "Failed to open NVS namespace for reading");
        return;
    }

    useIgnition              = prefs.getBool("useIgn",     useIgnition);
    useRunningLights         = prefs.getBool("useRun",     useRunningLights);
    useBrakelights           = prefs.getBool("useBrk",     useBrakelights);
    useMPU                   = prefs.getBool("useMpu",     useMPU);
    useMPUBrake              = prefs.getBool("useMpuBrk",  useMPUBrake);
    useMPUTurnSignal         = prefs.getBool("useMpuTurn", useMPUTurnSignal);
    useLightSleep            = prefs.getBool("useSlp",     useLightSleep);
    useLogging               = prefs.getBool("useLog",     useLogging);
    useExtUart               = prefs.getBool("useUart",    useExtUart);

    const uint8_t lvl        = prefs.getUChar("logLvl",    static_cast<uint8_t>(logLevel));
    if (lvl <= LOG_LEVEL_DEBUG) logLevel = static_cast<LogLevel>(lvl);
    const uint8_t tgt        = prefs.getUChar("logTgt",    static_cast<uint8_t>(logTarget));
    if (tgt <= LOG_TO_BOTH)     logTarget = static_cast<LogTarget>(tgt);

    AP_SSID                  = prefs.getString("apSsid",   AP_SSID);
    AP_PASS                  = prefs.getString("apPass",   AP_PASS);
    autoLaunchWebOnIgn       = prefs.getBool("webIgn",     autoLaunchWebOnIgn);
    portalTimeoutMs          = prefs.getULong("webTmo",    portalTimeoutMs);

    const uint8_t style      = prefs.getUChar("hazStyle",  static_cast<uint8_t>(hazardOffStyle));
    if (style >= 1 && style <= 3) {
        hazardOffStyle = static_cast<HazardOffStyle>(style);
    }

    debounceDelayMs          = prefs.getULong("debMs",     debounceDelayMs);
    comboWindowMs            = prefs.getULong("comboMs",   comboWindowMs);
    calIgnWindowMs           = prefs.getULong("calIgnMs",  calIgnWindowMs);
    sleepDelayMs             = prefs.getULong("slpDlyMs",  sleepDelayMs);

    blinkerRateMs            = prefs.getULong("blkRate",   blinkerRateMs);
    hazardRateMs             = prefs.getULong("hazRate",   hazardRateMs);
    blinkerShortPressMaxMs   = prefs.getULong("blkShPrs",  blinkerShortPressMaxMs);
    blinkerMedPressMaxMs     = prefs.getULong("blkMdPrs",  blinkerMedPressMaxMs);
    blinkerShortDurationMs   = prefs.getULong("blkShDur",  blinkerShortDurationMs);
    blinkerMedDurationMs     = prefs.getULong("blkMdDur",  blinkerMedDurationMs);

    brakeFlashRateMs         = prefs.getULong("brkFlRt",   brakeFlashRateMs);
    brakeFlashDurationMs     = prefs.getULong("brkFlDur",  brakeFlashDurationMs);
    emergencyFlashRateMs     = prefs.getULong("emgFlRt",   emergencyFlashRateMs);
    emergencyFlashDurationMs = prefs.getULong("emgFlDur",  emergencyFlashDurationMs);
    const uint8_t duty       = prefs.getUChar("hazDuty",   hazardBrakeDutyPercent);
    hazardBrakeDutyPercent   = (duty < 15) ? 15 : ((duty > 85) ? 85 : duty);

    vehicleYDirection        = prefs.getFloat("vehYDir",   vehicleYDirection);
    mpuCalSamples            = prefs.getUShort("calSamp",  mpuCalSamples);
    mpuBrakeOnThreshold      = prefs.getFloat("brkOnTh",   mpuBrakeOnThreshold);
    mpuBrakeOffThreshold     = prefs.getFloat("brkOffTh",  mpuBrakeOffThreshold);
    mpuEmergencyThreshold    = prefs.getFloat("emgTh",     mpuEmergencyThreshold);
    mpuBrakeConfirmMs        = prefs.getULong("brkCnfMs",  mpuBrakeConfirmMs);
    mpuEmergencyConfirmMs    = prefs.getULong("emgCnfMs",  mpuEmergencyConfirmMs);
    mpuBrakeReleaseMs        = prefs.getULong("brkRelMs",  mpuBrakeReleaseMs);
    mpuYawCancelDeg          = prefs.getFloat("yawDeg",    mpuYawCancelDeg);
    mpuTurnResetMs           = prefs.getULong("trnRstMs",  mpuTurnResetMs);

    prefs.end();
    unlockNvs();
    sysLog.info(TAG, "Configuration loaded from NVS Flash");
}

void ConfigStorage::resetDefaults() const {
    captureFactoryDefaultsOnce();
    if (!s_defaults.captured) {
        sysLog.error(TAG, "Cannot reset defaults: factory snapshot unavailable");
        return;
    }

    useIgnition              = s_defaults.data.useIgnition;
    useRunningLights         = s_defaults.data.useRunningLights;
    useBrakelights           = s_defaults.data.useBrakelights;
    useMPU                   = s_defaults.data.useMPU;
    useMPUBrake              = s_defaults.data.useMPUBrake;
    useMPUTurnSignal         = s_defaults.data.useMPUTurnSignal;
    useLightSleep            = s_defaults.data.useLightSleep;
    useLogging               = s_defaults.data.useLogging;
    useExtUart               = s_defaults.data.useExtUart;

    logLevel                 = s_defaults.data.logLevel;
    logTarget                = s_defaults.data.logTarget;

    AP_SSID                  = s_defaults.data.apSsid;
    AP_PASS                  = s_defaults.data.apPass;
    autoLaunchWebOnIgn       = s_defaults.data.autoLaunchWebOnIgn;
    portalTimeoutMs          = s_defaults.data.portalTimeoutMs;

    hazardOffStyle           = s_defaults.data.hazardOffStyle;
    debounceDelayMs          = s_defaults.data.debounceDelayMs;
    comboWindowMs            = s_defaults.data.comboWindowMs;
    calIgnWindowMs           = s_defaults.data.calIgnWindowMs;
    sleepDelayMs             = s_defaults.data.sleepDelayMs;

    blinkerRateMs            = s_defaults.data.blinkerRateMs;
    hazardRateMs             = s_defaults.data.hazardRateMs;
    blinkerShortPressMaxMs   = s_defaults.data.blinkerShortPressMaxMs;
    blinkerMedPressMaxMs     = s_defaults.data.blinkerMedPressMaxMs;
    blinkerShortDurationMs   = s_defaults.data.blinkerShortDurationMs;
    blinkerMedDurationMs     = s_defaults.data.blinkerMedDurationMs;

    brakeFlashRateMs         = s_defaults.data.brakeFlashRateMs;
    brakeFlashDurationMs     = s_defaults.data.brakeFlashDurationMs;
    emergencyFlashRateMs     = s_defaults.data.emergencyFlashRateMs;
    emergencyFlashDurationMs = s_defaults.data.emergencyFlashDurationMs;
    hazardBrakeDutyPercent   = s_defaults.data.hazardBrakeDutyPercent;

    vehicleYDirection        = s_defaults.data.vehicleYDirection;
    mpuCalSamples            = s_defaults.data.mpuCalSamples;
    mpuBrakeOnThreshold      = s_defaults.data.mpuBrakeOnThreshold;
    mpuBrakeOffThreshold     = s_defaults.data.mpuBrakeOffThreshold;
    mpuEmergencyThreshold    = s_defaults.data.mpuEmergencyThreshold;
    mpuBrakeConfirmMs        = s_defaults.data.mpuBrakeConfirmMs;
    mpuEmergencyConfirmMs    = s_defaults.data.mpuEmergencyConfirmMs;
    mpuBrakeReleaseMs        = s_defaults.data.mpuBrakeReleaseMs;
    mpuYawCancelDeg          = s_defaults.data.mpuYawCancelDeg;
    mpuTurnResetMs           = s_defaults.data.mpuTurnResetMs;

    sysLog.warn(TAG, "Restored factory defaults to RAM; saving to NVS...");
    save();
}
