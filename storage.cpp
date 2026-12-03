#include "storage.hpp"
#include "config.hpp"
#include "logging.hpp"
#include "inputs.hpp"
#include "outputs.hpp"
#include "mpu_sensor.hpp"
#include <Preferences.h>

namespace {
    constexpr const char* TAG             = "STORAGE";
    constexpr const char* NVS_NAMESPACE   = "VLC_Cfg";
    constexpr uint32_t    kMinPortalMs    = 180000; // Minimum allowed portal timeout (180 sec)
    constexpr uint32_t    kMinSleepDlyMs  = 500;    // Minimum allowed Light Sleep idle delay (0.5 sec)

    struct FactoryDefaults {
        bool           captured = false;
        HazardOffStyle hazardOffStyle;
        bool           useIgnition;
        uint32_t       comboWindowMs;
        uint32_t       configIgnWindowMs;
        bool           useLogging;
        LogLevel       logLevel;
        LogTarget      logTarget;
        bool           useMPU;
        bool           useMPUBrake;
        bool           useMPUTurnSignal;
        float          vehicleYDirection;
        uint16_t       mpuCalSamples;
        float          mpuBrakeOnThreshold;
        float          mpuBrakeOffThreshold;
        float          mpuEmergencyThreshold;
        uint32_t       mpuBrakeConfirmMs;
        uint32_t       mpuEmergencyConfirmMs;
        uint32_t       mpuBrakeReleaseMs;
        float          mpuYawCancelDeg;
        uint32_t       mpuTurnResetMs;
        uint32_t       blinkerRateMs;
        uint32_t       hazardRateMs;
        uint32_t       blinkerShortPressMaxMs;
        uint32_t       blinkerMedPressMaxMs;
        uint32_t       blinkerShortDurationMs;
        uint32_t       blinkerMedDurationMs;
        uint32_t       brakeFlashRateMs;
        uint32_t       brakeFlashDurationMs;
        uint32_t       emergencyFlashRateMs;
        uint32_t       emergencyFlashDurationMs;
        uint8_t        hazardBrakeDutyPercent;
        bool           useRunningLights;
        bool           useBrakelights;
        String         apSsid;
        String         apPass;
        bool           autoLaunchWebOnIgn;
        uint32_t       portalTimeoutMs;
        bool           useLightSleep;
        uint32_t       sleepDelayMs;
    };

    FactoryDefaults s_defaults;

    void captureFactoryDefaultsOnce() {
        if (s_defaults.captured) return;
        s_defaults.captured                 = true;
        s_defaults.hazardOffStyle           = hazardOffStyle;
        s_defaults.useIgnition              = useIgnition;
        s_defaults.comboWindowMs            = comboWindowMs;
        s_defaults.configIgnWindowMs        = configIgnWindowMs;
        s_defaults.useLogging               = useLogging;
        s_defaults.logLevel                 = logLevel;
        s_defaults.logTarget                = logTarget;
        s_defaults.useMPU                   = useMPU;
        s_defaults.useMPUBrake              = useMPUBrake;
        s_defaults.useMPUTurnSignal         = useMPUTurnSignal;
        s_defaults.vehicleYDirection        = vehicleYDirection;
        s_defaults.mpuCalSamples            = mpuCalSamples;
        s_defaults.mpuBrakeOnThreshold      = mpuBrakeOnThreshold;
        s_defaults.mpuBrakeOffThreshold     = mpuBrakeOffThreshold;
        s_defaults.mpuEmergencyThreshold    = mpuEmergencyThreshold;
        s_defaults.mpuBrakeConfirmMs        = mpuBrakeConfirmMs;
        s_defaults.mpuEmergencyConfirmMs    = mpuEmergencyConfirmMs;
        s_defaults.mpuBrakeReleaseMs        = mpuBrakeReleaseMs;
        s_defaults.mpuYawCancelDeg          = mpuYawCancelDeg;
        s_defaults.mpuTurnResetMs           = mpuTurnResetMs;
        s_defaults.blinkerRateMs            = blinkerRateMs;
        s_defaults.hazardRateMs             = hazardRateMs;
        s_defaults.blinkerShortPressMaxMs   = blinkerShortPressMaxMs;
        s_defaults.blinkerMedPressMaxMs     = blinkerMedPressMaxMs;
        s_defaults.blinkerShortDurationMs   = blinkerShortDurationMs;
        s_defaults.blinkerMedDurationMs     = blinkerMedDurationMs;
        s_defaults.brakeFlashRateMs         = brakeFlashRateMs;
        s_defaults.brakeFlashDurationMs     = brakeFlashDurationMs;
        s_defaults.emergencyFlashRateMs     = emergencyFlashRateMs;
        s_defaults.emergencyFlashDurationMs = emergencyFlashDurationMs;
        s_defaults.hazardBrakeDutyPercent   = hazardBrakeDutyPercent;
        s_defaults.useRunningLights         = useRunningLights;
        s_defaults.useBrakelights           = useBrakelights;
        s_defaults.apSsid                   = AP_SSID;
        s_defaults.apPass                   = AP_PASS;
        s_defaults.autoLaunchWebOnIgn       = autoLaunchWebOnIgn;
        s_defaults.portalTimeoutMs          = portalTimeoutMs;
        s_defaults.useLightSleep            = useLightSleep;
        s_defaults.sleepDelayMs             = sleepDelayMs;
    }

    void enforceBounds() {
        if (portalTimeoutMs < kMinPortalMs) {
            portalTimeoutMs = kMinPortalMs;
        }
        if (sleepDelayMs < kMinSleepDlyMs) {
            sleepDelayMs = kMinSleepDlyMs;
        }
        if (mpuCalSamples < kMpuMinCalSamples) {
            mpuCalSamples = kMpuMinCalSamples;
        } else if (mpuCalSamples > kMpuMaxCalSamples) {
            mpuCalSamples = kMpuMaxCalSamples;
        }
        if (hazardBrakeDutyPercent > 100) {
            hazardBrakeDutyPercent = 100;
        }
        if (AP_SSID.length() == 0) {
            AP_SSID = "Vehicle_Light_Config";
        }
        if (AP_PASS.length() < 8) {
            AP_PASS = "12345678";
        }
    }

} // namespace
ConfigStorage storage;

void ConfigStorage::begin() const {
    captureFactoryDefaultsOnce();
    enforceBounds();

    Preferences prefs;
    prefs.begin(NVS_NAMESPACE, false);
    const bool initialized = prefs.getBool("init", false);

    if (!initialized) {
        prefs.end();
        save();
        sysLog.info(TAG, "First boot: saved factory defaults to NVS");
        return;
    }

    hazardOffStyle           = static_cast<HazardOffStyle>(prefs.getUChar("hazStyle", static_cast<uint8_t>(hazardOffStyle)));
    useIgnition              = prefs.getBool("useIgn", useIgnition);
    comboWindowMs            = prefs.getULong("comboMs", comboWindowMs);
    configIgnWindowMs        = prefs.getULong("cfgIgnMs", configIgnWindowMs);
    useLogging               = prefs.getBool("useLog", useLogging);
    logLevel                 = static_cast<LogLevel>(prefs.getUChar("logLvl", static_cast<uint8_t>(logLevel)));
    logTarget                = static_cast<LogTarget>(prefs.getUChar("logTgt", static_cast<uint8_t>(logTarget)));
    useMPU                   = prefs.getBool("useMpu", useMPU);
    useMPUBrake              = prefs.getBool("mpuBrk", useMPUBrake);
    useMPUTurnSignal         = prefs.getBool("mpuTrn", useMPUTurnSignal);
    vehicleYDirection        = prefs.getFloat("vehYDir", vehicleYDirection);
    mpuCalSamples            = prefs.getUShort("calSamp", mpuCalSamples);
    mpuBrakeOnThreshold      = prefs.getFloat("brkOnTh", mpuBrakeOnThreshold);
    mpuBrakeOffThreshold     = prefs.getFloat("brkOffTh", mpuBrakeOffThreshold);
    mpuEmergencyThreshold    = prefs.getFloat("emgTh", mpuEmergencyThreshold);
    mpuBrakeConfirmMs        = prefs.getULong("brkCnfMs", mpuBrakeConfirmMs);
    mpuEmergencyConfirmMs    = prefs.getULong("emgCnfMs", mpuEmergencyConfirmMs);
    mpuBrakeReleaseMs        = prefs.getULong("brkRelMs", mpuBrakeReleaseMs);
    mpuYawCancelDeg          = prefs.getFloat("yawDeg", mpuYawCancelDeg);
    mpuTurnResetMs           = prefs.getULong("trnRstMs", mpuTurnResetMs);
    blinkerRateMs            = prefs.getULong("blkRate", blinkerRateMs);
    hazardRateMs             = prefs.getULong("hazRate", hazardRateMs);
    blinkerShortPressMaxMs   = prefs.getULong("blkShPrs", blinkerShortPressMaxMs);
    blinkerMedPressMaxMs     = prefs.getULong("blkMdPrs", blinkerMedPressMaxMs);
    blinkerShortDurationMs   = prefs.getULong("blkShDur", blinkerShortDurationMs);
    blinkerMedDurationMs     = prefs.getULong("blkMdDur", blinkerMedDurationMs);
    brakeFlashRateMs         = prefs.getULong("brkFlRt", brakeFlashRateMs);
    brakeFlashDurationMs     = prefs.getULong("brkFlDur", brakeFlashDurationMs);
    emergencyFlashRateMs     = prefs.getULong("emgFlRt", emergencyFlashRateMs);
    emergencyFlashDurationMs = prefs.getULong("emgFlDur", emergencyFlashDurationMs);
    hazardBrakeDutyPercent   = prefs.getUChar("hazDuty", hazardBrakeDutyPercent);
    useRunningLights         = prefs.getBool("useRun", useRunningLights);
    useBrakelights           = prefs.getBool("useBrk", useBrakelights);
    AP_SSID                  = prefs.getString("apSsid", AP_SSID);
    AP_PASS                  = prefs.getString("apPass", AP_PASS);
    autoLaunchWebOnIgn       = prefs.getBool("webIgn", autoLaunchWebOnIgn);
    portalTimeoutMs          = prefs.getULong("webTmo", portalTimeoutMs);
    useLightSleep            = prefs.getBool("useSlp", useLightSleep);
    sleepDelayMs             = prefs.getULong("slpDlyMs", sleepDelayMs);

    prefs.end();
    enforceBounds();
    sysLog.info(TAG, "Loaded saved configuration from NVS");
}
void ConfigStorage::save() const {
    enforceBounds();

    Preferences prefs;
    prefs.begin(NVS_NAMESPACE, false);
    prefs.putBool("init",       true);
    prefs.putUChar("hazStyle",  static_cast<uint8_t>(hazardOffStyle));
    prefs.putBool("useIgn",     useIgnition);
    prefs.putULong("comboMs",   comboWindowMs);
    prefs.putULong("cfgIgnMs",  configIgnWindowMs);
    prefs.putBool("useLog",     useLogging);
    prefs.putUChar("logLvl",    static_cast<uint8_t>(logLevel));
    prefs.putUChar("logTgt",    static_cast<uint8_t>(logTarget));
    prefs.putBool("useMpu",     useMPU);
    prefs.putBool("mpuBrk",     useMPUBrake);
    prefs.putBool("mpuTrn",     useMPUTurnSignal);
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
    prefs.putBool("useRun",     useRunningLights);
    prefs.putBool("useBrk",     useBrakelights);
    prefs.putString("apSsid",   AP_SSID);
    prefs.putString("apPass",   AP_PASS);
    prefs.putBool("webIgn",     autoLaunchWebOnIgn);
    prefs.putULong("webTmo",    portalTimeoutMs);
    prefs.putBool("useSlp",     useLightSleep);
    prefs.putULong("slpDlyMs",  sleepDelayMs);
    prefs.end();

    sysLog.info(TAG, "Saved configuration to NVS flash");
}

void ConfigStorage::resetDefaults() const {
    if (!s_defaults.captured) return;

    hazardOffStyle           = s_defaults.hazardOffStyle;
    useIgnition              = s_defaults.useIgnition;
    comboWindowMs            = s_defaults.comboWindowMs;
    configIgnWindowMs        = s_defaults.configIgnWindowMs;
    useLogging               = s_defaults.useLogging;
    logLevel                 = s_defaults.logLevel;
    logTarget                = s_defaults.logTarget;
    useMPU                   = s_defaults.useMPU;
    useMPUBrake              = s_defaults.useMPUBrake;
    useMPUTurnSignal         = s_defaults.useMPUTurnSignal;
    vehicleYDirection        = s_defaults.vehicleYDirection;
    mpuCalSamples            = s_defaults.mpuCalSamples;
    mpuBrakeOnThreshold      = s_defaults.mpuBrakeOnThreshold;
    mpuBrakeOffThreshold     = s_defaults.mpuBrakeOffThreshold;
    mpuEmergencyThreshold    = s_defaults.mpuEmergencyThreshold;
    mpuBrakeConfirmMs        = s_defaults.mpuBrakeConfirmMs;
    mpuEmergencyConfirmMs    = s_defaults.mpuEmergencyConfirmMs;
    mpuBrakeReleaseMs        = s_defaults.mpuBrakeReleaseMs;
    mpuYawCancelDeg          = s_defaults.mpuYawCancelDeg;
    mpuTurnResetMs           = s_defaults.mpuTurnResetMs;
    blinkerRateMs            = s_defaults.blinkerRateMs;
    hazardRateMs             = s_defaults.hazardRateMs;
    blinkerShortPressMaxMs   = s_defaults.blinkerShortPressMaxMs;
    blinkerMedPressMaxMs     = s_defaults.blinkerMedPressMaxMs;
    blinkerShortDurationMs   = s_defaults.blinkerShortDurationMs;
    blinkerMedDurationMs     = s_defaults.blinkerMedDurationMs;
    brakeFlashRateMs         = s_defaults.brakeFlashRateMs;
    brakeFlashDurationMs     = s_defaults.brakeFlashDurationMs;
    emergencyFlashRateMs     = s_defaults.emergencyFlashRateMs;
    emergencyFlashDurationMs = s_defaults.emergencyFlashDurationMs;
    hazardBrakeDutyPercent   = s_defaults.hazardBrakeDutyPercent;
    useRunningLights         = s_defaults.useRunningLights;
    useBrakelights           = s_defaults.useBrakelights;
    AP_SSID                  = s_defaults.apSsid;
    AP_PASS                  = s_defaults.apPass;
    autoLaunchWebOnIgn       = s_defaults.autoLaunchWebOnIgn;
    portalTimeoutMs          = s_defaults.portalTimeoutMs;
    useLightSleep            = s_defaults.useLightSleep;
    sleepDelayMs             = s_defaults.sleepDelayMs;
    save();

    const bool ignPinOn = (inputs.getRawMask() & kMaskIgnition) != 0;
    outputs.setIgnition(useIgnition && ignPinOn);

    if (useIgnition && !ignPinOn) {
        if (!outputs.getDiagState().hazardActive) {
            inputs.notifySignalsOff();
            mpuSensor.setActiveTurnSignal(CMD_OFF);
            outputs.setBlinkersOff();
        }
    }

    sysLog.info(TAG, "Restored factory defaults and saved to NVS");
}
