
#include "INA226.h"

// ======================================================
// TURBOPI - ESP32 S3
// INA226 ELECTRICAL SENSOR IMPLEMENTATION
// Firmware V1.2
// ======================================================

namespace Sensors {

INA226 ina226;

// ======================================================
// 01 - INITIALIZATION
// ======================================================

bool INA226::begin() {

    if (initialized_) {
        return true;
    }

    lastAttemptMs_ = millis();

    invalidateMeasurement();

    identification_ = INA226Identification{};

    if (!Config::ENABLE_INA226) {

        sample_.health.status =
            Shared::SensorStatus::SENSOR_DISABLED;

        return false;
    }

    if (!i2c.isInitialized()) {

        registerFailure(
            Shared::SensorStatus::FAULT
        );

        return false;
    }

    // Verify device communication.

    if (i2c.probe(Pins::INA226_ADDR) !=
        I2CStatus::OK) {

        registerFailure(
            Shared::SensorStatus::FAULT
        );

        return false;
    }

    // Verify device identification.

    if (!identifySensor()) {

        registerFailure(
            Shared::SensorStatus::FAULT
        );

        return false;
    }

    // Configure conversion mode.

    if (!configureSensor()) {

        registerFailure(
            Shared::SensorStatus::FAULT
        );

        return false;
    }

    initialized_ = true;

    sample_.ina_ok = true;

    sample_.health.status =
        Shared::SensorStatus::NOT_INITIALIZED;

    sample_.health.valid = false;

    sample_.health.calibrated =
        validateCalibration() &&
        Config::SHUNT_CALIBRATED;

    sample_.health.consecutive_errors = 0;

    return true;
}

// ======================================================
// 02 - SENSOR IDENTIFICATION
// ======================================================

bool INA226::identifySensor() {

    I2CStatus status;

    // Manufacturer identification.

    status = i2c.readU16BE(

        Pins::INA226_ADDR,

        INA226Reg::MANUFACTURER_ID,

        identification_.manufacturer_id
    );

    if (status != I2CStatus::OK) {
        return false;
    }

    identification_.manufacturer_valid =

        identification_.manufacturer_id ==
        Config::INA226_MANUFACTURER_ID;

    // Device identification.

    status = i2c.readU16BE(

        Pins::INA226_ADDR,

        INA226Reg::DIE_ID,

        identification_.die_id
    );

    if (status != I2CStatus::OK) {
        return false;
    }

    identification_.die_valid =

        (identification_.die_id &
         Config::INA226_DIE_ID_MASK) ==

        (Config::INA226_DIE_ID &
         Config::INA226_DIE_ID_MASK);

    identification_.identified =

        identification_.manufacturer_valid &&

        identification_.die_valid;

    return identification_.identified;
}

// ======================================================
// 03 - SENSOR CONFIGURATION
// ======================================================

bool INA226::configureSensor() {

    I2CStatus status;

    // Configure continuous shunt and bus conversion.

    status = i2c.writeU16BE(

        Pins::INA226_ADDR,

        INA226Reg::CONFIGURATION,

        Config::INA226_CONFIGURATION
    );

    if (status != I2CStatus::OK) {
        return false;
    }

    // Read back configuration.

    status = i2c.readU16BE(

        Pins::INA226_ADDR,

        INA226Reg::CONFIGURATION,

        identification_.configuration
    );

    if (status != I2CStatus::OK) {
        return false;
    }

    identification_.configuration_valid =

        identification_.configuration ==
        Config::INA226_CONFIGURATION;

    return identification_.configuration_valid;
}

// ======================================================
// 04 - CALIBRATION VALIDATION
// ======================================================

bool INA226::validateCalibration() const {

    return

        isfinite(Config::R_SHUNT) &&

        Config::R_SHUNT > 0.0f &&

        isfinite(Config::CURRENT_OFFSET_A) &&

        isfinite(Config::VOLTAGE_OFFSET_V) &&

        Config::BUS_LSB_V > 0.0f &&

        Config::SHUNT_LSB_MV > 0.0f &&

        (Config::CURRENT_DIRECTION == 1 ||

         Config::CURRENT_DIRECTION == -1);
}

// ======================================================
// 05 - INVALIDATE MEASUREMENTS
// ======================================================

void INA226::invalidateMeasurement() {

    sample_.voltage = NAN;

    sample_.current = NAN;

    sample_.power = NAN;

    sample_.shunt_mv = NAN;

    sample_.voltage_valid = false;

    sample_.current_valid = false;

    sample_.power_valid = false;

    sample_.current_calibrated = false;

    sample_.shunt_near_limit = false;

    sample_.shunt_saturated = false;

    sample_.ina_ok = false;

    sample_.health.valid = false;
    sample_.health.calibrated = false;
}

// ======================================================
// 06 - FAILURE DIAGNOSTICS
// ======================================================

void INA226::registerFailure(

    Shared::SensorStatus status

) {

    invalidateMeasurement();

    uint32_t nowMs = millis();

    sample_.health.status = status;

    sample_.health.timestamp_ms = nowMs;

    sample_.health.last_error_ms = nowMs;

    sample_.health.sequence++;

    sample_.health.error_count++;

    sample_.health.consecutive_errors++;

    sample_.invalid_sample_count++;

    if (sample_.health.consecutive_errors >=

        Config::INA226_MAX_CONSECUTIVE_ERRORS) {

        initialized_ = false;

        lastAttemptMs_ = nowMs;
    }
}

// ======================================================
// 07 - SUCCESS DIAGNOSTICS
// ======================================================

void INA226::registerSuccess() {

    sample_.ina_ok = true;

    sample_.health.timestamp_ms =
        sample_.sample_end_ms;

    sample_.health.sequence++;

    sample_.health.consecutive_errors = 0;

    sample_.health.calibrated =
        sample_.current_calibrated;

    sample_.health.valid =

        sample_.voltage_valid &&

        sample_.current_valid &&

        sample_.power_valid;

    if (sample_.health.valid) {

        sample_.health.status =
            Shared::SensorStatus::OK;

    } else {

        sample_.health.status =
            Shared::SensorStatus::DEGRADED;

        sample_.invalid_sample_count++;
    }
}

// ======================================================
// 08 - ELECTRICAL MEASUREMENTS
// ======================================================

void INA226::processMeasurements() {

    // Bus voltage: 1.25 mV per bit.

    sample_.voltage =

        static_cast<float>(
            sample_.raw_bus
        ) *

        Config::BUS_LSB_V +

        Config::VOLTAGE_OFFSET_V;

    // Shunt voltage: 2.5 uV per bit.

    sample_.shunt_mv =

        static_cast<float>(
            sample_.raw_shunt
        ) *

        Config::SHUNT_LSB_MV;

    sample_.current = NAN;

    sample_.power = NAN;

    bool calibrationValid =
        validateCalibration();

    sample_.current_calibrated =

        calibrationValid &&

        Config::SHUNT_CALIBRATED;

    if (calibrationValid) {

        // Ohm's law: I = V / R.

        float shuntVoltage =

            sample_.shunt_mv / 1000.0f;

        float rawCurrent =

            shuntVoltage /
            Config::R_SHUNT;

        sample_.current =

            rawCurrent *
            Config::CURRENT_DIRECTION +

            Config::CURRENT_OFFSET_A;
    }

    evaluateSaturation();

    evaluateValidity();

    // Electrical power: P = V * I.

    if (sample_.voltage_valid &&

        sample_.current_valid) {

        sample_.power =

            sample_.voltage *
            sample_.current;

        sample_.power_valid =

            isfinite(sample_.power);
    }
}

// ======================================================
// 09 - SHUNT SATURATION
// ======================================================

void INA226::evaluateSaturation() {

    // ADC signed 16-bit limits.

    sample_.shunt_saturated =

        sample_.raw_shunt == INT16_MAX ||

        sample_.raw_shunt == INT16_MIN;

    float absoluteShuntMv =

        fabsf(sample_.shunt_mv);

    float shuntLimitMv =

        sample_.raw_shunt >= 0 ?

        Config::SHUNT_MAX_MV :

        fabsf(Config::SHUNT_MIN_MV);

    sample_.shunt_near_limit =

        absoluteShuntMv >=

        shuntLimitMv *
        Config::SHUNT_WARNING_RATIO;

    if (sample_.shunt_saturated) {

        sample_.saturation_count++;
    }
}

// ======================================================
// 10 - MEASUREMENT VALIDITY
// ======================================================

void INA226::evaluateValidity() {

    sample_.voltage_valid =

        isfinite(sample_.voltage) &&

        sample_.voltage >= 0.0f &&

        sample_.voltage <=
        Config::INA226_MAX_BUS_VOLTAGE_V;

    sample_.current_valid =

        validateCalibration() &&

        isfinite(sample_.current) &&

        !sample_.shunt_saturated;

    sample_.power_valid = false;

    // Saturated current is not a valid measurement.
    // Keep raw shunt voltage for diagnostics.

    if (!sample_.current_valid) {

        sample_.current = NAN;
    }

    if (!sample_.voltage_valid) {

        sample_.voltage = NAN;
    }

    // An uncalibrated shunt can provide an estimated
    // current for diagnostics.
    //
    // BatteryManager must check current_calibrated
    // before using it for SOC integration.
}

// ======================================================
// 11 - PERIODIC ACQUISITION
// ======================================================

bool INA226::update() {

    if (!Config::ENABLE_INA226) {

        return false;
    }

    if (!initialized_) {

        retryInitialization();

        // Wait for the next scheduled sample
        // after successful reinitialization.

        return false;
    }

    uint32_t startUs = micros();

    sample_.sample_start_ms = millis();

    uint16_t rawBus = 0;

    int16_t rawShunt = 0;

    // Read bus voltage.

    I2CStatus status = i2c.readU16BE(

        Pins::INA226_ADDR,

        INA226Reg::BUS_VOLTAGE,

        rawBus
    );

    if (status != I2CStatus::OK) {

        sample_.acquisition_time_us =
            micros() - startUs;

        registerFailure(

            status == I2CStatus::BUS_TIMEOUT ||

            status == I2CStatus::MUTEX_TIMEOUT ?

            Shared::SensorStatus::TIMEOUT :

            Shared::SensorStatus::FAULT
        );

        return false;
    }

    // Read signed shunt voltage.

    status = i2c.readS16BE(

        Pins::INA226_ADDR,

        INA226Reg::SHUNT_VOLTAGE,

        rawShunt
    );

    if (status != I2CStatus::OK) {

        sample_.acquisition_time_us =
            micros() - startUs;

        registerFailure(

            status == I2CStatus::BUS_TIMEOUT ||

            status == I2CStatus::MUTEX_TIMEOUT ?

            Shared::SensorStatus::TIMEOUT :

            Shared::SensorStatus::FAULT
        );

        return false;
    }

    // Save raw measurements.

    sample_.raw_bus = rawBus;

    sample_.raw_shunt = rawShunt;

    sample_.sample_end_ms = millis();

    sample_.acquisition_time_us =

        micros() - startUs;

    // Convert raw registers to engineering units.

    processMeasurements();

    // Update sensor health.

    registerSuccess();

    // Communication successful.
    // Individual measurement validity must still
    // be checked by BatteryManager.

    return true;
}

// ======================================================
// 12 - RECOVERY
// ======================================================

bool INA226::retryInitialization() {

    if (!Config::ENABLE_INA226) {
        return false;
    }

    if (initialized_) {
        return true;
    }

    uint32_t nowMs = millis();

    if (nowMs - lastAttemptMs_ <

        Config::SENSOR_RETRY_MS) {

        return false;
    }

    return begin();
}

// ======================================================
// 13 - SENSOR STATUS
// ======================================================

bool INA226::isInitialized() const {

    return initialized_;
}

INA226Sample INA226::getSample() const {

    return sample_;
}

INA226Identification
INA226::getIdentification() const {

    return identification_;
}

// ======================================================
// 14 - MAXIMUM MEASURABLE CURRENT
// ======================================================

float INA226::getMaximumDischargeCurrent() const {

    if (!validateCalibration()) {

        return NAN;
    }

    float limitMv =

        Config::CURRENT_DIRECTION > 0 ?

        Config::SHUNT_MAX_MV :

        fabsf(Config::SHUNT_MIN_MV);

    return

        (limitMv / 1000.0f) /

        Config::R_SHUNT;
}

float INA226::getMaximumChargeCurrent() const {

    if (!validateCalibration()) {

        return NAN;
    }

    float limitMv =

        Config::CURRENT_DIRECTION > 0 ?

        fabsf(Config::SHUNT_MIN_MV) :

        Config::SHUNT_MAX_MV;

    return

        (limitMv / 1000.0f) /

        Config::R_SHUNT;
}

// ======================================================
// END OF INA226 MODULE
// ======================================================

} // namespace Sensors
