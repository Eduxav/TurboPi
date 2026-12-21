
#include "BatteryManager.h"

// ======================================================
// TURBOPI - ESP32 S3
// BATTERY MANAGEMENT IMPLEMENTATION
// Firmware V1.2
// ======================================================

namespace Energy {

BatteryManager batteryManager;

// ======================================================
// 01 - INITIALIZATION
// ======================================================

bool BatteryManager::begin() {

    if (initialized_) {
        return true;
    }

    socEstimator_.begin();

    // INA226 handles its own retry strategy.

    Sensors::ina226.begin();

    lastUpdateMs_ = millis();

    data_.state_since_ms =
        lastUpdateMs_;

    candidateStateSinceMs_ =
        lastUpdateMs_;

    initialized_ = true;

    publish();

    return true;
}

bool BatteryManager::isInitialized() const {

    return initialized_;
}

// ======================================================
// 02 - LOW PASS FILTER
// ======================================================

float BatteryManager::lowPass(

    float previous,

    float input,

    float dtSeconds,

    float tauSeconds

) const {

    if (!isfinite(input)) {
        return NAN;
    }

    if (!isfinite(previous) ||
        tauSeconds <= 0.0f) {

        return input;
    }

    if (dtSeconds <= 0.0f) {
        return previous;
    }

    float alpha =

        dtSeconds /
        (tauSeconds + dtSeconds);

    return previous +

        alpha *
        (input - previous);
}

// ======================================================
// 03 - COPY SENSOR MEASUREMENTS
// ======================================================

void BatteryManager::copySample(

    const Sensors::INA226Sample& sample

) {

    data_.health = sample.health;

    data_.voltage = sample.voltage;

    data_.current = sample.current;

    data_.power = sample.power;

    data_.shunt_mv = sample.shunt_mv;

    data_.voltage_valid =
        sample.voltage_valid;

    data_.current_valid =
        sample.current_valid;

    data_.power_valid =
        sample.power_valid;

    data_.ina_ok =
        sample.ina_ok;

    data_.shunt_near_limit =
        sample.shunt_near_limit;

    data_.shunt_saturated =
        sample.shunt_saturated;

    data_.saturation_count =
        sample.saturation_count;

    data_.invalid_sample_count =
        sample.invalid_sample_count;

    // No physical battery temperature sensor.

    data_.temperature_c = NAN;

    data_.temperature_valid = false;
}

// ======================================================
// 04 - ELECTRICAL FILTERS
// ======================================================

void BatteryManager::updateFilters(
    float dtSeconds
) {

    data_.voltage_filtered =

        data_.voltage_valid ?

        lowPass(

            data_.voltage_filtered,
            data_.voltage,
            dtSeconds,
            Config::VOLTAGE_FILTER_TAU_S

        ) : NAN;

    data_.current_filtered =

        data_.current_valid ?

        lowPass(

            data_.current_filtered,
            data_.current,
            dtSeconds,
            Config::CURRENT_FILTER_TAU_S

        ) : NAN;

    data_.power_filtered =

        data_.power_valid ?

        lowPass(

            data_.power_filtered,
            data_.power,
            dtSeconds,
            Config::CURRENT_FILTER_TAU_S

        ) : NAN;

    if (!data_.power_valid ||
        !data_.health.calibrated) {

        data_.power_avg = NAN;

        data_.discharge_power_avg = NAN;

        data_.charge_power_avg = NAN;

        filterInitialized_ = false;

        return;
    }

    data_.power_avg = lowPass(

        data_.power_avg,

        data_.power,

        dtSeconds,

        Config::POWER_AVG_TAU_S
    );

    // Average discharge power.

    data_.discharge_power_avg = lowPass(

        data_.discharge_power_avg,

        fmaxf(data_.power, 0.0f),

        dtSeconds,

        Config::POWER_AVG_TAU_S
    );

    // Average charge power as positive magnitude.

    data_.charge_power_avg = lowPass(

        data_.charge_power_avg,

        fmaxf(-data_.power, 0.0f),

        dtSeconds,

        Config::POWER_AVG_TAU_S
    );

    filterInitialized_ = true;
}

// ======================================================
// 05 - BATTERY PROTECTION FLAGS
// ======================================================

void BatteryManager::updateProtection() {

    data_.undervoltage =

        data_.voltage_valid &&

        data_.voltage <=
        Config::BATTERY_LOW_V;

    data_.critical_voltage =

        data_.voltage_valid &&

        data_.voltage <=
        Config::BATTERY_CRITICAL_V;

    data_.overvoltage =

        data_.voltage_valid &&

        data_.voltage >
        Config::BATTERY_OVERVOLTAGE_V;

    data_.overcurrent = false;

    if (data_.current_valid &&
        data_.health.calibrated) {

        if (
            Config::BATTERY_MAX_DISCHARGE_A >
            0.0f &&

            data_.current >
            Config::BATTERY_MAX_DISCHARGE_A
        ) {

            data_.overcurrent = true;
        }

        if (
            Config::BATTERY_MAX_CHARGE_A >
            0.0f &&

            -data_.current >
            Config::BATTERY_MAX_CHARGE_A
        ) {

            data_.overcurrent = true;
        }
    }
}

// ======================================================
// 06 - BATTERY AND CHARGER PRESENCE
// ======================================================

void BatteryManager::updateBatteryPresence() {

    // Voltage indicates an energized bus,
    // not necessarily a connected battery.

    data_.battery_present =

        data_.voltage_valid &&

        data_.voltage >
        Config::BATTERY_ABSENT_V;

    // No independent battery presence sensor.

    data_.battery_presence_valid = false;

    // Negative current suggests active charging.

    data_.charger_connected =

        data_.current_valid &&

        data_.health.calibrated &&

        data_.current <
        Config::CHARGING_THRESHOLD_A;

    // No independent charger status sensor.

    data_.charger_status_valid = false;
}

// ======================================================
// 07 - FULL CHARGE CONFIRMATION
// ======================================================

void BatteryManager::updateFullCharge(
    uint32_t nowMs
) {

    if (!data_.voltage_valid ||
        !data_.current_valid ||
        !data_.health.calibrated ||
        data_.shunt_saturated ||
        data_.overvoltage ||
        data_.critical_voltage ||
        data_.overcurrent) {

        fullCandidate_ = false;

        fullConfirmed_ = false;

        chargeHistory_ = false;

        return;
    }

    if (data_.current <
        Config::CHARGING_THRESHOLD_A) {

        chargeHistory_ = true;
    }

    if (data_.current >
        Config::DISCHARGING_THRESHOLD_A) {

        chargeHistory_ = false;

        fullCandidate_ = false;

        fullConfirmed_ = false;

        return;
    }

    bool voltageHigh =

        data_.voltage >=
        Config::FULL_VOLTAGE_THRESHOLD_V;

    bool currentTapered =

        data_.current <= 0.0f &&

        fabsf(data_.current) <=
        Config::FULL_CURRENT_THRESHOLD_A;

    bool candidate =

        chargeHistory_ &&

        voltageHigh &&

        currentTapered;

    if (!candidate) {

        fullCandidate_ = false;

        fullConfirmed_ = false;

        return;
    }

    if (!fullCandidate_) {

        fullCandidate_ = true;

        fullCandidateSinceMs_ = nowMs;

        return;
    }

    if (nowMs - fullCandidateSinceMs_ >=
        Config::FULL_CONFIRM_MS) {

        fullConfirmed_ = true;
    }
}

// ======================================================
// 08 - BATTERY STATE MACHINE
// ======================================================

void BatteryManager::updateBatteryState(
    uint32_t nowMs
) {

    Config::BatteryState desiredState =

        Config::BatteryState::UNKNOWN;

    if (!data_.ina_ok ||
        !data_.voltage_valid) {

        desiredState =
            Config::BatteryState::FAULT;

    } else if (

        data_.overvoltage ||
        data_.critical_voltage ||
        data_.overcurrent ||
        data_.shunt_saturated

    ) {

        desiredState =
            Config::BatteryState::FAULT;

    } else if (

        data_.voltage <
        Config::BATTERY_ABSENT_V

    ) {

        // Cannot confirm battery disconnection
        // without a dedicated presence sensor.

        desiredState =
            Config::BatteryState::UNKNOWN;

    } else if (!data_.current_valid ||
               !data_.health.calibrated) {

        desiredState =
            Config::BatteryState::UNKNOWN;

    } else if (fullConfirmed_) {

        desiredState =
            Config::BatteryState::FULL;

    } else if (

        data_.current <
        Config::CHARGING_THRESHOLD_A

    ) {

        desiredState =
            Config::BatteryState::CHARGING;

    } else if (

        data_.current >
        Config::DISCHARGING_THRESHOLD_A

    ) {

        desiredState =
            Config::BatteryState::DISCHARGING;

    } else if (

        fabsf(data_.current) <=
        Config::CURRENT_IDLE_THRESHOLD_A

    ) {

        desiredState =
            Config::BatteryState::IDLE;

    } else {

        // Hysteresis region.

        desiredState =
            data_.battery_state;

        if (desiredState ==
            Config::BatteryState::FAULT ||
            desiredState ==
            Config::BatteryState::FULL) {

            desiredState =
                Config::BatteryState::UNKNOWN;
        }
    }

    if (desiredState != candidateState_) {

        candidateState_ = desiredState;

        candidateStateSinceMs_ = nowMs;
    }

    bool immediateTransition =

        desiredState ==
        Config::BatteryState::FAULT ||

        desiredState ==
        Config::BatteryState::UNKNOWN;

    bool confirmedTransition =

        nowMs - candidateStateSinceMs_ >=
        Config::BATTERY_STATE_CONFIRM_MS;

    if (immediateTransition ||
        confirmedTransition) {

        if (data_.battery_state !=
            desiredState) {

            data_.battery_state =
                desiredState;

            data_.state_since_ms =
                nowMs;
        }
    }

    data_.charging =

        data_.battery_state ==
        Config::BatteryState::CHARGING;

    data_.discharging =

        data_.battery_state ==
        Config::BatteryState::DISCHARGING;

    data_.full =

        data_.battery_state ==
        Config::BatteryState::FULL;

    data_.idle =

        data_.battery_state ==
        Config::BatteryState::IDLE;
}

// ======================================================
// 09 - AUTONOMY ESTIMATION
// ======================================================

void BatteryManager::updateAutonomy() {

    data_.time_to_empty_min = NAN;

    data_.time_to_full_min = NAN;

    data_.autonomy_valid = false;

    data_.charge_time_valid = false;

    if (!data_.soc_valid ||
        !data_.current_valid ||
        !data_.power_valid ||
        !data_.health.calibrated ||
        data_.integration_gap ||
        data_.shunt_saturated) {

        return;
    }

    // Time to empty based on remaining charge
    // and filtered discharge current.

    if (data_.discharging &&

        isfinite(data_.capacity_remaining_mah) &&

        isfinite(data_.current_filtered) &&

        data_.current_filtered >
        Config::DISCHARGING_THRESHOLD_A &&

        data_.discharge_power_avg >=
        Config::AUTONOMY_MIN_POWER_W) {

        float remainingAh =

            data_.capacity_remaining_mah /
            1000.0f;

        data_.time_to_empty_min =

            60.0f *

            remainingAh /
            data_.current_filtered;

        data_.autonomy_valid =

            isfinite(data_.time_to_empty_min);
    }

    // Approximate time to full.
    // Does not model future CV current taper.

    if (data_.charging &&

        isfinite(data_.capacity_remaining_mah) &&

        isfinite(data_.current_filtered) &&

        data_.current_filtered <
        Config::CHARGING_THRESHOLD_A &&

        Config::CHARGE_EFFICIENCY > 0.0f) {

        float missingAh =

            fmaxf(

                0.0f,

                data_.capacity_nominal_mah -

                data_.capacity_remaining_mah

            ) / 1000.0f;

        data_.time_to_full_min =

            60.0f *

            missingAh /

            (
                fabsf(data_.current_filtered) *
                Config::CHARGE_EFFICIENCY
            );

        data_.charge_time_valid =

            isfinite(data_.time_to_full_min);
    }
}

// ======================================================
// 10 - THREAD-SAFE PUBLICATION
// ======================================================

void BatteryManager::publish() {

    Shared::energy.write(data_);
}

// ======================================================
// 11 - PERIODIC BATTERY UPDATE
// ======================================================

void BatteryManager::update() {

    if (!initialized_) {
        return;
    }

    uint32_t nowMs = millis();

    uint32_t elapsedMs =

        nowMs - lastUpdateMs_;

    if (elapsedMs <
        Config::INA_PERIOD_MS) {

        return;
    }

    lastUpdateMs_ = nowMs;

    float dtSeconds =

        static_cast<float>(elapsedMs) /
        1000.0f;

    // Acquire electrical measurements.

    bool acquired =
        Sensors::ina226.update();

    Sensors::INA226Sample sample =

        Sensors::ina226.getSample();

    // Prevent use of stale measurements
    // during initialization or recovery.

    if (!acquired ||

        millis() - sample.health.timestamp_ms >
        Config::INA_TIMEOUT_MS) {

        sample.health.valid = false;

        sample.ina_ok = false;

        sample.voltage_valid = false;

        sample.current_valid = false;

        sample.power_valid = false;

        sample.voltage = NAN;

        sample.current = NAN;

        sample.power = NAN;
    }

    copySample(sample);

    updateFilters(dtSeconds);

    updateProtection();

    updateBatteryPresence();

    updateFullCharge(nowMs);

    updateBatteryState(nowMs);

    if (Config::ENABLE_SOC) {

        socEstimator_.update(

            sample,

            fullConfirmed_,

            data_
        );
    }

    // Never expose a valid SOC or autonomy
    // during invalid electrical acquisition.

    if (!acquired ||
        !data_.current_valid ||
        !data_.health.calibrated ||
        data_.shunt_saturated) {

        data_.soc_valid = false;

        data_.integration_gap = true;
    }

    updateAutonomy();

    publish();
}

// ======================================================
// END OF BATTERY MANAGER
// ======================================================

} // namespace Energy
