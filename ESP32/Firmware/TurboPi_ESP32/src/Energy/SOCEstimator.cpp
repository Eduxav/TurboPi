
#include "SOCEstimator.h"

// ======================================================
// TURBOPI - ESP32 S3
// SOC ESTIMATION IMPLEMENTATION
// Firmware V1.2
// ======================================================

namespace Energy {

// ======================================================
// 01 - INITIALIZATION
// ======================================================

bool SOCEstimator::begin() {

    if (initialized_) {
        return true;
    }

    if (!Config::ENABLE_SOC) {
        return false;
    }

    storageReady_ = preferences_.begin(
        "turbopi_soc",
        false
    );

    if (storageReady_) {
        loadState();
    }

    if (!socInitialized_ &&
        Config::SOC_INITIAL_PCT >= 0.0f &&
        Config::SOC_INITIAL_PCT <= 100.0f) {

        soc_ = clampSoc(
            Config::SOC_INITIAL_PCT
        );

        socInitialized_ = true;

        // Manual initial estimate.
        // Not yet a validated SOC.

        socValid_ = false;
        confidence_ = 0.2f;
    }

    lastSaveMs_ = millis();

    initialized_ = true;

    return true;
}

// ======================================================
// 02 - SOC LIMITS
// ======================================================

float SOCEstimator::clampSoc(
    float value
) const {

    if (!isfinite(value)) {
        return NAN;
    }

    return fmaxf(
        Config::SOC_MIN_PCT,
        fminf(
            Config::SOC_MAX_PCT,
            value
        )
    );
}

// ======================================================
// 03 - OPEN CIRCUIT VOLTAGE ESTIMATION
// ======================================================

float SOCEstimator::estimateOCV(

    float voltage,
    float current

) const {

    if (!isfinite(voltage) ||
        !isfinite(current)) {

        return NAN;
    }

    if (Config::BATTERY_RESISTANCE_CALIBRATED) {

        // Positive current = discharge.
        // Negative current = charge.

        return voltage +

            current *
            Config::BATTERY_INTERNAL_RESISTANCE_OHM;
    }

    return voltage;
}

// ======================================================
// 04 - OCV TO SOC LOOKUP TABLE
// ======================================================

float SOCEstimator::voltageToSOC(
    float voltage
) const {

    if (!isfinite(voltage) ||
        Config::OCV_TABLE_SIZE < 2) {

        return NAN;
    }

    if (voltage <=
        Config::OCV_TABLE[0].voltage) {

        return Config::OCV_TABLE[0].soc;
    }

    uint8_t last =
        Config::OCV_TABLE_SIZE - 1;

    if (voltage >=
        Config::OCV_TABLE[last].voltage) {

        return Config::OCV_TABLE[last].soc;
    }

    for (
        uint8_t i = 1;
        i < Config::OCV_TABLE_SIZE;
        i++
    ) {

        float v1 =
            Config::OCV_TABLE[i - 1].voltage;

        float v2 =
            Config::OCV_TABLE[i].voltage;

        float s1 =
            Config::OCV_TABLE[i - 1].soc;

        float s2 =
            Config::OCV_TABLE[i].soc;

        if (voltage <= v2 &&
            v2 > v1) {

            float fraction =

                (voltage - v1) /
                (v2 - v1);

            return clampSoc(

                s1 + fraction * (s2 - s1)
            );
        }
    }

    return NAN;
}

// ======================================================
// 05 - SAMPLE VALIDATION
// ======================================================

bool SOCEstimator::canIntegrate(

    const Sensors::INA226Sample& sample

) const {

    if (!sample.ina_ok ||
        !sample.voltage_valid ||
        !sample.current_valid ||
        !sample.power_valid) {

        return false;
    }

    if (!isfinite(sample.current) ||
        !isfinite(sample.power)) {

        return false;
    }

    if (sample.shunt_saturated) {
        return false;
    }

    if (Config::SOC_REQUIRE_SHUNT_CALIBRATION &&
        !sample.current_calibrated) {

        return false;
    }

    if (Config::BATTERY_CAPACITY_AH <= 0.0f) {
        return false;
    }

    return true;
}

// ======================================================
// 06 - COULOMB COUNTING
// ======================================================

void SOCEstimator::integrate(

    const Sensors::INA226Sample& sample,
    Shared::EnergyData& data

) {

    data.integration_gap = false;

    bool valid = canIntegrate(sample);

    if (!valid) {

        previousValid_ = false;

        socValid_ = false;

        confidence_ = fminf(
            confidence_,
            0.3f
        );

        data.integration_gap = true;

        return;
    }

    uint32_t nowMs =
        sample.sample_end_ms;

    if (previousValid_) {

        uint32_t dtMs =

            nowMs - previousSampleMs_;

        if (dtMs >
            Config::SOC_MAX_SAMPLE_GAP_MS) {

            data.integration_gap = true;

            socValid_ = false;

            confidence_ = fminf(
                confidence_,
                0.3f
            );

        } else if (dtMs > 0) {

            float dtHours =

                static_cast<float>(dtMs) /
                3600000.0f;

            // Trapezoidal integration.

            float averageCurrent =

                0.5f *
                (previousCurrent_ +
                 sample.current);

            float averagePower =

                0.5f *
                (previousPower_ +
                 sample.power);

            float deltaMah =

                averageCurrent *
                dtHours *
                1000.0f;

            float deltaWh =

                averagePower *
                dtHours;

            if (deltaMah >= 0.0f) {

                chargeConsumedMah_ +=
                    deltaMah;

            } else {

                chargeReceivedMah_ +=
                    -deltaMah;
            }

            if (deltaWh >= 0.0f) {

                energyConsumedWh_ +=
                    deltaWh;

            } else {

                energyChargedWh_ +=
                    -deltaWh;
            }

            // Update SOC using nominal capacity.

            if (socInitialized_) {

                float effectiveDeltaMah =
                    deltaMah;

                if (deltaMah < 0.0f) {

                    effectiveDeltaMah *=
                        Config::CHARGE_EFFICIENCY;

                } else if (
                    Config::DISCHARGE_EFFICIENCY >
                    0.0f
                ) {

                    effectiveDeltaMah /=
                        Config::DISCHARGE_EFFICIENCY;
                }

                float capacityMah =

                    Config::BATTERY_CAPACITY_AH *
                    1000.0f;

                soc_ = clampSoc(

                    soc_ -

                    100.0f *
                    effectiveDeltaMah /
                    capacityMah
                );
            }
        }
    }

    previousCurrent_ = sample.current;

    previousPower_ = sample.power;

    previousSampleMs_ = nowMs;

    previousValid_ = true;
}

// ======================================================
// 07 - REST DETECTION AND OCV CORRECTION
// ======================================================

void SOCEstimator::updateRestCorrection(

    const Sensors::INA226Sample& sample,
    Shared::EnergyData& data

) {

    data.ocv_estimated = NAN;

    if (!canIntegrate(sample)) {

        restActive_ = false;

        return;
    }

    data.ocv_estimated = estimateOCV(

        sample.voltage,
        sample.current
    );

    bool resting =

        fabsf(sample.current) <=
        Config::SOC_REST_CURRENT_A;

    if (!resting ||
        data.integration_gap ||
        sample.voltage < Config::BATTERY_ABSENT_V ||
        sample.voltage > Config::BATTERY_OVERVOLTAGE_V) {

        restActive_ = false;

        return;
    }

    uint32_t nowMs =
        sample.sample_end_ms;

    if (!restActive_) {

        restActive_ = true;

        restStartMs_ = nowMs;

        return;
    }

    if (nowMs - restStartMs_ <
        Config::SOC_REST_TIME_MS) {

        return;
    }

    float ocvSoc = voltageToSOC(

        data.ocv_estimated
    );

    if (!isfinite(ocvSoc)) {
        return;
    }

    // Initialize or re-anchor SOC after rest.

    soc_ = clampSoc(ocvSoc);

    socInitialized_ = true;

    socValid_ = Config::OCV_CALIBRATED &&
                sample.current_calibrated;

    confidence_ = socValid_ ?
        0.8f : 0.35f;

    // Avoid repeated correction every sample.

    restStartMs_ = nowMs;
}

// ======================================================
// 08 - LOAD PERSISTENT STATE
// ======================================================

void SOCEstimator::loadState() {

    uint32_t version =

        preferences_.getUInt(
            "version",
            0
        );

    if (version != 1) {
        return;
    }

    float storedCapacity =

        preferences_.getFloat(
            "capacity",
            NAN
        );

    float storedShunt =

        preferences_.getFloat(
            "shunt",
            NAN
        );

    if (!isfinite(storedCapacity) ||
        !isfinite(storedShunt) ||

        fabsf(
            storedCapacity -
            Config::BATTERY_CAPACITY_AH
        ) > 0.001f ||

        fabsf(
            storedShunt -
            Config::R_SHUNT
        ) > 0.000001f) {

        return;
    }

    float savedSoc =

        preferences_.getFloat(
            "soc",
            NAN
        );

    if (isfinite(savedSoc) &&
        savedSoc >= 0.0f &&
        savedSoc <= 100.0f) {

        soc_ = savedSoc;

        lastSavedSoc_ = savedSoc;

        socInitialized_ = true;

        // Battery may have changed while ESP32
        // was powered off.

        socValid_ = false;

        confidence_ = 0.3f;
    }

    chargeConsumedMah_ = fmaxf(
        0.0f,
        preferences_.getFloat("q_out", 0.0f)
    );

    chargeReceivedMah_ = fmaxf(
        0.0f,
        preferences_.getFloat("q_in", 0.0f)
    );

    energyConsumedWh_ = fmaxf(
        0.0f,
        preferences_.getFloat("e_out", 0.0f)
    );

    energyChargedWh_ = fmaxf(
        0.0f,
        preferences_.getFloat("e_in", 0.0f)
    );
}

// ======================================================
// 09 - SAVE PERSISTENT STATE
// ======================================================

void SOCEstimator::saveState(
    uint32_t nowMs
) {

    if (!storageReady_ ||
        !socInitialized_ ||
        !socValid_) {

        return;
    }

    if (nowMs - lastSaveMs_ <
        Config::SOC_SAVE_PERIOD_MS) {

        return;
    }

    if (isfinite(lastSavedSoc_) &&

        fabsf(soc_ - lastSavedSoc_) <
        Config::SOC_SAVE_MIN_CHANGE_PCT) {

        return;
    }

    // Invalidate record before updating it.

    if (preferences_.putUInt(
        "version", 0
    ) != sizeof(uint32_t)) {

        return;
    }

    bool ok = true;

    ok &= preferences_.putFloat(
        "capacity",
        Config::BATTERY_CAPACITY_AH
    ) == sizeof(float);

    ok &= preferences_.putFloat(
        "shunt",
        Config::R_SHUNT
    ) == sizeof(float);

    ok &= preferences_.putFloat(
        "soc",
        soc_
    ) == sizeof(float);

    ok &= preferences_.putFloat(
        "q_out",
        chargeConsumedMah_
    ) == sizeof(float);

    ok &= preferences_.putFloat(
        "q_in",
        chargeReceivedMah_
    ) == sizeof(float);

    ok &= preferences_.putFloat(
        "e_out",
        energyConsumedWh_
    ) == sizeof(float);

    ok &= preferences_.putFloat(
        "e_in",
        energyChargedWh_
    ) == sizeof(float);

    if (ok) {

        ok = preferences_.putUInt(
            "version", 1
        ) == sizeof(uint32_t);
    }

    lastSaveMs_ = nowMs;

    if (ok) {
        lastSavedSoc_ = soc_;
    }
}

// ======================================================
// 10 - PUBLISH SOC DATA
// ======================================================

void SOCEstimator::publish(

    Shared::EnergyData& data

) {

    data.soc = socInitialized_ ?
        soc_ : NAN;

    data.soc_valid =

        socInitialized_ &&
        socValid_;

    data.soc_confidence =
        confidence_;

    data.capacity_nominal_mah =

        Config::BATTERY_CAPACITY_AH *
        1000.0f;

    data.capacity_remaining_mah =

        socInitialized_ ?

        data.capacity_nominal_mah *
        soc_ / 100.0f :

        NAN;

    data.energy_nominal_wh =
        Config::BATTERY_NOMINAL_WH;

    // First-order SOE approximation.
    // Not a calibrated energy model.

    data.soe = socInitialized_ ?
        soc_ : NAN;

    data.soe_valid = false;

    data.energy_remaining_wh =

        socInitialized_ ?

        data.energy_nominal_wh *
        soc_ / 100.0f :

        NAN;

    data.charge_consumed_mah =
        chargeConsumedMah_;

    data.charge_received_mah =
        chargeReceivedMah_;

    data.energy_consumed_wh =
        energyConsumedWh_;

    data.energy_charged_wh =
        energyChargedWh_;

    // Equivalent full discharge cycles.

    data.cycle_count =

        data.capacity_nominal_mah > 0.0f ?

        chargeConsumedMah_ /
        data.capacity_nominal_mah :

        0.0f;

    data.soh = NAN;
    data.soh_valid = false;

    data.capacity_estimated_mah = NAN;

    data.internal_resistance_ohm =

        Config::BATTERY_RESISTANCE_CALIBRATED ?

        Config::BATTERY_INTERNAL_RESISTANCE_OHM :

        NAN;

    data.last_soc_save_ms =
        lastSaveMs_;
}

// ======================================================
// 11 - PERIODIC SOC UPDATE
// ======================================================

void SOCEstimator::update(

    const Sensors::INA226Sample& sample,

    bool batteryFull,

    Shared::EnergyData& data

) {

    if (!initialized_) {
        return;
    }

    // Do not integrate the same sample twice.

    if (sample.health.sequence ==
        previousSequence_) {

        publish(data);

        return;
    }

    previousSequence_ =
        sample.health.sequence;

    integrate(sample, data);

    updateRestCorrection(sample, data);

    // Full charge is a strong SOC anchor.
    // BatteryManager must confirm charge history,
    // voltage, current taper and elapsed time.

    if (batteryFull &&
        canIntegrate(sample) &&
        sample.current_calibrated) {

        soc_ = 100.0f;

        socInitialized_ = true;

        socValid_ = true;

        confidence_ = 0.9f;
    }

    saveState(millis());

    publish(data);
}

} // namespace Energy
