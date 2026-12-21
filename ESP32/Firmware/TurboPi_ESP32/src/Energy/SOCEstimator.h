
#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>

#include "../Config/SystemConfig.h"
#include "../Config/SharedData.h"
#include "../Sensors/INA226.h"

// ======================================================
// TURBOPI - ESP32 S3
// STATE OF CHARGE ESTIMATOR
// Firmware V1.2
// ======================================================

namespace Energy {

class SOCEstimator {

public:

    SOCEstimator() = default;

    bool begin();

    void update(
        const Sensors::INA226Sample& sample,
        bool batteryFull,
        Shared::EnergyData& data
    );

private:

    Preferences preferences_;

    bool initialized_ = false;
    bool storageReady_ = false;

    bool socInitialized_ = false;
    bool socValid_ = false;

    float soc_ = NAN;
    float confidence_ = 0.0f;

    float chargeConsumedMah_ = 0.0f;
    float chargeReceivedMah_ = 0.0f;

    float energyConsumedWh_ = 0.0f;
    float energyChargedWh_ = 0.0f;

    bool previousValid_ = false;
    bool restActive_ = false;

    uint32_t previousSampleMs_ = 0;
    uint32_t previousSequence_ = 0;
    uint32_t restStartMs_ = 0;
    uint32_t lastSaveMs_ = 0;

    float previousCurrent_ = 0.0f;
    float previousPower_ = 0.0f;

    float lastSavedSoc_ = NAN;

    float clampSoc(float value) const;

    float estimateOCV(
        float voltage,
        float current
    ) const;

    float voltageToSOC(
        float voltage
    ) const;

    bool canIntegrate(
        const Sensors::INA226Sample& sample
    ) const;

    void integrate(
        const Sensors::INA226Sample& sample,
        Shared::EnergyData& data
    );

    void updateRestCorrection(
        const Sensors::INA226Sample& sample,
        Shared::EnergyData& data
    );

    void loadState();

    void saveState(
        uint32_t nowMs
    );

    void publish(
        Shared::EnergyData& data
    );
};

} // namespace Energy
