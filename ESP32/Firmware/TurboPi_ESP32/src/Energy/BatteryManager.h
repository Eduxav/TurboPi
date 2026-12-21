
#pragma once

#include <Arduino.h>
#include <math.h>

#include "SOCEstimator.h"

#include "../Sensors/INA226.h"
#include "../Config/SystemConfig.h"
#include "../Config/SharedData.h"

// ======================================================
// TURBOPI - ESP32 S3
// BATTERY MANAGEMENT SYSTEM
// Firmware V1.2
// ======================================================

namespace Energy {

class BatteryManager {

public:

    BatteryManager() = default;

    bool begin();

    void update();

    bool isInitialized() const;

private:

    SOCEstimator socEstimator_;

    Shared::EnergyData data_{};

    bool initialized_ = false;

    bool chargeHistory_ = false;

    bool fullCandidate_ = false;

    bool fullConfirmed_ = false;

    bool filterInitialized_ = false;

    uint32_t lastUpdateMs_ = 0;

    uint32_t fullCandidateSinceMs_ = 0;

    uint32_t candidateStateSinceMs_ = 0;

    Config::BatteryState candidateState_ =
        Config::BatteryState::UNKNOWN;

    float lowPass(

        float previous,

        float input,

        float dtSeconds,

        float tauSeconds

    ) const;

    void copySample(

        const Sensors::INA226Sample& sample

    );

    void updateFilters(
        float dtSeconds
    );

    void updateProtection();

    void updateBatteryPresence();

    void updateBatteryState(
        uint32_t nowMs
    );

    void updateFullCharge(
        uint32_t nowMs
    );

    void updateAutonomy();

    void publish();
};

extern BatteryManager batteryManager;

} // namespace Energy
