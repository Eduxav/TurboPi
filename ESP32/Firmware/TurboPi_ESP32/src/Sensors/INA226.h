
#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <math.h>

#include "I2CManager.h"

#include "../Config/SystemConfig.h"
#include "../Config/PinConfig.h"
#include "../Config/SharedData.h"

// ======================================================
// TURBOPI - ESP32 S3
// INA226 ELECTRICAL SENSOR
// Firmware V1.2
// ======================================================

namespace Sensors {

// ======================================================
// 01 - INA226 REGISTER MAP
// ======================================================

namespace INA226Reg {

constexpr uint8_t CONFIGURATION = 0x00;

constexpr uint8_t SHUNT_VOLTAGE = 0x01;

constexpr uint8_t BUS_VOLTAGE = 0x02;

constexpr uint8_t POWER = 0x03;

constexpr uint8_t CURRENT = 0x04;

constexpr uint8_t CALIBRATION = 0x05;

constexpr uint8_t MASK_ENABLE = 0x06;

constexpr uint8_t ALERT_LIMIT = 0x07;

constexpr uint8_t MANUFACTURER_ID = 0xFE;

constexpr uint8_t DIE_ID = 0xFF;

} // namespace INA226Reg

// ======================================================
// 02 - RAW SENSOR MEASUREMENT
// ======================================================

struct INA226Sample {

    Shared::SensorHealth health;

    uint16_t raw_bus = 0;

    int16_t raw_shunt = 0;

    float voltage = NAN;

    float current = NAN;

    float power = NAN;

    float shunt_mv = NAN;

    bool voltage_valid = false;

    bool current_valid = false;

    bool power_valid = false;

    bool current_calibrated = false;

    bool shunt_near_limit = false;

    bool shunt_saturated = false;

    bool ina_ok = false;

    uint32_t saturation_count = 0;

    uint32_t invalid_sample_count = 0;

    uint32_t acquisition_time_us = 0;

    uint32_t sample_start_ms = 0;

    uint32_t sample_end_ms = 0;
};

// ======================================================
// 03 - SENSOR IDENTIFICATION
// ======================================================

struct INA226Identification {

    uint16_t manufacturer_id = 0;

    uint16_t die_id = 0;

    uint16_t configuration = 0;

    bool manufacturer_valid = false;

    bool die_valid = false;

    bool configuration_valid = false;

    bool identified = false;
};

// ======================================================
// 04 - SENSOR DRIVER
// ======================================================

class INA226 {

public:

    INA226() = default;

    INA226(const INA226&) = delete;

    INA226& operator=(const INA226&) = delete;

    // Initialization

    bool begin();

    bool isInitialized() const;

    // Acquisition

    bool update();

    INA226Sample getSample() const;

    INA226Identification getIdentification() const;

    // Electrical limits

    float getMaximumDischargeCurrent() const;

    float getMaximumChargeCurrent() const;

    // Recovery

    bool retryInitialization();

private:

    bool initialized_ = false;

    uint32_t lastAttemptMs_ = 0;

    INA226Sample sample_{};

    INA226Identification identification_{};

    // ==================================================
    // INTERNAL FUNCTIONS
    // ==================================================

    bool identifySensor();

    bool configureSensor();

    bool validateCalibration() const;

    void invalidateMeasurement();

    void registerFailure(
        Shared::SensorStatus status
    );

    void registerSuccess();

    void processMeasurements();

    void evaluateSaturation();

    void evaluateValidity();
};

// ======================================================
// GLOBAL INSTANCE
// ======================================================

extern INA226 ina226;

} // namespace Sensors
