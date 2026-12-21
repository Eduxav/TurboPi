
#pragma once

#include <Arduino.h>
#include <Wire.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "../Config/SystemConfig.h"
#include "../Config/PinConfig.h"

// ======================================================
// TURBOPI - ESP32 S3
// I2C BUS MANAGER
// Firmware V1.2
// ======================================================

namespace Sensors {

// ======================================================
// 01 - TRANSACTION STATUS
// ======================================================

enum class I2CStatus : uint8_t {

    OK = 0,
    NOT_INITIALIZED,
    INVALID_ARGUMENT,
    MUTEX_TIMEOUT,
    BUFFER_ERROR,
    ADDRESS_NACK,
    DATA_NACK,
    BUS_ERROR,
    BUS_TIMEOUT,
    SHORT_READ
};

// ======================================================
// 02 - DIAGNOSTIC STATISTICS
// ======================================================

struct I2CStatistics {

    bool initialized = false;

    uint32_t transaction_count = 0;
    uint32_t success_count = 0;
    uint32_t error_count = 0;

    uint32_t mutex_timeout_count = 0;
    uint32_t bus_timeout_count = 0;

    uint32_t nack_count = 0;
    uint32_t short_read_count = 0;

    uint32_t consecutive_errors = 0;

    uint32_t recovery_count = 0;

    uint32_t last_success_ms = 0;
    uint32_t last_error_ms = 0;
    uint32_t last_recovery_ms = 0;

    uint32_t last_transaction_us = 0;
    uint32_t max_transaction_us = 0;

    uint8_t last_error_address = 0;

    I2CStatus last_status =
        I2CStatus::NOT_INITIALIZED;
};

// ======================================================
// 03 - I2C MANAGER
// ======================================================

class I2CManager {

public:

    I2CManager() = default;

    I2CManager(const I2CManager&) = delete;

    I2CManager& operator=(const I2CManager&) = delete;

    // Initialization

    bool begin();

    bool isInitialized();

    // Device detection

    I2CStatus probe(uint8_t address);

    // Register access

    I2CStatus readRegister(
        uint8_t address,
        uint8_t reg,
        uint8_t* buffer,
        size_t length,
        bool stopBetween = true
    );

    I2CStatus writeRegister(
        uint8_t address,
        uint8_t reg,
        const uint8_t* buffer,
        size_t length
    );

    // 16-bit big-endian registers

    I2CStatus readU16BE(
        uint8_t address,
        uint8_t reg,
        uint16_t& value
    );

    I2CStatus readS16BE(
        uint8_t address,
        uint8_t reg,
        int16_t& value
    );

    I2CStatus writeU16BE(
        uint8_t address,
        uint8_t reg,
        uint16_t value
    );

    // Raw access for packet-based sensors

    I2CStatus readRaw(
        uint8_t address,
        uint8_t* buffer,
        size_t length
    );

    I2CStatus writeRaw(
        uint8_t address,
        const uint8_t* buffer,
        size_t length
    );

    // External library integration
    // Protect an entire synchronous library operation.

    I2CStatus executeLocked(
        uint8_t address,
        I2CStatus (*operation)(TwoWire&, void*),
        void* context
    );

    // Diagnostics

    I2CStatistics getStatistics();

    bool recoveryRecommended();

    // Coordinated bus reinitialization

    bool recoverBus();

private:

    SemaphoreHandle_t mutex_ = nullptr;

    portMUX_TYPE statsMux_ =
        portMUX_INITIALIZER_UNLOCKED;

    I2CStatistics stats_{};

    bool acquire();

    void release();

    bool validAddress(uint8_t address);

    void setInitialized(bool initialized);

    I2CStatus decodeWireError(uint8_t error);

    void recordResult(
        uint8_t address,
        I2CStatus status,
        uint32_t elapsedUs
    );

    I2CStatus readBytesLocked(
        uint8_t address,
        uint8_t* buffer,
        size_t length
    );

    bool configureBusLocked();
};

// ======================================================
// 04 - GLOBAL INSTANCE
// ======================================================

extern I2CManager i2c;

} // namespace Sensors
 