
#include "I2CManager.h"

// ======================================================
// TURBOPI - ESP32 S3
// I2C BUS MANAGER IMPLEMENTATION
// Firmware V1.2
// ======================================================

namespace Sensors {

I2CManager i2c;

// ======================================================
// 01 - INITIALIZATION
// ======================================================

bool I2CManager::begin() {

    // Call once from setup(), before creating tasks.

    if (mutex_ == nullptr) {

        mutex_ = xSemaphoreCreateMutex();

        if (mutex_ == nullptr) {
            return false;
        }
    }

    if (!acquire()) {
        return false;
    }

    bool ok = isInitialized();

    if (!ok) {
        ok = configureBusLocked();
        setInitialized(ok);
    }

    release();

    return ok;
}

bool I2CManager::configureBusLocked() {

    bool ok = Wire.begin(
        Pins::SDA_PIN,
        Pins::SCL_PIN,
        Config::I2C_CLOCK_HZ
    );

    if (!ok) {
        return false;
    }

    Wire.setTimeOut(
        Config::I2C_TIMEOUT_MS
    );

    return true;
}

void I2CManager::setInitialized(bool initialized) {

    portENTER_CRITICAL(&statsMux_);

    stats_.initialized = initialized;

    portEXIT_CRITICAL(&statsMux_);
}

bool I2CManager::isInitialized() {

    portENTER_CRITICAL(&statsMux_);

    bool initialized = stats_.initialized;

    portEXIT_CRITICAL(&statsMux_);

    return initialized;
}

// ======================================================
// 02 - MUTEX MANAGEMENT
// ======================================================

bool I2CManager::acquire() {

    if (mutex_ == nullptr) {
        return false;
    }

    TickType_t ticks = pdMS_TO_TICKS(
        Config::I2C_MUTEX_TIMEOUT_MS
    );

    if (ticks == 0) {
        ticks = 1;
    }

    return xSemaphoreTake(
        mutex_,
        ticks
    ) == pdTRUE;
}

void I2CManager::release() {

    if (mutex_ != nullptr) {
        xSemaphoreGive(mutex_);
    }
}

// ======================================================
// 03 - ADDRESS VALIDATION
// ======================================================

bool I2CManager::validAddress(uint8_t address) {

    return address >= 0x08 &&
           address <= 0x77;
}

// ======================================================
// 04 - WIRE ERROR DECODING
// ======================================================

I2CStatus I2CManager::decodeWireError(
    uint8_t error
) {

    switch (error) {

        case 0:
            return I2CStatus::OK;

        case 1:
            return I2CStatus::BUFFER_ERROR;

        case 2:
            return I2CStatus::ADDRESS_NACK;

        case 3:
            return I2CStatus::DATA_NACK;

        case 5:
            return I2CStatus::BUS_TIMEOUT;

        default:
            return I2CStatus::BUS_ERROR;
    }
}

// ======================================================
// 05 - DIAGNOSTIC RECORDING
// ======================================================

void I2CManager::recordResult(
    uint8_t address,
    I2CStatus status,
    uint32_t elapsedUs
) {

    uint32_t now = millis();

    portENTER_CRITICAL(&statsMux_);

    stats_.transaction_count++;

    stats_.last_status = status;

    stats_.last_transaction_us = elapsedUs;

    if (elapsedUs > stats_.max_transaction_us) {

        stats_.max_transaction_us = elapsedUs;
    }

    if (status == I2CStatus::OK) {

        stats_.success_count++;

        stats_.consecutive_errors = 0;

        stats_.last_success_ms = now;

    } else {

        stats_.error_count++;

        stats_.last_error_ms = now;

        stats_.last_error_address = address;

        switch (status) {

            case I2CStatus::MUTEX_TIMEOUT:

                stats_.mutex_timeout_count++;
                break;

            case I2CStatus::BUS_TIMEOUT:

                stats_.bus_timeout_count++;
                stats_.consecutive_errors++;
                break;

            case I2CStatus::BUS_ERROR:

                stats_.consecutive_errors++;
                break;

            case I2CStatus::ADDRESS_NACK:
            case I2CStatus::DATA_NACK:

                stats_.nack_count++;
                break;

            case I2CStatus::SHORT_READ:

                stats_.short_read_count++;
                break;

            default:
                break;
        }
    }

    portEXIT_CRITICAL(&statsMux_);
}

// ======================================================
// 06 - PROBE DEVICE
// ======================================================

I2CStatus I2CManager::probe(uint8_t address) {

    return executeLocked(
        address,

        [](TwoWire& bus, void* context) {

            uint8_t addr =
                *static_cast<uint8_t*>(context);

            bus.beginTransmission(addr);

            return i2c.decodeWireError(
                bus.endTransmission(true)
            );
        },

        &address
    );
}

// ======================================================
// 07 - EXCLUSIVE BUS OPERATION
// ======================================================

I2CStatus I2CManager::executeLocked(
    uint8_t address,
    I2CStatus (*operation)(TwoWire&, void*),
    void* context
) {

    uint32_t startUs = micros();

    if (!validAddress(address) ||
        operation == nullptr) {

        return I2CStatus::INVALID_ARGUMENT;
    }

    if (!isInitialized()) {

        return I2CStatus::NOT_INITIALIZED;
    }

    if (!acquire()) {

        recordResult(
            address,
            I2CStatus::MUTEX_TIMEOUT,
            micros() - startUs
        );

        return I2CStatus::MUTEX_TIMEOUT;
    }

    I2CStatus status;

    // Recheck after obtaining the mutex.

    if (!isInitialized()) {

        status = I2CStatus::NOT_INITIALIZED;

    } else {

        status = operation(Wire, context);
    }

    recordResult(
        address,
        status,
        micros() - startUs
    );

    release();

    return status;
}

// ======================================================
// 08 - READ BYTES - INTERNAL
// ======================================================

I2CStatus I2CManager::readBytesLocked(
    uint8_t address,
    uint8_t* buffer,
    size_t length
) {

    size_t received = Wire.requestFrom(
        address,
        length,
        true
    );

    if (received != length) {

        while (Wire.available()) {
            Wire.read();
        }

        return I2CStatus::SHORT_READ;
    }

    for (size_t i = 0; i < length; i++) {

        int value = Wire.read();

        if (value < 0) {
            return I2CStatus::SHORT_READ;
        }

        buffer[i] = static_cast<uint8_t>(value);
    }

    return I2CStatus::OK;
}

// ======================================================
// 09 - READ REGISTER
// ======================================================

I2CStatus I2CManager::readRegister(
    uint8_t address,
    uint8_t reg,
    uint8_t* buffer,
    size_t length,
    bool stopBetween
) {

    if (buffer == nullptr || length == 0) {

        return I2CStatus::INVALID_ARGUMENT;
    }

    struct Context {

        uint8_t address;
        uint8_t reg;
        uint8_t* buffer;
        size_t length;
        bool stopBetween;
    };

    Context ctx{
        address,
        reg,
        buffer,
        length,
        stopBetween
    };

    return executeLocked(
        address,

        [](TwoWire& bus, void* ptr) {

            Context& c =
                *static_cast<Context*>(ptr);

            bus.beginTransmission(c.address);

            if (bus.write(c.reg) != 1) {

                bus.endTransmission(true);

                return I2CStatus::BUFFER_ERROR;
            }

            I2CStatus status =
                i2c.decodeWireError(
                    bus.endTransmission(
                        c.stopBetween
                    )
                );

            if (status != I2CStatus::OK) {
                return status;
            }

            return i2c.readBytesLocked(
                c.address,
                c.buffer,
                c.length
            );
        },

        &ctx
    );
}

// ======================================================
// 10 - WRITE REGISTER
// ======================================================

I2CStatus I2CManager::writeRegister(
    uint8_t address,
    uint8_t reg,
    const uint8_t* buffer,
    size_t length
) {

    if (buffer == nullptr || length == 0) {

        return I2CStatus::INVALID_ARGUMENT;
    }

    struct Context {

        uint8_t address;
        uint8_t reg;
        const uint8_t* buffer;
        size_t length;
    };

    Context ctx{
        address,
        reg,
        buffer,
        length
    };

    return executeLocked(
        address,

        [](TwoWire& bus, void* ptr) {

            Context& c =
                *static_cast<Context*>(ptr);

            bus.beginTransmission(c.address);

            size_t written = bus.write(c.reg);

            written += bus.write(
                c.buffer,
                c.length
            );

            uint8_t error =
                bus.endTransmission(true);

            if (written != c.length + 1) {

                return I2CStatus::BUFFER_ERROR;
            }

            return i2c.decodeWireError(error);
        },

        &ctx
    );
}

// ======================================================
// 11 - READ 16-BIT UNSIGNED
// ======================================================

I2CStatus I2CManager::readU16BE(
    uint8_t address,
    uint8_t reg,
    uint16_t& value
) {

    uint8_t buffer[2];

    I2CStatus status = readRegister(
        address,
        reg,
        buffer,
        sizeof(buffer),
        true
    );

    if (status == I2CStatus::OK) {

        value =
            (static_cast<uint16_t>(buffer[0]) << 8)
            | buffer[1];
    }

    return status;
}

// ======================================================
// 12 - READ 16-BIT SIGNED
// ======================================================

I2CStatus I2CManager::readS16BE(
    uint8_t address,
    uint8_t reg,
    int16_t& value
) {

    uint16_t raw = 0;

    I2CStatus status = readU16BE(
        address,
        reg,
        raw
    );

    if (status == I2CStatus::OK) {

        int32_t signedValue = raw;

        if (raw & 0x8000) {

            signedValue -= 65536;
        }

        value = static_cast<int16_t>(
            signedValue
        );
    }

    return status;
}

// ======================================================
// 13 - WRITE 16-BIT UNSIGNED
// ======================================================

I2CStatus I2CManager::writeU16BE(
    uint8_t address,
    uint8_t reg,
    uint16_t value
) {

    uint8_t buffer[2] = {

        static_cast<uint8_t>(value >> 8),

        static_cast<uint8_t>(value & 0xFF)
    };

    return writeRegister(
        address,
        reg,
        buffer,
        sizeof(buffer)
    );
}

// ======================================================
// 14 - RAW READ
// ======================================================

I2CStatus I2CManager::readRaw(
    uint8_t address,
    uint8_t* buffer,
    size_t length
) {

    if (buffer == nullptr || length == 0) {

        return I2CStatus::INVALID_ARGUMENT;
    }

    struct Context {

        uint8_t address;
        uint8_t* buffer;
        size_t length;
    };

    Context ctx{
        address,
        buffer,
        length
    };

    return executeLocked(
        address,

        [](TwoWire&, void* ptr) {

            Context& c =
                *static_cast<Context*>(ptr);

            return i2c.readBytesLocked(
                c.address,
                c.buffer,
                c.length
            );
        },

        &ctx
    );
}

// ======================================================
// 15 - RAW WRITE
// ======================================================

I2CStatus I2CManager::writeRaw(
    uint8_t address,
    const uint8_t* buffer,
    size_t length
) {

    if (buffer == nullptr || length == 0) {

        return I2CStatus::INVALID_ARGUMENT;
    }

    struct Context {

        uint8_t address;
        const uint8_t* buffer;
        size_t length;
    };

    Context ctx{
        address,
        buffer,
        length
    };

    return executeLocked(
        address,

        [](TwoWire& bus, void* ptr) {

            Context& c =
                *static_cast<Context*>(ptr);

            bus.beginTransmission(c.address);

            size_t written = bus.write(
                c.buffer,
                c.length
            );

            uint8_t error =
                bus.endTransmission(true);

            if (written != c.length) {

                return I2CStatus::BUFFER_ERROR;
            }

            return i2c.decodeWireError(error);
        },

        &ctx
    );
}

// ======================================================
// 16 - STATISTICS
// ======================================================

I2CStatistics I2CManager::getStatistics() {

    I2CStatistics copy;

    portENTER_CRITICAL(&statsMux_);

    copy = stats_;

    portEXIT_CRITICAL(&statsMux_);

    return copy;
}

// ======================================================
// 17 - RECOVERY RECOMMENDATION
// ======================================================

bool I2CManager::recoveryRecommended() {

    I2CStatistics s = getStatistics();

    return
        s.consecutive_errors >=
        Config::I2C_MAX_CONSECUTIVE_ERRORS;
}

// ======================================================
// 18 - COORDINATED BUS RECOVERY
// ======================================================

bool I2CManager::recoverBus() {

    // Call only from the coordinated recovery manager.
    // Sensor tasks must be paused before recovery.

    if (!acquire()) {
        return false;
    }

    uint32_t now = millis();

    I2CStatistics previous =
        getStatistics();

    if (previous.recovery_count > 0 &&
        now - previous.last_recovery_ms <
        Config::I2C_RECOVERY_COOLDOWN_MS) {

        release();

        return false;
    }

    setInitialized(false);

    Wire.end();

    bool ok = configureBusLocked();

    portENTER_CRITICAL(&statsMux_);

    stats_.initialized = ok;

    stats_.recovery_count++;

    stats_.last_recovery_ms = now;

    if (ok) {

        stats_.consecutive_errors = 0;
    }

    portEXIT_CRITICAL(&statsMux_);

    release();

    return ok;
}

// ======================================================
// END OF I2C MANAGER
// ======================================================

} // namespace Sensors
