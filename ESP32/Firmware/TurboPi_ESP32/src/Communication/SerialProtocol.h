
#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>

#include "../Config/SystemConfig.h"
#include "../Config/SharedData.h"
#include "../Safety/CollisionDetector.h"

// ======================================================
// TURBOPI - ESP32 S3
// USB SERIAL PROTOCOL
// Firmware V1.2
// ======================================================

namespace Communication {

class SerialProtocol {

public:

    SerialProtocol() = default;

    bool begin();

    void update();

    bool isInitialized() const;

private:

    Shared::CommunicationData data_{};

    bool initialized_ = false;

    uint32_t packetId_ = 0;

    uint32_t lastFastTxMs_ = 0;
    uint32_t lastEnergyTxMs_ = 0;
    uint32_t lastDiagTxMs_ = 0;

    uint32_t frequencyStartMs_ = 0;
    uint32_t frequencyStartCount_ = 0;

    char rxBuffer_[Config::USB_RX_BUFFER_SIZE]{};

    size_t rxLength_ = 0;

    bool rxOverflow_ = false;

    uint32_t rxFrameStartMs_ = 0;

    char txBuffer_[Config::USB_TX_BUFFER_SIZE]{};

    size_t txLength_ = 0;
    size_t txOffset_ = 0;

    bool formatError_ = false;
    bool needsResync_ = false;
    uint32_t lastTxProgressMs_ = 0;
    bool pendingFast_ = false;
    bool haveFastBase_ = false;
    int64_t pendingCountL_ = 0, pendingCountR_ = 0;
    int64_t lastCountL_ = 0, lastCountR_ = 0;
    uint32_t pendingEncMs_ = 0, lastEncMs_ = 0;

    // ==================================================
    // RX PROCESSING
    // ==================================================

    void processRX(uint32_t nowMs);

    void processCommand(
        const char* command,
        uint32_t nowMs
    );

    bool parseUInt32(
        const char* input,
        uint32_t& value
    ) const;

    void updateConnection(
        uint32_t nowMs
    );

    // ==================================================
    // TX BUFFER MANAGEMENT
    // ==================================================

    void resetTX();

    bool append(
        const char* format,
        ...
    );

    void appendFloat(
        const char* key,
        float value,
        uint8_t precision = 3
    );

    void appendBool(
        const char* key,
        bool value
    );

    void beginPacket(
        const char* type,
        uint32_t nowMs
    );

    bool finishPacket();

    void flushTX();

    bool txBusy() const;

    // ==================================================
    // TELEMETRY
    // ==================================================

    void buildFastPacket(
        uint32_t nowMs
    );

    void buildEnergyPacket(
        uint32_t nowMs
    );

    void buildDiagnosticsPacket(
        uint32_t nowMs
    );

    void updateStatistics(
        uint32_t nowMs
    );

    void publish();
};

extern SerialProtocol serialProtocol;

} // namespace Communication
