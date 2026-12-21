
#pragma once

#include <Arduino.h>
#include <stdint.h>

#include "../Config/SystemConfig.h"
#include "../Config/PinConfig.h"
#include "../Config/SharedData.h"

// ======================================================
// TURBOPI - ESP32 S3
// COLLISION DETECTOR
// Firmware V1.2
// ======================================================

namespace Safety {

class CollisionDetector {

public:

    CollisionDetector() = default;

    CollisionDetector(const CollisionDetector&) = delete;

    CollisionDetector& operator=(
        const CollisionDetector&
    ) = delete;

    // Initialization - call from setup()

    bool begin();

    bool isInitialized() const;

    // Periodic acquisition - SafetyTask

    void update();

    // Called by the USB communication task.
    // ACK processing occurs inside SafetyTask.

    void acknowledgeCollision(
        uint32_t eventId
    );

private:

    // ==================================================
    // DEBOUNCE INTERNAL DATA
    // ==================================================

    struct DebounceData {

        bool candidate_pressed = false;

        bool initialized = false;

        uint32_t candidate_since_ms = 0;
    };

    DebounceData debounceL_;
    DebounceData debounceR_;

    // ==================================================
    // COLLISION PROCESSING DATA
    // ==================================================

    Shared::SafetyData data_{};

    bool initialized_ = false;

    bool collisionInProgress_ = false;

    bool bothCounted_ = false;

    uint32_t collisionStartMs_ = 0;

    uint32_t lastUpdateMs_ = 0;

    // ==================================================
    // THREAD-SAFE ACK MAILBOX
    // ==================================================

    portMUX_TYPE ackMux_ =
        portMUX_INITIALIZER_UNLOCKED;

    bool ackPending_ = false;

    uint32_t pendingAckId_ = 0;

    // ==================================================
    // INTERNAL FUNCTIONS
    // ==================================================

    bool readSwitch(int8_t pin);

    void initializeSwitch(
        Shared::SwitchData& sw,
        DebounceData& debounce,
        int8_t pin,
        uint32_t nowMs
    );

    void updateSwitch(
        Shared::SwitchData& sw,
        DebounceData& debounce,
        int8_t pin,
        uint32_t nowMs
    );

    Config::BumpState calculateBumpState(
        bool left,
        bool right
    );

    void updateCollision(
        uint32_t nowMs
    );

    void processAcknowledgement();

    void updateDiagnostics(
        uint32_t nowMs,
        bool timingValid
    );

    void publish(
        uint32_t nowMs
    );
};

// ======================================================
// GLOBAL INSTANCE
// ======================================================

extern CollisionDetector collisionDetector;

} // namespace Safety
