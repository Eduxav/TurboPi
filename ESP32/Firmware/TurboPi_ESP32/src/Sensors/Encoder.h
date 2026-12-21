
#pragma once

#include <Arduino.h>
#include <driver/gpio.h>

#include "../Config/SystemConfig.h"
#include "../Config/PinConfig.h"
#include "../Config/SharedData.h"

// ======================================================
// TURBOPI - ESP32 S3
// QUADRATURE ENCODER
// Firmware V1.2
// ======================================================

namespace Sensors {

class Encoder {

public:

    Encoder() = default;

    Encoder(const Encoder&) = delete;
    Encoder& operator=(const Encoder&) = delete;

    bool begin();

    void update();

    bool isInitialized() const;

private:

    // ==================================================
    // INTERRUPT DATA
    // ==================================================

    struct ISRData {

        volatile int64_t count = 0;

        volatile uint64_t absolute_count = 0;

        volatile uint8_t previous_ab = 0;

        volatile uint32_t invalid_transitions = 0;

        volatile uint32_t last_pulse_us = 0;
    };

    struct RawSnapshot {

        int64_t count = 0;

        uint64_t absolute_count = 0;

        uint32_t invalid_transitions = 0;

        uint32_t last_pulse_us = 0;
    };

    ISRData leftISR_;
    ISRData rightISR_;

    portMUX_TYPE mux_ =
        portMUX_INITIALIZER_UNLOCKED;

    // ==================================================
    // PROCESSING DATA
    // ==================================================

    Shared::EncoderData data_;

    bool initialized_ = false;

    uint32_t lastUpdateUs_ = 0;

    int64_t previousCountL_ = 0;
    int64_t previousCountR_ = 0;

    uint64_t previousAbsoluteL_ = 0;
    uint64_t previousAbsoluteR_ = 0;

    // ==================================================
    // INTERRUPT HANDLERS
    // ==================================================

    static void IRAM_ATTR isrLeft(void* arg);

    static void IRAM_ATTR isrRight(void* arg);

    void IRAM_ATTR handleISR(
        ISRData& encoder,
        gpio_num_t pinA,
        gpio_num_t pinB
    );

    // ==================================================
    // INTERNAL PROCESSING
    // ==================================================

    void readRaw(
        RawSnapshot& left,
        RawSnapshot& right
    );

    void processWheel(
        Shared::WheelData& wheel,
        const RawSnapshot& raw,
        int64_t& previousCount,
        uint64_t& previousAbsolute,
        float cpr,
        int8_t direction,
        float dt,
        uint32_t nowUs,
        uint32_t nowMs,
        bool timingValid
    );

    float lowPass(
        float input,
        float previous,
        float dt,
        float tau
    );
};

// ======================================================
// GLOBAL INSTANCE
// ======================================================

extern Encoder encoder;

} // namespace Sensors
