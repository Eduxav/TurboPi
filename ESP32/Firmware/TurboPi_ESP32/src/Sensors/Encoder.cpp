
#include "Encoder.h"

// ======================================================
// TURBOPI - ESP32 S3
// QUADRATURE ENCODER IMPLEMENTATION
// Firmware V1.2
// ======================================================

namespace Sensors {

Encoder encoder;

// ======================================================
// 01 - QUADRATURE TRANSITION TABLE
// ======================================================

// Stored in RAM for interrupt access.

static DRAM_ATTR const int8_t QUAD_TABLE[16] = {

     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// ======================================================
// 02 - INITIALIZATION
// ======================================================

bool Encoder::begin() {

    if (initialized_) {
        return true;
    }

    if (!Config::ENABLE_ENCODERS) {

        data_.health.status =
            Shared::SensorStatus::SENSOR_DISABLED;

        Shared::encoders.write(data_);

        return false;
    }

    if (Config::CPR_L <= 0.0f ||
        Config::CPR_R <= 0.0f ||
        Config::WHEEL_DIAMETER_MM <= 0.0f) {

        data_.health.status =
            Shared::SensorStatus::FAULT;

        Shared::encoders.write(data_);

        return false;
    }

    // Configure with the robot stationary.

    pinMode(Pins::ENC_L_A, INPUT_PULLUP);
    pinMode(Pins::ENC_L_B, INPUT_PULLUP);

    pinMode(Pins::ENC_R_A, INPUT_PULLUP);
    pinMode(Pins::ENC_R_B, INPUT_PULLUP);

    // Read initial quadrature states.

    leftISR_.previous_ab =

        (digitalRead(Pins::ENC_L_A) << 1) |
         digitalRead(Pins::ENC_L_B);

    rightISR_.previous_ab =

        (digitalRead(Pins::ENC_R_A) << 1) |
         digitalRead(Pins::ENC_R_B);

    lastUpdateUs_ = micros();

    // Interrupts on both edges of both channels.

    attachInterruptArg(
        Pins::ENC_L_A,
        isrLeft,
        this,
        CHANGE
    );

    attachInterruptArg(
        Pins::ENC_L_B,
        isrLeft,
        this,
        CHANGE
    );

    attachInterruptArg(
        Pins::ENC_R_A,
        isrRight,
        this,
        CHANGE
    );

    attachInterruptArg(
        Pins::ENC_R_B,
        isrRight,
        this,
        CHANGE
    );

    initialized_ = true;

    data_.health.status =
        Shared::SensorStatus::NOT_INITIALIZED;

    data_.health.calibrated =
        Config::ENCODER_CALIBRATED;

    data_.calibrated =
        Config::ENCODER_CALIBRATED;

    Shared::encoders.write(data_);

    return true;
}

bool Encoder::isInitialized() const {

    return initialized_;
}

// ======================================================
// 03 - LEFT INTERRUPT
// ======================================================

void IRAM_ATTR Encoder::isrLeft(void* arg) {

    Encoder* self =
        static_cast<Encoder*>(arg);

    self->handleISR(

        self->leftISR_,

        static_cast<gpio_num_t>(
            Pins::ENC_L_A
        ),

        static_cast<gpio_num_t>(
            Pins::ENC_L_B
        )
    );
}

// ======================================================
// 04 - RIGHT INTERRUPT
// ======================================================

void IRAM_ATTR Encoder::isrRight(void* arg) {

    Encoder* self =
        static_cast<Encoder*>(arg);

    self->handleISR(

        self->rightISR_,

        static_cast<gpio_num_t>(
            Pins::ENC_R_A
        ),

        static_cast<gpio_num_t>(
            Pins::ENC_R_B
        )
    );
}

// ======================================================
// 05 - QUADRATURE INTERRUPT PROCESSING
// ======================================================

void IRAM_ATTR Encoder::handleISR(

    ISRData& enc,

    gpio_num_t pinA,

    gpio_num_t pinB

) {

    portENTER_CRITICAL_ISR(&mux_);

    uint8_t currentAB =

        (gpio_get_level(pinA) << 1) |
         gpio_get_level(pinB);

    uint8_t previousAB =
        enc.previous_ab;

    uint8_t index =

        (previousAB << 2) |
         currentAB;

    int8_t step = QUAD_TABLE[index];

    if (step != 0) {

        enc.count += step;

        enc.absolute_count++;

        enc.last_pulse_us = micros();

    } else if (currentAB != previousAB) {

        // Both bits changed simultaneously.
        // Possible noise or missed transition.

        enc.invalid_transitions++;
    }

    enc.previous_ab = currentAB;

    portEXIT_CRITICAL_ISR(&mux_);
}

// ======================================================
// 06 - ATOMIC RAW SNAPSHOT
// ======================================================

void Encoder::readRaw(

    RawSnapshot& left,

    RawSnapshot& right

) {

    portENTER_CRITICAL(&mux_);

    left.count =
        leftISR_.count;

    left.absolute_count =
        leftISR_.absolute_count;

    left.invalid_transitions =
        leftISR_.invalid_transitions;

    left.last_pulse_us =
        leftISR_.last_pulse_us;

    right.count =
        rightISR_.count;

    right.absolute_count =
        rightISR_.absolute_count;

    right.invalid_transitions =
        rightISR_.invalid_transitions;

    right.last_pulse_us =
        rightISR_.last_pulse_us;

    portEXIT_CRITICAL(&mux_);
}

// ======================================================
// 07 - LOW PASS FILTER
// ======================================================

float Encoder::lowPass(

    float input,

    float previous,

    float dt,

    float tau

) {

    if (tau <= 0.0f) {
        return input;
    }

    float alpha = dt / (tau + dt);

    return previous +
           alpha * (input - previous);
}

// ======================================================
// 08 - WHEEL PROCESSING
// ======================================================

void Encoder::processWheel(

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

) {

    int64_t correctedCount =
        raw.count * direction;

    int64_t delta =
        correctedCount - previousCount;

    uint64_t absoluteDelta =
        raw.absolute_count - previousAbsolute;

    previousCount = correctedCount;

    previousAbsolute = raw.absolute_count;

    float metersPerCount =

        Config::WHEEL_CIRCUMFERENCE_M /
        cpr;

    // ==================================================
    // COUNTS AND DISTANCE
    // ==================================================

    wheel.count = correctedCount;

    wheel.delta = delta;

    wheel.distance_m =

        static_cast<float>(correctedCount) *
        metersPerCount;

    wheel.delta_distance_m =

        static_cast<float>(delta) *
        metersPerCount;

    wheel.total_distance_m +=

        static_cast<float>(absoluteDelta) *
        metersPerCount;

    wheel.invalid_transition_count =
        raw.invalid_transitions;

    // ==================================================
    // SAMPLE TIMING VALIDATION
    // ==================================================

    if (!timingValid) {

        wheel.rpm = NAN;
        wheel.rpm_filtered = NAN;

        wheel.velocity_mps = NAN;
        wheel.velocity_filtered_mps = NAN;

        wheel.acceleration_mps2 = NAN;

        wheel.direction = 0;
        wheel.moving = false;
        wheel.valid = false;

        return;
    }

    // ==================================================
    // RPM
    // ==================================================

    wheel.rpm =

        (static_cast<float>(delta) /
         cpr) * (60.0f / dt);

    if (!isfinite(wheel.rpm_filtered)) {

        wheel.rpm_filtered = wheel.rpm;

    } else {

        wheel.rpm_filtered = lowPass(

            wheel.rpm,

            wheel.rpm_filtered,

            dt,

            Config::ENCODER_FILTER_TAU_S
        );
    }

    // ==================================================
    // LINEAR VELOCITY
    // ==================================================

    float previousVelocity =
        wheel.velocity_filtered_mps;

    wheel.velocity_mps =

        wheel.delta_distance_m / dt;

    if (!isfinite(previousVelocity)) {

        wheel.velocity_filtered_mps =
            wheel.velocity_mps;

        wheel.acceleration_mps2 = NAN;

    } else {

        wheel.velocity_filtered_mps = lowPass(

            wheel.velocity_mps,

            previousVelocity,

            dt,

            Config::ENCODER_FILTER_TAU_S
        );

        wheel.acceleration_mps2 =

            (wheel.velocity_filtered_mps -
             previousVelocity) / dt;
    }

    // ==================================================
    // LAST PULSE AND STATIONARY DETECTION
    // ==================================================

    if (absoluteDelta > 0) {

        uint32_t pulseAgeUs =

            nowUs - raw.last_pulse_us;

        wheel.last_pulse_ms =

            nowMs - pulseAgeUs / 1000;
    }

    bool recentPulse =

        raw.absolute_count > 0 &&

        (nowMs - wheel.last_pulse_ms) <
        Config::ENCODER_TIMEOUT_MS;

    if (!recentPulse && delta == 0) {

        wheel.rpm = 0.0f;
        wheel.rpm_filtered = 0.0f;

        wheel.velocity_mps = 0.0f;
        wheel.velocity_filtered_mps = 0.0f;

        if (isfinite(previousVelocity)) {

            wheel.acceleration_mps2 =

                -previousVelocity / dt;
        }

        wheel.direction = 0;

        wheel.moving = false;

    } else {

        float velocity =
            wheel.velocity_filtered_mps;

        wheel.moving = recentPulse;

        if (velocity > 0.0001f) {

            wheel.direction = 1;

        } else if (velocity < -0.0001f) {

            wheel.direction = -1;

        } else {

            wheel.direction = 0;
        }
    }

    // Stall detection requires motor commands.
    // Not available in this module yet.

    wheel.suspected_stall = false;

    wheel.valid = true;
}

// ======================================================
// 09 - MAIN ENCODER UPDATE
// ======================================================

void Encoder::update() {

    if (!initialized_) {
        return;
    }

    uint32_t nowUs = micros();

    uint32_t elapsedUs =
        nowUs - lastUpdateUs_;

    if (elapsedUs <
        Config::ENCODER_PERIOD_MS * 1000UL) {

        return;
    }

    lastUpdateUs_ = nowUs;

    RawSnapshot left;
    RawSnapshot right;

    readRaw(left, right);

    nowUs = micros();

    uint32_t nowMs = millis();

    float dt =
        elapsedUs * 0.000001f;

    bool timingValid =

        elapsedUs <=
        Config::ENCODER_TIMEOUT_MS * 1000UL;

    // Save previous diagnostic counters.

    uint32_t previousInvalidL =
        data_.left.invalid_transition_count;

    uint32_t previousInvalidR =
        data_.right.invalid_transition_count;

    // Process left wheel.

    processWheel(

        data_.left,

        left,

        previousCountL_,

        previousAbsoluteL_,

        Config::CPR_L,

        Config::DIR_L,

        dt,

        nowUs,

        nowMs,

        timingValid
    );

    // Process right wheel.

    processWheel(

        data_.right,

        right,

        previousCountR_,

        previousAbsoluteR_,

        Config::CPR_R,

        Config::DIR_R,

        dt,

        nowUs,

        nowMs,

        timingValid
    );

    // ==================================================
    // SENSOR DIAGNOSTICS
    // ==================================================

    uint32_t invalidL =

        left.invalid_transitions -
        previousInvalidL;

    uint32_t invalidR =

        right.invalid_transitions -
        previousInvalidR;

    bool transitionError =

        invalidL > 0 || invalidR > 0;

    data_.sample_dt_s = dt;

    data_.health.timestamp_ms = nowMs;

    data_.health.sequence++;

    data_.health.valid =

        timingValid && !transitionError;

    data_.health.calibrated =

        Config::ENCODER_CALIBRATED;

    if (!timingValid) {

        data_.health.status =
            Shared::SensorStatus::TIMEOUT;

        data_.health.error_count++;

        data_.health.consecutive_errors++;

        data_.health.last_error_ms = nowMs;

    } else if (transitionError) {

        data_.health.status =
            Shared::SensorStatus::DEGRADED;

        data_.health.error_count +=
            invalidL + invalidR;

        data_.health.consecutive_errors++;

        data_.health.last_error_ms = nowMs;

    } else {

        data_.health.status =
            Shared::SensorStatus::OK;

        data_.health.consecutive_errors = 0;
    }

    if (invalidL > 0) {

        data_.left.valid = false;
    }

    if (invalidR > 0) {

        data_.right.valid = false;
    }

    // ==================================================
    // PUBLISH THREAD-SAFE DATA
    // ==================================================

    Shared::encoders.write(data_);
}

// ======================================================
// END OF ENCODER MODULE
// ======================================================

} // namespace Sensors
