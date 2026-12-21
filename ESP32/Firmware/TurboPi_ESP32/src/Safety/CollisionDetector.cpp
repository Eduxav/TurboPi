
#include "CollisionDetector.h"

// ======================================================
// TURBOPI - ESP32 S3
// COLLISION DETECTOR IMPLEMENTATION
// Firmware V1.2
// ======================================================

namespace Safety {

CollisionDetector collisionDetector;

// ======================================================
// 01 - INITIALIZATION
// ======================================================

bool CollisionDetector::begin() {

    if (initialized_) {
        return true;
    }

    if (!Config::ENABLE_SWITCHES) {

        data_.health.status =
            Shared::SensorStatus::SENSOR_DISABLED;

        data_.health.valid = false;

        data_.stop_requested =
            Config::REQUIRE_VALID_SAFETY;

        Shared::safety.write(data_);

        return false;
    }

    // Active LOW switches use internal pull-up.

    if (Config::SWITCH_ACTIVE_LOW) {

        pinMode(Pins::SW_L, INPUT_PULLUP);
        pinMode(Pins::SW_R, INPUT_PULLUP);

    } else {

        pinMode(Pins::SW_L, INPUT_PULLDOWN);
        pinMode(Pins::SW_R, INPUT_PULLDOWN);
    }

    uint32_t nowMs = millis();

    initializeSwitch(
        data_.left,
        debounceL_,
        Pins::SW_L,
        nowMs
    );

    initializeSwitch(
        data_.right,
        debounceR_,
        Pins::SW_R,
        nowMs
    );

    data_.health.status =
        Shared::SensorStatus::NOT_INITIALIZED;

    data_.health.valid = false;

    // Keep stop requested until both inputs
    // have completed their initial debounce.

    data_.stop_requested = true;

    lastUpdateMs_ = nowMs;

    initialized_ = true;

    publish(nowMs);

    return true;
}

bool CollisionDetector::isInitialized() const {

    return initialized_;
}

// ======================================================
// 02 - RAW SWITCH ACQUISITION
// ======================================================

bool CollisionDetector::readSwitch(
    int8_t pin
) {

    int level = digitalRead(pin);

    if (Config::SWITCH_ACTIVE_LOW) {

        return level == LOW;
    }

    return level == HIGH;
}

// ======================================================
// 03 - SWITCH INITIALIZATION
// ======================================================

void CollisionDetector::initializeSwitch(

    Shared::SwitchData& sw,

    DebounceData& debounce,

    int8_t pin,

    uint32_t nowMs

) {

    bool raw = readSwitch(pin);

    sw.raw_pressed = raw;

    sw.pressed = false;

    sw.valid = false;

    debounce.candidate_pressed = raw;

    debounce.candidate_since_ms = nowMs;

    debounce.initialized = false;
}

// ======================================================
// 04 - SWITCH DEBOUNCE
// ======================================================

void CollisionDetector::updateSwitch(

    Shared::SwitchData& sw,

    DebounceData& debounce,

    int8_t pin,

    uint32_t nowMs

) {

    bool raw = readSwitch(pin);

    sw.raw_pressed = raw;

    // Restart debounce timer when input changes.

    if (raw != debounce.candidate_pressed) {

        debounce.candidate_pressed = raw;

        debounce.candidate_since_ms = nowMs;
    }

    uint32_t stableTime =

        nowMs -
        debounce.candidate_since_ms;

    if (stableTime >= Config::DEBOUNCE_MS) {

        bool newState =
            debounce.candidate_pressed;

        // First valid sample.

        if (!debounce.initialized) {

            debounce.initialized = true;

            sw.valid = true;

            sw.pressed = newState;

            if (newState) {

                sw.press_count++;

                sw.last_press_ms = nowMs;
            }

        } else if (newState != sw.pressed) {

            sw.pressed = newState;

            if (newState) {

                // Rising logical edge:
                // switch pressed.

                sw.press_count++;

                sw.last_press_ms = nowMs;

            } else {

                // Falling logical edge:
                // switch released.

                sw.release_count++;

                sw.last_release_ms = nowMs;

                uint32_t duration =

                    nowMs -
                    sw.last_press_ms;

                if (duration >
                    sw.max_pressed_duration_ms) {

                    sw.max_pressed_duration_ms =
                        duration;
                }
            }
        }
    }

    // ==================================================
    // PRESS DURATION
    // ==================================================

    if (sw.valid && sw.pressed) {

        sw.pressed_duration_ms =

            nowMs - sw.last_press_ms;

        if (sw.pressed_duration_ms >
            sw.max_pressed_duration_ms) {

            sw.max_pressed_duration_ms =
                sw.pressed_duration_ms;
        }

    } else {

        sw.pressed_duration_ms = 0;
    }

    // A long press indicates a possible stuck switch.
    // It may also be a real sustained collision.

    sw.stuck =

        sw.valid &&

        sw.pressed &&

        sw.pressed_duration_ms >=
        Config::SWITCH_STUCK_MS;
}

// ======================================================
// 05 - BUMP STATE CLASSIFICATION
// ======================================================

Config::BumpState
CollisionDetector::calculateBumpState(

    bool left,

    bool right

) {

    uint8_t state = 0;

    if (right) {
        state |= 0x01;
    }

    if (left) {
        state |= 0x02;
    }

    return static_cast<Config::BumpState>(
        state
    );
}

// ======================================================
// 06 - COLLISION PROCESSING
// ======================================================

void CollisionDetector::updateCollision(
    uint32_t nowMs
) {

    Config::BumpState previousState =
        data_.bump_state;

    Config::BumpState currentState =

        calculateBumpState(

            data_.left.valid &&
            data_.left.pressed,

            data_.right.valid &&
            data_.right.pressed
        );

    data_.bump_state = currentState;

    data_.collision_active =

        currentState !=
        Config::BumpState::NONE;

    // ==================================================
    // INDIVIDUAL SWITCH COUNTERS
    // ==================================================

    data_.collision_count_l =
        data_.left.press_count;

    data_.collision_count_r =
        data_.right.press_count;

    // ==================================================
    // COLLISION EVENT START
    // ==================================================

    if (data_.collision_active &&
        !collisionInProgress_) {

        collisionInProgress_ = true;

        collisionStartMs_ = nowMs;

        bothCounted_ = false;

        data_.collision_count++;

        data_.last_collision_ms = nowMs;
    }

    // ==================================================
    // ACTIVE COLLISION
    // ==================================================

    if (data_.collision_active) {

        data_.collision_duration_ms =

            nowMs - collisionStartMs_;

        if (currentState ==
            Config::BumpState::BOTH &&
            !bothCounted_) {

            data_.collision_count_both++;

            bothCounted_ = true;
        }

        // ==============================================
        // COLLISION EVENT LATCH
        // ==============================================

        if (currentState != previousState) {

            uint8_t previousBits =

                static_cast<uint8_t>(
                    previousState
                );

            uint8_t currentBits =

                static_cast<uint8_t>(
                    currentState
                );

            uint8_t newPressBits =

                currentBits & ~previousBits;

            // Generate a new event when a switch
            // becomes pressed.

            if (newPressBits != 0) {

                data_.collision_event_id++;

                // Reserve zero for no event.

                if (data_.collision_event_id == 0) {

                    data_.collision_event_id = 1;
                }

                data_.last_collision_ms = nowMs;

                if (Config::COLLISION_LATCH_ENABLED) {

                    uint8_t latchedBits =

                        static_cast<uint8_t>(
                            data_.latched_bump_state
                        );

                    latchedBits |= currentBits;

                    data_.latched_bump_state =

                        static_cast<Config::BumpState>(
                            latchedBits
                        );

                    data_.collision_latched = true;
                }
            }
        }

    } else {

        // ==============================================
        // COLLISION END
        // ==============================================

        if (collisionInProgress_) {

            data_.collision_duration_ms =

                nowMs - collisionStartMs_;

            collisionInProgress_ = false;
        }

        // Optional automatic clearing.

        if (!Config::COLLISION_REQUIRE_ACK) {

            data_.collision_latched = false;

            data_.latched_bump_state =
                Config::BumpState::NONE;
        }
    }
}

// ======================================================
// 07 - ACKNOWLEDGEMENT MAILBOX
// ======================================================

void CollisionDetector::acknowledgeCollision(
    uint32_t eventId
) {

    // Called by CommunicationTask.
    // Never modify SafetyData from this task.

    if (eventId == 0) {
        return;
    }

    portENTER_CRITICAL(&ackMux_);

    pendingAckId_ = eventId;

    ackPending_ = true;

    portEXIT_CRITICAL(&ackMux_);
}

// ======================================================
// 08 - PROCESS ACKNOWLEDGEMENT
// ======================================================

void CollisionDetector::processAcknowledgement() {

    bool pending = false;

    uint32_t eventId = 0;

    portENTER_CRITICAL(&ackMux_);

    if (ackPending_) {

        pending = true;

        eventId = pendingAckId_;

        ackPending_ = false;
    }

    portEXIT_CRITICAL(&ackMux_);

    // Accept only the latest collision event.

    if (pending &&

        eventId == data_.collision_event_id &&

        eventId != 0) {

        data_.acknowledged_event_id =
            eventId;
    }

    // Do not clear an active physical collision.
    // Clear only after release and valid ACK.

    if (data_.collision_latched &&

        !data_.collision_active &&

        data_.acknowledged_event_id ==
        data_.collision_event_id &&

        data_.collision_event_id != 0) {

        data_.collision_latched = false;

        data_.latched_bump_state =
            Config::BumpState::NONE;
    }
}

// ======================================================
// 09 - SENSOR DIAGNOSTICS
// ======================================================

void CollisionDetector::updateDiagnostics(

    uint32_t nowMs,

    bool timingValid

) {

    bool inputsValid =

        data_.left.valid &&
        data_.right.valid;

    bool suspectedStuck =

        data_.left.stuck ||
        data_.right.stuck;

    Shared::SensorStatus previousStatus =
        data_.health.status;

    data_.health.valid =

        inputsValid && timingValid;

    // GPIO readings are not a full electrical
    // integrity test of the switch wiring.

    data_.health.calibrated = false;

    if (!timingValid) {

        data_.health.status =
            Shared::SensorStatus::TIMEOUT;

    } else if (!inputsValid) {

        data_.health.status =
            Shared::SensorStatus::NOT_INITIALIZED;

    } else if (suspectedStuck) {

        data_.health.status =
            Shared::SensorStatus::DEGRADED;

    } else {

        data_.health.status =
            Shared::SensorStatus::OK;
    }

    bool fault =

        !timingValid ||
        suspectedStuck;

    if (fault) {

        if (previousStatus !=
            data_.health.status) {

            data_.health.error_count++;
        }

        if (data_.health.consecutive_errors <
            UINT32_MAX) {

            data_.health.consecutive_errors++;
        }

        data_.health.last_error_ms = nowMs;

    } else {

        data_.health.consecutive_errors = 0;
    }

    // ==================================================
    // STOP REQUEST
    // ==================================================

    bool invalidSafety =

        Config::REQUIRE_VALID_SAFETY &&
        !data_.health.valid;

    data_.stop_requested =

        data_.left.raw_pressed ||

        data_.right.raw_pressed ||

        data_.collision_active ||

        data_.collision_latched ||

        invalidSafety ||

        suspectedStuck;
}

// ======================================================
// 10 - THREAD-SAFE PUBLICATION
// ======================================================

void CollisionDetector::publish(
    uint32_t nowMs
) {

    data_.health.timestamp_ms = nowMs;

    data_.health.sequence++;

    Shared::safety.write(data_);
}

// ======================================================
// 11 - PERIODIC SAFETY UPDATE
// ======================================================

void CollisionDetector::update() {

    if (!initialized_) {
        return;
    }

    uint32_t nowMs = millis();

    uint32_t elapsedMs =

        nowMs - lastUpdateMs_;

    if (elapsedMs <
        Config::SWITCH_PERIOD_MS) {

        return;
    }

    lastUpdateMs_ = nowMs;

    bool timingValid =

        elapsedMs <=
        Config::SAFETY_TASK_TIMEOUT_MS;

    // ==================================================
    // ACQUIRE BOTH SWITCHES
    // ==================================================

    updateSwitch(

        data_.left,

        debounceL_,

        Pins::SW_L,

        nowMs
    );

    updateSwitch(

        data_.right,

        debounceR_,

        Pins::SW_R,

        nowMs
    );

    // ==================================================
    // PROCESS COLLISION
    // ==================================================

    updateCollision(nowMs);

    // ==================================================
    // PROCESS RASPBERRY ACK
    // ==================================================

    processAcknowledgement();

    // ==================================================
    // DIAGNOSTICS AND SAFETY REQUEST
    // ==================================================

    updateDiagnostics(
        nowMs,
        timingValid
    );

    // ==================================================
    // PUBLISH RESULTS
    // ==================================================

    publish(nowMs);
}

// ======================================================
// END OF COLLISION DETECTOR
// ======================================================

} // namespace Safety
