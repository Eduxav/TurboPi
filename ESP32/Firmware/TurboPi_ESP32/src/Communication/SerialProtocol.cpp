
#include "SerialProtocol.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <inttypes.h>
#include <esp_system.h>
#include <esp_random.h>

// ======================================================
// TURBOPI - ESP32 S3
// USB SERIAL PROTOCOL IMPLEMENTATION
// Firmware V1.3
// ======================================================

namespace Communication {

SerialProtocol serialProtocol;

// ======================================================
// 01 - INITIALIZATION
// ======================================================

bool SerialProtocol::begin() {

    if (initialized_) {
        return true;
    }

    Serial.begin(Config::SERIAL_BAUD);

    uint32_t nowMs = millis();

    // Unique session identifier for this boot.

    data_.session_id = esp_random();

    if (data_.session_id == 0) {
        data_.session_id = 1;
    }

    data_.raspberry_connected = false;
    data_.heartbeat_received = false;
    data_.communication_timeout = true;

    lastFastTxMs_ = nowMs;
    lastEnergyTxMs_ = nowMs;
    lastDiagTxMs_ = nowMs;

    frequencyStartMs_ = nowMs;

    frequencyStartCount_ = 0;

    initialized_ = true;

    publish();

    return true;
}

bool SerialProtocol::isInitialized() const {

    return initialized_;
}

// ======================================================
// 02 - UNSIGNED INTEGER PARSER
// ======================================================

bool SerialProtocol::parseUInt32(

    const char* input,

    uint32_t& value

) const {

    if (input == nullptr ||
        *input == '\0') {

        return false;
    }

    uint32_t result = 0;

    while (*input != '\0') {

        if (*input < '0' ||
            *input > '9') {

            return false;
        }

        uint32_t digit =
            static_cast<uint32_t>(*input - '0');

        if (result >
            (UINT32_MAX - digit) / 10U) {

            return false;
        }

        result = result * 10U + digit;

        input++;
    }

    value = result;

    return true;
}

// ======================================================
// 03 - COMMAND PROCESSING
// ======================================================

void SerialProtocol::processCommand(

    const char* command,

    uint32_t nowMs

) {

    // Heartbeat command:
    //
    // HB

    if (strcmp(command, "HB") == 0) {

        data_.heartbeat_received = true;

        data_.last_heartbeat_ms = nowMs;

        data_.last_rx_ms = nowMs;

        data_.rx_packet_count++;

        return;
    }

    // Collision acknowledgement:
    //
    // ACK:<session_id>:<event_id>

    if (strncmp(command, "ACK:", 4) == 0) {

        const char* sessionStart =
            command + 4;

        const char* separator =
            strchr(sessionStart, ':');

        if (separator == nullptr) {

            data_.rx_error_count++;

            return;
        }

        size_t sessionLength =
            separator - sessionStart;

        char sessionBuffer[11]{};

        if (sessionLength == 0 ||
            sessionLength >= sizeof(sessionBuffer)) {

            data_.rx_error_count++;

            return;
        }

        memcpy(

            sessionBuffer,

            sessionStart,

            sessionLength
        );

        uint32_t sessionId = 0;
        uint32_t eventId = 0;

        bool valid =

            parseUInt32(
                sessionBuffer,
                sessionId
            ) &&

            parseUInt32(
                separator + 1,
                eventId
            );

        if (!valid ||

            sessionId != data_.session_id ||

            eventId == 0 ||

            !data_.heartbeat_received ||

            nowMs - data_.last_heartbeat_ms >
            Config::USB_TIMEOUT_MS) {

            data_.rx_error_count++;

            return;
        }

        Shared::SafetyData safety =
            Shared::safety.read();

        if (!safety.collision_latched ||

            eventId != safety.collision_event_id) {

            data_.rx_error_count++;

            return;
        }

        Safety::collisionDetector
            .acknowledgeCollision(eventId);

        data_.last_rx_ms = nowMs;

        data_.rx_packet_count++;

        return;
    }

    // Unknown or unsupported command.

    data_.rx_error_count++;
}

// ======================================================
// 04 - NON-BLOCKING RX PROCESSING
// ======================================================

void SerialProtocol::processRX(
    uint32_t nowMs
) {

    if (rxLength_ > 0 && !rxOverflow_ &&

        nowMs - rxFrameStartMs_ >
        Config::USB_RX_FRAME_TIMEOUT_MS) {

        rxLength_ = 0;

        rxOverflow_ = true;

        data_.rx_error_count++;
    }

    uint16_t processed = 0;

    while (

        Serial.available() > 0 &&

        processed <
        Config::USB_MAX_RX_BYTES_PER_UPDATE

    ) {

        int incoming = Serial.read();

        if (incoming < 0) {
            break;
        }

        processed++;

        char c = static_cast<char>(incoming);

        if (c == '\r') {
            continue;
        }

        if (c == '\n') {

            if (!rxOverflow_ &&
                rxLength_ > 0) {

                rxBuffer_[rxLength_] = '\0';

                processCommand(
                    rxBuffer_,
                    nowMs
                );
            }

            rxLength_ = 0;

            rxOverflow_ = false;

            continue;
        }

        if (rxOverflow_) {
            continue;
        }

        if (rxLength_ == 0) {
            rxFrameStartMs_ = nowMs;
        }

        // Reject control characters.

        if (incoming < 32 ||
            incoming > 126) {

            rxOverflow_ = true;

            data_.rx_error_count++;

            continue;
        }

        if (rxLength_ >=
            sizeof(rxBuffer_) - 1) {

            rxOverflow_ = true;

            data_.rx_error_count++;

            continue;
        }

        rxBuffer_[rxLength_++] = c;
    }
}

// ======================================================
// 05 - CONNECTION SUPERVISION
// ======================================================

void SerialProtocol::updateConnection(
    uint32_t nowMs
) {

    bool heartbeatValid =

        data_.heartbeat_received &&

        nowMs - data_.last_heartbeat_ms <=
        Config::USB_TIMEOUT_MS;

    data_.raspberry_connected =
        heartbeatValid;

    data_.communication_timeout =
        !heartbeatValid;
}

// ======================================================
// 06 - TX BUFFER MANAGEMENT
// ======================================================

bool SerialProtocol::txBusy() const {

    return txOffset_ < txLength_;
}

void SerialProtocol::resetTX() {

    txLength_ = 0;

    txOffset_ = 0;

    formatError_ = false;
    pendingFast_ = false;

    txBuffer_[0] = '\0';
}

bool SerialProtocol::append(
    const char* format,
    ...
) {

    if (formatError_) {
        return false;
    }

    size_t remaining =

        sizeof(txBuffer_) - txLength_;

    va_list args;

    va_start(args, format);

    int written = vsnprintf(

        txBuffer_ + txLength_,

        remaining,

        format,

        args
    );

    va_end(args);

    if (written < 0 ||

        static_cast<size_t>(written) >=
        remaining) {

        formatError_ = true;

        return false;
    }

    txLength_ +=
        static_cast<size_t>(written);

    return true;
}

// ======================================================
// 07 - JSON DATA FORMATTING
// ======================================================

void SerialProtocol::appendFloat(

    const char* key,

    float value,

    uint8_t precision

) {

    // JSON does not support NaN or Infinity.

    if (!isfinite(value)) {

        append(
            ",\"%s\":null",
            key
        );

        return;
    }

    append(

        ",\"%s\":%.*f",

        key,

        static_cast<int>(precision),

        static_cast<double>(value)
    );
}

void SerialProtocol::appendBool(

    const char* key,

    bool value

) {

    append(

        ",\"%s\":%s",

        key,

        value ? "true" : "false"
    );
}

// ======================================================
// 08 - COMMON PACKET HEADER
// ======================================================

void SerialProtocol::beginPacket(

    const char* type,

    uint32_t nowMs

) {

    resetTX();

    packetId_++;

    append(

        "{\"type\":\"%s\""

        ",\"id\":%" PRIu32

        ",\"ms\":%" PRIu32

        ",\"firmware\":\"%s\""

        ",\"protocol\":%u"

        ",\"session_id\":%" PRIu32,

        type,

        packetId_,

        nowMs,

        Config::FIRMWARE_VERSION,

        static_cast<unsigned>(
            Config::PROTOCOL_VERSION
        ),

        data_.session_id
    );
}

bool SerialProtocol::finishPacket() {

    append("}\n");

    if (formatError_) {

        data_.tx_error_count++;

        data_.dropped_packet_count++;

        resetTX();

        return false;
    }

    lastTxProgressMs_ = millis();
    return true;
}

// ======================================================
// 09 - USB TRANSMISSION
// ======================================================

void SerialProtocol::flushTX() {

    if (txBusy() && millis() - lastTxProgressMs_ >= Config::USB_TX_STALL_MS) {
        // Do not deliver stale data after a stalled USB link.
        // Delimit any partial frame before starting the next packet.
        needsResync_ = needsResync_ || txOffset_ > 0;
        data_.tx_error_count++;
        data_.dropped_packet_count++;
        resetTX();
    }
    if (needsResync_) {
        if (Serial.availableForWrite() <= 0) return;
        const uint8_t newline = '\n';
        if (Serial.write(&newline, 1) != 1) return;
        needsResync_ = false;
    }
    if (!txBusy()) return;

    int available =
        Serial.availableForWrite();

    if (available <= 0) {
        return;
    }

    size_t remaining =
        txLength_ - txOffset_;

    size_t chunk =
        static_cast<size_t>(available);

    if (chunk > remaining) {
        chunk = remaining;
    }

    // Bounded write size.

    if (chunk > 256) {
        chunk = 256;
    }

    size_t written = Serial.write(

        reinterpret_cast<const uint8_t*>(
            txBuffer_ + txOffset_
        ),

        chunk
    );

    if (written > chunk) {

        data_.tx_error_count++;
        data_.dropped_packet_count++;
        needsResync_ = true;
        resetTX();
        return;
    }

    if (written > 0) lastTxProgressMs_ = millis();
    txOffset_ += written;

    if (txOffset_ == txLength_) {

        if (pendingFast_) {
            haveFastBase_ = true;
            lastCountL_ = pendingCountL_;
            lastCountR_ = pendingCountR_;
            lastEncMs_ = pendingEncMs_;
        }
        data_.tx_packet_count++;

        data_.last_tx_ms = millis();

        resetTX();
    }
}

// ======================================================
// 10 - FAST TELEMETRY PACKET
// ======================================================

void SerialProtocol::buildFastPacket(
    uint32_t nowMs
) {

    Shared::EncoderData enc =
        Shared::encoders.read();

    Shared::SafetyData safety =
        Shared::safety.read();

    nowMs = millis(); // snapshots were taken before this timestamp

    bool encoderFresh =

        nowMs - enc.health.timestamp_ms <=
        Config::ENCODER_TASK_TIMEOUT_MS;

    bool safetyFresh =

        nowMs - safety.health.timestamp_ms <=
        Config::SAFETY_TASK_TIMEOUT_MS;

    bool safetyValid =

        safety.health.valid &&
        safetyFresh;

    bool communicationStop =

        Config::REQUIRE_STOP_ON_COMM_LOSS &&

        data_.communication_timeout;

    bool stopRequested =

        safety.stop_requested ||
        Shared::diagnostics.read().critical_fault ||

        communicationStop ||

        (
            Config::REQUIRE_VALID_SAFETY &&
            !safetyValid
        );

    beginPacket("fast", nowMs);
    // Cumulative count is authoritative across packet loss/reboot.
    // delta_* spans the previous completely submitted fast frame.
    pendingFast_ = true;
    pendingCountL_ = enc.left.count;
    pendingCountR_ = enc.right.count;
    pendingEncMs_ = enc.health.timestamp_ms;
    const bool hasBase = haveFastBase_ && encoderFresh;
    const int64_t deltaL = hasBase ? enc.left.count - lastCountL_ : 0;
    const int64_t deltaR = hasBase ? enc.right.count - lastCountR_ : 0;
    const uint32_t deltaMs = hasBase ? enc.health.timestamp_ms - lastEncMs_ : 0;


    // ==================================================
    // ENCODERS - LEGACY COMPATIBILITY
    // ==================================================

    append(

        ",\"enc_l\":%" PRId64

        ",\"enc_r\":%" PRId64

        ",\"delta_l\":%" PRId64

        ",\"delta_r\":%" PRId64,

        enc.left.count,

        enc.right.count,

        deltaL,

        deltaR
    );
    append(",\"sample_delta_l\":%" PRId64 ",\"sample_delta_r\":%" PRId64
           ",\"delta_ms\":%" PRIu32, enc.left.delta, enc.right.delta, deltaMs);
    appendBool("delta_valid", hasBase && deltaMs > 0 && enc.health.valid);

    appendFloat("rpm_l", enc.left.rpm);

    appendFloat("rpm_r", enc.right.rpm);

    appendFloat("vel_l", enc.left.velocity_mps);

    appendFloat("vel_r", enc.right.velocity_mps);

    appendFloat("dist_l", enc.left.distance_m, 6);

    appendFloat("dist_r", enc.right.distance_m, 6);

    // ==================================================
    // EXTENDED ENCODER DATA
    // ==================================================

    appendFloat(
        "rpm_f_l",
        enc.left.rpm_filtered
    );

    appendFloat(
        "rpm_f_r",
        enc.right.rpm_filtered
    );

    appendFloat(
        "vel_f_l",
        enc.left.velocity_filtered_mps
    );

    appendFloat(
        "vel_f_r",
        enc.right.velocity_filtered_mps
    );

    appendFloat(
        "total_dist_l",
        enc.left.total_distance_m,
        6
    );

    appendFloat(
        "total_dist_r",
        enc.right.total_distance_m,
        6
    );

    appendFloat(
        "enc_dt",
        enc.sample_dt_s,
        6
    );

    append(

        ",\"enc_seq\":%" PRIu32

        ",\"enc_ms\":%" PRIu32,

        enc.health.sequence,

        enc.health.timestamp_ms
    );

    appendBool(

        "enc_valid",

        enc.health.valid &&
        encoderFresh
    );

    appendBool(

        "enc_valid_l",

        enc.left.valid &&
        encoderFresh
    );

    appendBool(

        "enc_valid_r",

        enc.right.valid &&
        encoderFresh
    );

    appendBool(
        "enc_calibrated",
        enc.calibrated
    );

    // ==================================================
    // COLLISION DATA
    // ==================================================

    append(

        ",\"sw_l\":%u"

        ",\"sw_r\":%u"

        ",\"hit_l\":%u"

        ",\"hit_r\":%u",

        static_cast<unsigned>(
            safety.left.pressed
        ),

        static_cast<unsigned>(
            safety.right.pressed
        ),

        static_cast<unsigned>(
            (static_cast<uint8_t>(
                safety.latched_bump_state
            ) & 0x02) != 0
        ),

        static_cast<unsigned>(
            (static_cast<uint8_t>(
                safety.latched_bump_state
            ) & 0x01) != 0
        )
    );

    append(

        ",\"bump_state\":%u"

        ",\"latched_bump_state\":%u"

        ",\"collision_event_id\":%" PRIu32

        ",\"ack_event_id\":%" PRIu32

        ",\"safety_seq\":%" PRIu32

        ",\"safety_ms\":%" PRIu32,

        static_cast<unsigned>(
            safety.bump_state
        ),

        static_cast<unsigned>(
            safety.latched_bump_state
        ),

        safety.collision_event_id,

        safety.acknowledged_event_id,

        safety.health.sequence,

        safety.health.timestamp_ms
    );

    appendBool(
        "raw_sw_l",
        safety.left.raw_pressed
    );

    appendBool(
        "raw_sw_r",
        safety.right.raw_pressed
    );

    appendBool(
        "collision_active",
        safety.collision_active
    );

    appendBool(
        "collision_latched",
        safety.collision_latched
    );

    appendBool(
        "safety_valid",
        safetyValid
    );

    appendBool(
        "stop_requested",
        stopRequested
    );

    appendBool(
        "comm_timeout",
        data_.communication_timeout
    );

    appendBool(
        "rasp_connected",
        data_.raspberry_connected
    );

    const auto imu = Shared::imu.read();
    const uint32_t imuNow = millis();
    const bool av = imu.acceleration_valid && imuNow-imu.acceleration_timestamp_ms <= Config::IMU_TIMEOUT_MS;
    const bool gv = imu.gyro_valid && imuNow-imu.gyro_timestamp_ms <= Config::IMU_TIMEOUT_MS;
    const bool ov = imu.orientation_valid && imuNow-imu.orientation_timestamp_ms <= Config::IMU_TIMEOUT_MS;
    appendBool("imu_valid", av && gv && ov);
    appendBool("imu_acc_valid", av);
    appendBool("imu_gyro_valid", gv);
    appendBool("imu_orientation_valid", ov);
    appendBool("imu_calibrated", imu.calibrated);
    appendBool("imu_tilt_warning", ov && imu.tilt_warning);
    appendBool("imu_tilt_critical", ov && imu.tilt_critical);
    appendBool("imu_impact", av && imu.impact_detected);
    appendFloat("acc_x", av ? imu.acc_x : NAN, 5);
    appendFloat("acc_y", av ? imu.acc_y : NAN, 5);
    appendFloat("acc_z", av ? imu.acc_z : NAN, 5);
    appendFloat("acceleration_norm", av ? imu.acceleration_norm : NAN, 5);
    appendFloat("gyro_x", gv ? imu.gyro_x : NAN, 5);
    appendFloat("gyro_y", gv ? imu.gyro_y : NAN, 5);
    appendFloat("gyro_z", gv ? imu.gyro_z : NAN, 5);
    appendFloat("yaw_rate", gv ? imu.yaw_rate : NAN, 5);
    appendFloat("yaw", ov ? imu.yaw : NAN, 5);
    appendFloat("yaw_unwrapped", ov ? imu.yaw_unwrapped : NAN, 5);
    appendFloat("pitch", ov ? imu.pitch : NAN, 5);
    appendFloat("roll", ov ? imu.roll : NAN, 5);
    appendFloat("quat_w", ov ? imu.quat_w : NAN, 5);
    appendFloat("quat_x", ov ? imu.quat_x : NAN, 5);
    appendFloat("quat_y", ov ? imu.quat_y : NAN, 5);
    appendFloat("quat_z", ov ? imu.quat_z : NAN, 5);
    appendFloat("tilt_angle", ov ? imu.tilt_angle : NAN, 5);
    append(",\"imu_seq\":%" PRIu32 ",\"imu_ms\":%" PRIu32 ",\"imu_accuracy\":%u", imu.health.sequence, imu.health.timestamp_ms, static_cast<unsigned>(imu.orientation_accuracy));
    finishPacket();
}

// ======================================================
// 11 - ENERGY TELEMETRY PACKET
// ======================================================

void SerialProtocol::buildEnergyPacket(
    uint32_t nowMs
) {

    Shared::EnergyData e =
        Shared::energy.read();

    nowMs = millis();
    bool fresh =

        nowMs - e.health.timestamp_ms <=
        Config::BATTERY_TASK_TIMEOUT_MS;

    beginPacket("energy", nowMs);

    append(

        ",\"energy_seq\":%" PRIu32

        ",\"energy_ms\":%" PRIu32,

        e.health.sequence,

        e.health.timestamp_ms
    );

    // Raw electrical measurements.

    appendFloat("voltage", fresh && e.voltage_valid ? e.voltage : NAN, 4);

    appendFloat("current", fresh && e.current_valid ? e.current : NAN, 4);

    appendFloat("power", fresh && e.power_valid ? e.power : NAN, 4);

    appendFloat("shunt_mv", fresh && e.ina_ok ? e.shunt_mv : NAN, 4);

    appendBool("ina_ok", e.ina_ok && fresh);

    appendBool(
        "voltage_valid",
        e.voltage_valid && fresh
    );

    appendBool(
        "current_valid",
        e.current_valid && fresh
    );

    appendBool(
        "power_valid",
        e.power_valid && fresh
    );

    appendBool(
        "shunt_calibrated",
        e.health.calibrated
    );

    // Filtered electrical measurements.

    appendFloat("voltage_f", e.voltage_filtered);

    appendFloat("current_f", e.current_filtered);

    appendFloat("power_f", e.power_filtered);

    appendFloat("power_avg", e.power_avg);

    appendFloat(
        "discharge_power_avg",
        e.discharge_power_avg
    );

    appendFloat(
        "charge_power_avg",
        e.charge_power_avg
    );

    // State of charge and energy.

    appendFloat("soc", e.soc, 2);

    appendFloat("soe", e.soe, 2);

    appendFloat("soh", e.soh, 2);

    appendBool("soc_valid", e.soc_valid && fresh);

    appendBool("soe_valid", e.soe_valid && fresh);

    appendBool("soh_valid", e.soh_valid && fresh);

    appendFloat(
        "soc_confidence",
        e.soc_confidence
    );

    appendFloat(
        "capacity_nominal_mah",
        e.capacity_nominal_mah,
        1
    );

    appendFloat(
        "capacity_remaining_mah",
        e.capacity_remaining_mah,
        1
    );

    appendFloat(
        "capacity_estimated_mah",
        e.capacity_estimated_mah,
        1
    );

    appendFloat(
        "energy_remaining_wh",
        e.energy_remaining_wh
    );

    appendFloat(
        "energy_nominal_wh",
        e.energy_nominal_wh
    );

    // Accumulated charge and energy.

    appendFloat(
        "charge_consumed_mah",
        e.charge_consumed_mah
    );

    appendFloat(
        "charge_received_mah",
        e.charge_received_mah
    );

    appendFloat(
        "energy_consumed_wh",
        e.energy_consumed_wh
    );

    appendFloat(
        "energy_charged_wh",
        e.energy_charged_wh
    );

    appendFloat(
        "cycle_count",
        e.cycle_count,
        4
    );

    // Autonomy.

    appendFloat(
        "time_to_empty_min",
        e.time_to_empty_min,
        1
    );

    appendFloat(
        "time_to_full_min",
        e.time_to_full_min,
        1
    );

    appendBool(
        "autonomy_valid",
        e.autonomy_valid && fresh
    );

    appendBool(
        "charge_time_valid",
        e.charge_time_valid && fresh
    );

    // Battery state.

    append(

        ",\"battery_state\":%u",

        static_cast<unsigned>(
            e.battery_state
        )
    );

    appendBool("charging", e.charging && fresh);

    appendBool(
        "discharging",
        e.discharging && fresh
    );

    appendBool("full", e.full && fresh);

    appendBool("idle", e.idle && fresh);

    appendBool("battery_present", e.battery_present);

    appendBool(
        "battery_presence_valid",
        e.battery_presence_valid && fresh
    );

    appendBool(
        "charger_connected",
        e.charger_connected
    );

    appendBool(
        "charger_status_valid",
        e.charger_status_valid && fresh
    );

    // Electrical diagnostics.

    appendBool("undervoltage", e.undervoltage);

    appendBool("critical_voltage", e.critical_voltage);

    appendBool("overvoltage", e.overvoltage);

    appendBool("overcurrent", e.overcurrent);

    appendBool("shunt_near_limit", e.shunt_near_limit);

    appendBool("shunt_saturated", e.shunt_saturated);

    appendBool("integration_gap", e.integration_gap);

    appendFloat("ocv_estimated", e.ocv_estimated);

    appendFloat("temperature_c", e.temperature_c);

    appendBool(
        "temperature_valid",
        e.temperature_valid && fresh
    );

    append(

        ",\"saturation_count\":%" PRIu32

        ",\"invalid_sample_count\":%" PRIu32,

        e.saturation_count,

        e.invalid_sample_count
    );

    finishPacket();
}

// ======================================================
// 12 - DIAGNOSTICS TELEMETRY
// ======================================================

void SerialProtocol::buildDiagnosticsPacket(
    uint32_t nowMs
) {

    Shared::DiagnosticsData d =
        Shared::diagnostics.read();

    Shared::SafetyData s =
        Shared::safety.read();

    Shared::EncoderData e =
        Shared::encoders.read();

    beginPacket("diagnostics", nowMs);

    append(

        ",\"uptime_ms\":%" PRIu32

        ",\"active_dtc\":%" PRIu32

        ",\"stored_dtc\":%" PRIu32,

        nowMs,

        d.active_dtc_mask,

        d.stored_dtc_mask
    );

    appendBool("system_ready", d.system_ready);

    appendBool("system_degraded", d.system_degraded);

    appendBool("critical_fault", d.critical_fault);

    append(

        ",\"free_heap\":%" PRIu32

        ",\"min_free_heap\":%" PRIu32

        ",\"i2c_errors\":%" PRIu32

        ",\"i2c_timeouts\":%" PRIu32

        ",\"i2c_recoveries\":%" PRIu32

        ",\"reset_reason\":%" PRIu32,

        d.free_heap_bytes,

        d.min_free_heap_bytes,

        d.i2c_error_count,

        d.i2c_timeout_count,

        d.i2c_recovery_count,

        d.reset_reason
    );

    append(

        ",\"tx_packets\":%" PRIu32

        ",\"rx_packets\":%" PRIu32

        ",\"tx_errors\":%" PRIu32

        ",\"rx_errors\":%" PRIu32

        ",\"dropped_packets\":%" PRIu32,

        data_.tx_packet_count,

        data_.rx_packet_count,

        data_.tx_error_count,

        data_.rx_error_count,

        data_.dropped_packet_count
    );

    appendFloat(
        "tx_frequency",
        data_.tx_frequency_hz,
        1
    );

    appendFloat(
        "cpu_load_0",
        d.cpu_load_core0,
        1
    );

    appendFloat(
        "cpu_load_1",
        d.cpu_load_core1,
        1
    );

    append(

        ",\"collision_count\":%" PRIu32

        ",\"collision_count_l\":%" PRIu32

        ",\"collision_count_r\":%" PRIu32

        ",\"collision_count_both\":%" PRIu32

        ",\"collision_duration_ms\":%" PRIu32,

        s.collision_count,

        s.collision_count_l,

        s.collision_count_r,

        s.collision_count_both,

        s.collision_duration_ms
    );

    appendBool("switch_stuck_l", s.left.stuck);

    appendBool("switch_stuck_r", s.right.stuck);

    append(

        ",\"enc_invalid_l\":%" PRIu32

        ",\"enc_invalid_r\":%" PRIu32,

        e.left.invalid_transition_count,

        e.right.invalid_transition_count
    );

    appendBool("imu_enabled", Config::ENABLE_BNO085);
    appendBool("watchdog_custom_enabled", Config::ENABLE_TASK_WATCHDOG);
    append(",\"task_timeout_mask\":%u", [&d]() {
        unsigned mask = 0;
        for (unsigned i = 0; i < Shared::TASK_COUNT; ++i)
            if (d.tasks[i].timeout) mask |= 1U << i;
        return mask;
    }());

    appendBool("odom_enabled", Config::ENABLE_ODOMETRY);

    finishPacket();
}

// ======================================================
// 13 - COMMUNICATION STATISTICS
// ======================================================

void SerialProtocol::updateStatistics(
    uint32_t nowMs
) {

    uint32_t elapsedMs =

        nowMs - frequencyStartMs_;

    if (elapsedMs < 1000) {
        return;
    }

    uint32_t packets =

        data_.tx_packet_count -
        frequencyStartCount_;

    data_.tx_frequency_hz =

        1000.0f *

        static_cast<float>(packets) /

        static_cast<float>(elapsedMs);

    frequencyStartMs_ = nowMs;

    frequencyStartCount_ =
        data_.tx_packet_count;
}

void SerialProtocol::publish() {

    Shared::communication.write(data_);
}

// ======================================================
// 14 - PERIODIC COMMUNICATION UPDATE
// ======================================================

void SerialProtocol::update() {

    if (!initialized_) {
        return;
    }

    uint32_t nowMs = millis();

    // Receive commands and supervise heartbeat.

    processRX(nowMs);

    updateConnection(nowMs);

    // Continue pending transmission.

    flushTX();

    bool fastDue =

        nowMs - lastFastTxMs_ >=
        Config::USB_PERIOD_MS;

    bool energyDue =

        nowMs - lastEnergyTxMs_ >=
        Config::USB_ENERGY_PERIOD_MS;

    bool diagDue =

        nowMs - lastDiagTxMs_ >=
        Config::USB_DIAG_PERIOD_MS;

    // Never overwrite a partially transmitted frame.
    //
    // Prioritize fast safety and encoder telemetry.

    if (txBusy() || needsResync_) {
        if (fastDue) {
            lastFastTxMs_ = nowMs;
            data_.dropped_packet_count++;
        }
    } else if (diagDue && nowMs - lastDiagTxMs_ >= 2 * Config::USB_DIAG_PERIOD_MS) {
        lastDiagTxMs_ = nowMs;
        buildDiagnosticsPacket(nowMs);
    } else if (energyDue && nowMs - lastEnergyTxMs_ >= 2 * Config::USB_ENERGY_PERIOD_MS) {
        lastEnergyTxMs_ = nowMs;
        buildEnergyPacket(nowMs);
    } else if (fastDue) {
        lastFastTxMs_ = nowMs;
        buildFastPacket(nowMs);
    } else if (energyDue) {
        lastEnergyTxMs_ = nowMs;
        buildEnergyPacket(nowMs);
    } else if (diagDue) {
        lastDiagTxMs_ = nowMs;
        buildDiagnosticsPacket(nowMs);
    }

    flushTX();

    updateStatistics(nowMs);

    publish();
}

// ======================================================
// END OF SERIAL PROTOCOL
// ======================================================

} // namespace Communication
