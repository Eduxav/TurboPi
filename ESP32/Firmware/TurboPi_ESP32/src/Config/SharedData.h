
#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <math.h>

#include "SystemConfig.h"

#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

// ======================================================
// TURBOPI - ESP32 S3
// SHARED DATA STRUCTURES
// Firmware V1.2
// ======================================================

namespace Shared {

// ======================================================
// 01 - SENSOR STATUS
// ======================================================

enum class SensorStatus : uint8_t {
    NOT_INITIALIZED = 0,
    OK              = 1,
    DEGRADED        = 2,
    TIMEOUT         = 3,
    FAULT           = 4,
    SENSOR_DISABLED        = 5
};

struct SensorHealth {

    SensorStatus status = SensorStatus::NOT_INITIALIZED;

    bool valid = false;
    bool calibrated = false;

    uint32_t timestamp_ms = 0;
    uint32_t sequence = 0;

    uint32_t error_count = 0;
    uint32_t consecutive_errors = 0;

    uint32_t last_error_ms = 0;
};

// ======================================================
// 02 - ENERGY DATA
// ======================================================

struct EnergyData {

    SensorHealth health;

    // Raw measurements

    float voltage = NAN;
    float current = NAN;
    float power = NAN;
    float shunt_mv = NAN;

    bool voltage_valid = false;
    bool current_valid = false;
    bool power_valid = false;

    // Filtered measurements

    float voltage_filtered = NAN;
    float current_filtered = NAN;
    float power_filtered = NAN;

    float power_avg = NAN;
    float discharge_power_avg = NAN;
    float charge_power_avg = NAN;

    // Battery estimation

    float soc = NAN;
    float soe = NAN;
    float soh = NAN;

    bool soc_valid = false;
    bool soe_valid = false;
    bool soh_valid = false;

    float soc_confidence = 0.0f;

    // Capacity

    float capacity_nominal_mah =
        Config::BATTERY_CAPACITY_AH * 1000.0f;

    float capacity_estimated_mah = NAN;
    float capacity_remaining_mah = NAN;

    float charge_received_mah = 0.0f;
    float charge_consumed_mah = 0.0f;

    // Energy

    float energy_nominal_wh =
        Config::BATTERY_NOMINAL_WH;

    float energy_remaining_wh = NAN;

    float energy_consumed_wh = 0.0f;
    float energy_charged_wh = 0.0f;

    // Battery life

    float cycle_count = 0.0f;

    float internal_resistance_ohm = NAN;
    float ocv_estimated = NAN;

    float temperature_c = NAN;

    bool temperature_valid = false;

    // Autonomy

    float time_to_empty_min = NAN;
    float time_to_full_min = NAN;

    bool autonomy_valid = false;
    bool charge_time_valid = false;

    // State machine

    Config::BatteryState battery_state =
        Config::BatteryState::UNKNOWN;

    bool battery_present = false;
    bool battery_presence_valid = false;

    bool charger_connected = false;
    bool charger_status_valid = false;

    bool charging = false;
    bool discharging = false;
    bool full = false;
    bool idle = false;

    uint32_t state_since_ms = 0;

    // Electrical diagnostics

    bool ina_ok = false;

    bool shunt_near_limit = false;
    bool shunt_saturated = false;

    bool undervoltage = false;
    bool critical_voltage = false;
    bool overvoltage = false;
    bool overcurrent = false;

    bool integration_gap = false;

    uint32_t saturation_count = 0;
    uint32_t invalid_sample_count = 0;

    uint32_t last_soc_save_ms = 0;
};

// ======================================================
// 03 - ENCODER DATA
// ======================================================

struct WheelData {

    // Accumulated quadrature counts

    int64_t count = 0;
    int64_t delta = 0;

    float rpm = 0.0f;
    float rpm_filtered = 0.0f;

    float velocity_mps = 0.0f;
    float velocity_filtered_mps = 0.0f;

    float distance_m = 0.0f;
    float delta_distance_m = 0.0f;

    float total_distance_m = 0.0f;

    float acceleration_mps2 = 0.0f;

    int8_t direction = 0;

    bool moving = false;
    bool valid = false;

    bool suspected_stall = false;

    uint32_t last_pulse_ms = 0;
    uint32_t invalid_transition_count = 0;
};

struct EncoderData {

    SensorHealth health;

    WheelData left;
    WheelData right;

    float sample_dt_s = 0.0f;

    bool calibrated = false;
};

// ======================================================
// 04 - IMU DATA
// ======================================================

struct IMUData {

    SensorHealth health;

    bool installed = false;

    // Linear acceleration - gravity removed

    float acc_x = NAN;
    float acc_y = NAN;
    float acc_z = NAN;

    float acc_x_filtered = NAN;
    float acc_y_filtered = NAN;
    float acc_z_filtered = NAN;

    float acceleration_norm = NAN;

    // Angular velocity - degrees per second

    float gyro_x = NAN;
    float gyro_y = NAN;
    float gyro_z = NAN;

    float yaw_rate = NAN;

    // Orientation - degrees

    float yaw = NAN;
    float yaw_unwrapped = NAN;

    float pitch = NAN;
    float roll = NAN;

    float delta_yaw = NAN;

    // Quaternion

    float quat_w = NAN;
    float quat_x = NAN;
    float quat_y = NAN;
    float quat_z = NAN;

    // Individual report validity

    bool acceleration_valid = false;
    bool gyro_valid = false;
    bool orientation_valid = false;

    uint32_t acceleration_timestamp_ms = 0;
    uint32_t gyro_timestamp_ms = 0;
    uint32_t orientation_timestamp_ms = 0;

    // Calibration quality

    uint8_t orientation_accuracy = 0;
    uint8_t gyro_accuracy = 0;
    uint8_t accel_accuracy = 0;

    bool calibrated = false;

    // Additional motion diagnostics

    float vibration_rms = NAN;
    float tilt_angle = NAN;

    bool impact_detected = false;
    bool tilt_warning = false;
    bool tilt_critical = false;

    uint32_t reset_count = 0;
};

// ======================================================
// 05 - MOTION STATE
// ======================================================

enum class MotionState : uint8_t {

    UNKNOWN       = 0,
    STATIONARY    = 1,
    FORWARD       = 2,
    REVERSE       = 3,
    LATERAL_LEFT  = 4,
    LATERAL_RIGHT = 5,
    ROTATING_CW   = 6,
    ROTATING_CCW  = 7,
    COMBINED      = 8
};

// ======================================================
// 06 - MOTION / LOCAL ODOMETRY
// ======================================================

struct MotionData {

    SensorHealth health;

    // Robot-frame velocities

    float vx = NAN;
    float vy = NAN;

    float speed = NAN;
    float yaw_rate = NAN;

    // Fused acceleration

    float ax = NAN;
    float ay = NAN;
    float az = NAN;

    // Incremental motion

    float delta_x = NAN;
    float delta_y = NAN;
    float delta_yaw = NAN;

    // Local odometry frame
    // Not the global SLAM position

    float odom_x = NAN;
    float odom_y = NAN;
    float odom_yaw = NAN;

    float total_distance_m = NAN;

    // Uncertainty

    float variance_vx = NAN;
    float variance_vy = NAN;
    float variance_yaw = NAN;

    float odom_confidence = 0.0f;

    // Motion state

    MotionState motion_state =
        MotionState::UNKNOWN;

    bool stationary = false;
    bool stationary_valid = false;

    bool zupt_active = false;

    bool slip_detected = false;
    bool slip_valid = false;

    float slip_index = NAN;

    bool encoder_used = false;
    bool imu_used = false;

    bool vx_valid = false;
    bool vy_valid = false;
    bool yaw_valid = false;

    bool odometry_valid = false;

    uint32_t encoder_timestamp_ms = 0;
    uint32_t imu_timestamp_ms = 0;

    uint32_t integration_start_ms = 0;
    uint32_t integration_end_ms = 0;

    uint32_t odometry_reset_count = 0;
};

// ======================================================
// 07 - SWITCH DATA
// ======================================================

struct SwitchData {

    bool raw_pressed = false;
    bool pressed = false;

    bool valid = false;

    bool stuck = false;

    uint32_t press_count = 0;
    uint32_t release_count = 0;

    uint32_t last_press_ms = 0;
    uint32_t last_release_ms = 0;

    uint32_t pressed_duration_ms = 0;

    uint32_t max_pressed_duration_ms = 0;
};

// ======================================================
// 08 - SAFETY / COLLISION DATA
// ======================================================

struct SafetyData {

    SensorHealth health;

    SwitchData left;
    SwitchData right;

    // Current physical state

    Config::BumpState bump_state =
        Config::BumpState::NONE;

    bool collision_active = false;

    // Latched collision event

    Config::BumpState latched_bump_state =
        Config::BumpState::NONE;

    bool collision_latched = false;

    uint32_t collision_event_id = 0;
    uint32_t acknowledged_event_id = 0;

    uint32_t collision_count = 0;

    uint32_t collision_count_l = 0;
    uint32_t collision_count_r = 0;
    uint32_t collision_count_both = 0;

    uint32_t last_collision_ms = 0;
    uint32_t collision_duration_ms = 0;

    bool stop_requested = false;
};

// ======================================================
// 09 - TASK DIAGNOSTICS
// ======================================================

enum class TaskId : uint8_t {

    SAFETY = 0,
    ENCODER,
    IMU,
    ODOMETRY,
    BATTERY,
    USB,
    DIAGNOSTICS,

    COUNT
};

constexpr uint8_t TASK_COUNT =
    static_cast<uint8_t>(TaskId::COUNT);

struct TaskHealth {

    bool enabled = false;
    bool running = false;
    bool timeout = false;

    uint32_t execution_count = 0;

    uint32_t last_execution_ms = 0;

    uint32_t execution_time_us = 0;
    uint32_t max_execution_time_us = 0;

    uint32_t deadline_miss_count = 0;

    uint32_t stack_free_bytes = 0;

    float frequency_hz = NAN;
};

// ======================================================
// 10 - INTERNAL DIAGNOSTIC FLAGS
// ======================================================

enum DiagnosticFlag : uint32_t {

    DTC_NONE              = 0,

    DTC_INA_COMM          = 1UL << 0,
    DTC_INA_SATURATION    = 1UL << 1,
    DTC_BATTERY_LOW       = 1UL << 2,
    DTC_BATTERY_HIGH      = 1UL << 3,
    DTC_BATTERY_CURRENT   = 1UL << 4,

    DTC_IMU_COMM          = 1UL << 5,
    DTC_IMU_CALIBRATION   = 1UL << 6,
    DTC_ODOMETRY          = 1UL << 7,

    DTC_ENCODER_LEFT      = 1UL << 8,
    DTC_ENCODER_RIGHT     = 1UL << 9,

    DTC_SWITCH_LEFT       = 1UL << 10,
    DTC_SWITCH_RIGHT      = 1UL << 11,

    DTC_USB_TIMEOUT       = 1UL << 12,
    DTC_I2C_ERROR         = 1UL << 13,
    DTC_TASK_TIMEOUT      = 1UL << 14,

    DTC_LOW_MEMORY        = 1UL << 15,
    DTC_BATTERY_CRITICAL  = 1UL << 16,
    DTC_IMU_TILT          = 1UL << 17,
    DTC_SOC_INVALID       = 1UL << 18
};

// ======================================================
// 11 - SYSTEM DIAGNOSTICS
// ======================================================

struct DiagnosticsData {

    uint32_t timestamp_ms = 0;

    uint32_t active_dtc_mask = 0;
    uint32_t stored_dtc_mask = 0;

    uint32_t uptime_ms = 0;

    uint32_t free_heap_bytes = 0;
    uint32_t min_free_heap_bytes = 0;

    float cpu_load_core0 = NAN;
    float cpu_load_core1 = NAN;

    uint32_t i2c_error_count = 0;
    uint32_t i2c_timeout_count = 0;
    uint32_t i2c_recovery_count = 0;

    uint32_t watchdog_reset_count = 0;

    uint32_t reset_reason = 0;

    bool system_ready = false;
    bool system_degraded = false;
    bool critical_fault = false;

    TaskHealth tasks[TASK_COUNT];
};

// ======================================================
// 12 - USB COMMUNICATION DATA
// ======================================================

struct CommunicationData {

    uint32_t tx_packet_count = 0;
    uint32_t rx_packet_count = 0;

    uint32_t tx_error_count = 0;
    uint32_t rx_error_count = 0;

    uint32_t dropped_packet_count = 0;

    uint32_t last_tx_ms = 0;
    uint32_t last_rx_ms = 0;

    uint32_t last_heartbeat_ms = 0;

    uint32_t session_id = 0;

    float tx_frequency_hz = NAN;

    bool raspberry_connected = false;
    bool heartbeat_received = false;
    bool communication_timeout = false;
};

// ======================================================
// 13 - COMPLETE SYSTEM SNAPSHOT
// ======================================================

struct SystemSnapshot {

    uint32_t timestamp_ms = 0;

    EnergyData energy;
    EncoderData encoders;
    IMUData imu;
    MotionData motion;
    SafetyData safety;

    DiagnosticsData diagnostics;
    CommunicationData communication;
};

// ======================================================
// 14 - THREAD SAFE DATA STORE
// ======================================================

// One independent lock per data group.
// Never perform I2C, USB, NVS or logging while locked.

template <typename T>
class DataStore {

public:

    DataStore() = default;

    DataStore(const DataStore&) = delete;

    DataStore& operator=(const DataStore&) = delete;

    void write(const T& value) {

        portENTER_CRITICAL(&mux_);

        data_ = value;

        portEXIT_CRITICAL(&mux_);
    }

    T read() {

        T copy;

        portENTER_CRITICAL(&mux_);

        copy = data_;

        portEXIT_CRITICAL(&mux_);

        return copy;
    }

private:

    T data_{};

    portMUX_TYPE mux_ =
        portMUX_INITIALIZER_UNLOCKED;
};

// ======================================================
// 15 - SHARED DATA DECLARATIONS
// ======================================================

// Instances will be defined once in SharedData.cpp.

extern DataStore<EnergyData> energy;

extern DataStore<EncoderData> encoders;

extern DataStore<IMUData> imu;

extern DataStore<MotionData> motion;

extern DataStore<SafetyData> safety;

extern DataStore<DiagnosticsData> diagnostics;

extern DataStore<CommunicationData> communication;

// ======================================================
// 16 - SNAPSHOT INTERFACE
// ======================================================

SystemSnapshot getSnapshot();

// ======================================================
// END OF SHARED DATA
// ======================================================

} // namespace Shared
