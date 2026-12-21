
#pragma once
#include <stdint.h>

// ======================================================
// TURBOPI - ESP32 S3
// SYSTEM CONFIGURATION / CALIBRATION
// Firmware V1.2
// ======================================================

namespace Config {

// ======================================================
// 01 - SYSTEM
// ======================================================

constexpr char FIRMWARE_VERSION[] = "TurboPi_V1.2";
constexpr uint16_t PROTOCOL_VERSION = 1;

constexpr bool ENABLE_INA226    = true;
constexpr bool ENABLE_ENCODERS  = true;
constexpr bool ENABLE_SWITCHES  = true;
constexpr bool ENABLE_BNO085    = false;
constexpr bool ENABLE_ODOMETRY  = false;
constexpr bool ENABLE_SOC       = true;
constexpr bool ENABLE_DIAGNOSTICS = true;

// ======================================================
// 02 - COMMUNICATION
// ======================================================

constexpr uint32_t SERIAL_BAUD = 115200;

constexpr uint32_t USB_PERIOD_MS = 20;
constexpr uint32_t I2C_CLOCK_HZ = 100000;
constexpr uint32_t I2C_TIMEOUT_MS = 10;

constexpr uint32_t USB_TIMEOUT_MS = 250;
constexpr uint32_t SENSOR_RETRY_MS = 1000;

constexpr uint32_t I2C_MUTEX_TIMEOUT_MS = 20;
constexpr uint32_t I2C_RECOVERY_COOLDOWN_MS = 1000;
constexpr uint8_t I2C_MAX_CONSECUTIVE_ERRORS = 5;

// ======================================================
// 03 - FREERTOS TASK PERIODS
// ======================================================

// Safety:       1000 Hz
// Encoders:      200 Hz
// IMU:           100 Hz
// Odometry:      100 Hz
// USB:            50 Hz
// Battery:        10 Hz
// Diagnostics:     2 Hz

constexpr uint32_t SWITCH_PERIOD_MS = 1;
constexpr uint32_t ENCODER_PERIOD_MS = 5;
constexpr uint32_t IMU_PERIOD_MS = 10;
constexpr uint32_t ODOMETRY_PERIOD_MS = 10;
constexpr uint32_t INA_PERIOD_MS = 100;
constexpr uint32_t SOC_PERIOD_MS = 100;
constexpr uint32_t DIAG_PERIOD_MS = 500;

constexpr uint32_t USB_ENERGY_PERIOD_MS = 100;

constexpr uint32_t USB_DIAG_PERIOD_MS = 500;

constexpr uint32_t USB_HEARTBEAT_PERIOD_MS = 100;

constexpr uint16_t USB_RX_BUFFER_SIZE = 128;

constexpr uint16_t USB_TX_BUFFER_SIZE = 2048;

constexpr uint16_t USB_MAX_RX_BYTES_PER_UPDATE = 256;

constexpr uint32_t USB_RX_FRAME_TIMEOUT_MS = 100;
constexpr uint32_t USB_TX_STALL_MS = 250;

// ======================================================
// 04 - FREERTOS CORE ASSIGNMENT
// ======================================================

constexpr int CORE_BATTERY = 0;
constexpr int CORE_IMU = 0;
constexpr int CORE_DIAGNOSTICS = 0;

constexpr int CORE_SAFETY = 1;
constexpr int CORE_ENCODERS = 1;
constexpr int CORE_ODOMETRY = 1;
constexpr int CORE_USB = 1;

// ======================================================
// 05 - FREERTOS PRIORITIES
// ======================================================

constexpr uint8_t PRIORITY_SAFETY = 5;
constexpr uint8_t PRIORITY_ENCODERS = 4;
constexpr uint8_t PRIORITY_IMU = 4;
constexpr uint8_t PRIORITY_ODOMETRY = 3;
constexpr uint8_t PRIORITY_USB = 2;
constexpr uint8_t PRIORITY_BATTERY = 2;
constexpr uint8_t PRIORITY_DIAGNOSTICS = 1;


// ======================================================
// 06 - ENCODER CALIBRATION
// ======================================================

constexpr float CPR_L = 4500.0f;
constexpr float CPR_R = 4500.0f;

// V1.1 modular value; V1.0 used 65 mm. Measure actual wheel.
constexpr float WHEEL_DIAMETER_MM = 60.0f;
constexpr float WHEEL_WIDTH_MM = 30.0f;

constexpr float WHEEL_RADIUS_M =
    WHEEL_DIAMETER_MM / 2000.0f;

constexpr float WHEEL_CIRCUMFERENCE_M =
    3.14159265358979323846f *
    WHEEL_DIAMETER_MM / 1000.0f;

constexpr float METERS_PER_COUNT_L =
    WHEEL_CIRCUMFERENCE_M / CPR_L;

constexpr float METERS_PER_COUNT_R =
    WHEEL_CIRCUMFERENCE_M / CPR_R;

constexpr int8_t DIR_L = 1;
constexpr int8_t DIR_R = 1;

constexpr bool ENCODER_CALIBRATED = false;

constexpr float ENCODER_FILTER_TAU_S = 0.05f;
constexpr uint32_t ENCODER_TIMEOUT_MS = 100;

// ======================================================
// 07 - MECANUM GEOMETRY
// ======================================================

constexpr float ROBOT_LENGTH_MM = 187.0f;
constexpr float ROBOT_WIDTH_MM = 162.0f;
constexpr float ROBOT_HEIGHT_MM = 139.0f;

constexpr float WHEELBASE_MM = 127.0f;
constexpr float TRACK_WIDTH_MM = 132.0f;

// Distance from robot center to wheel axes

constexpr float LX_M = WHEELBASE_MM / 2000.0f;
constexpr float LY_M = TRACK_WIDTH_MM / 2000.0f;

// Mecanum rotational geometry factor

constexpr float MECANUM_K_M = LX_M + LY_M;

constexpr float ROLLER_ANGLE_DEG = 45.0f;

constexpr uint8_t WHEEL_COUNT = 4;
constexpr uint8_t ENCODER_COUNT = 2;

// Front wheel encoders

constexpr bool ENCODER_FRONT_LEFT = true;
constexpr bool ENCODER_FRONT_RIGHT = true;
constexpr bool ENCODER_REAR_LEFT = false;
constexpr bool ENCODER_REAR_RIGHT = false;

// Confirm dimensions on the physical robot

constexpr bool GEOMETRY_CALIBRATED = false;


// ======================================================
// 08 - INA226 CALIBRATION
// ======================================================

// IMPORTANT: confirm physical shunt resistance.

constexpr float R_SHUNT = 0.1f;
constexpr bool SHUNT_CALIBRATED = false;

constexpr float SHUNT_LSB_MV = 0.0025f;
constexpr float BUS_LSB_V = 0.00125f;

constexpr float SHUNT_MAX_MV = 81.9175f;
constexpr float SHUNT_MIN_MV = -81.9200f;

constexpr float SHUNT_WARNING_RATIO = 0.95f;

// Positive = discharging
// Negative = charging

constexpr int8_t CURRENT_DIRECTION = 1;

constexpr float CURRENT_OFFSET_A = 0.0f;
constexpr float VOLTAGE_OFFSET_V = 0.0f;

constexpr uint32_t INA_TIMEOUT_MS = 500;

constexpr uint16_t INA226_CONFIGURATION = 0x4127;

constexpr uint16_t INA226_MANUFACTURER_ID = 0x5449;

constexpr uint16_t INA226_DIE_ID = 0x2260;

constexpr uint16_t INA226_DIE_ID_MASK = 0xFFF0;

constexpr float INA226_MAX_BUS_VOLTAGE_V = 36.0f;

constexpr uint8_t INA226_MAX_CONSECUTIVE_ERRORS = 3;


// ======================================================
// 09 - BATTERY SPECIFICATION
// ======================================================

constexpr uint8_t BATTERY_CELLS = 2;

constexpr float BATTERY_CAPACITY_AH = 3.0f;
constexpr float BATTERY_NOMINAL_V = 7.4f;
constexpr float BATTERY_FULL_V = 8.4f;

constexpr float BATTERY_NOMINAL_WH =
    BATTERY_CAPACITY_AH * BATTERY_NOMINAL_V;

// Provisional diagnostic thresholds.
// Not a replacement for the battery BMS.

constexpr float BATTERY_LOW_V = 6.8f;
constexpr float BATTERY_CRITICAL_V = 6.4f;
constexpr float BATTERY_OVERVOLTAGE_V = 8.45f;

constexpr float BATTERY_ABSENT_V = 1.0f;

// Zero means maximum safe current not calibrated.

constexpr float BATTERY_MAX_DISCHARGE_A = 0.0f;
constexpr float BATTERY_MAX_CHARGE_A = 0.0f;

// ======================================================
// 10 - BATTERY STATE MACHINE
// ======================================================

enum class BatteryState : uint8_t {
    DISCONNECTED = 0,
    CHARGING     = 1,
    DISCHARGING  = 2,
    FULL         = 3,
    IDLE         = 4,
    FAULT        = 5,
    UNKNOWN      = 6
};

constexpr float CHARGING_THRESHOLD_A = -0.05f;
constexpr float DISCHARGING_THRESHOLD_A = 0.05f;

constexpr float CURRENT_IDLE_THRESHOLD_A = 0.03f;

constexpr float FULL_VOLTAGE_THRESHOLD_V = 8.35f;
constexpr float FULL_CURRENT_THRESHOLD_A = 0.10f;

constexpr uint32_t BATTERY_STATE_CONFIRM_MS = 2000;
constexpr uint32_t FULL_CONFIRM_MS = 120000;
constexpr uint32_t DISCONNECTED_CONFIRM_MS = 3000;

// No dedicated battery presence input yet.

constexpr bool HAS_BATTERY_PRESENCE_SENSOR = false;

// ======================================================
// 11 - ENERGY MANAGEMENT / SOC
// ======================================================

constexpr float SOC_MIN_PCT = 0.0f;
constexpr float SOC_MAX_PCT = 100.0f;

// Negative means SOC initialization required.

constexpr float SOC_INITIAL_PCT = -1.0f;

constexpr float CHARGE_EFFICIENCY = 1.0f;
constexpr float DISCHARGE_EFFICIENCY = 1.0f;

// Initial estimate - must be calibrated.

constexpr float BATTERY_INTERNAL_RESISTANCE_OHM = 0.0f;
constexpr bool BATTERY_RESISTANCE_CALIBRATED = false;

constexpr uint32_t SOC_REST_TIME_MS = 600000;
constexpr float SOC_REST_CURRENT_A = 0.03f;

constexpr uint32_t SOC_MAX_SAMPLE_GAP_MS = 500;

// Do not integrate invalid or saturated measurements.

constexpr bool SOC_REJECT_SATURATED = true;
constexpr bool SOC_REQUIRE_SHUNT_CALIBRATION = true;

// Energy and autonomy filters

constexpr float VOLTAGE_FILTER_TAU_S = 1.0f;
constexpr float CURRENT_FILTER_TAU_S = 0.5f;
constexpr float POWER_AVG_TAU_S = 60.0f;

constexpr float AUTONOMY_MIN_POWER_W = 0.5f;

// NVS persistence

constexpr uint32_t SOC_SAVE_PERIOD_MS = 300000;
constexpr float SOC_SAVE_MIN_CHANGE_PCT = 1.0f;

constexpr bool ENABLE_SOH_ESTIMATION = false;

// ======================================================
// 12 - BATTERY OCV TABLE
// ======================================================

// Generic 2S Li-ion initial reference.
// Must be calibrated for the actual battery.
// Only use after a valid rest condition.

struct OCVPoint {
    float voltage;
    float soc;
};

constexpr OCVPoint OCV_TABLE[] = {
    {6.40f,   0.0f},
    {6.80f,   5.0f},
    {7.00f,  10.0f},
    {7.20f,  20.0f},
    {7.40f,  40.0f},
    {7.60f,  60.0f},
    {7.80f,  75.0f},
    {8.00f,  85.0f},
    {8.20f,  95.0f},
    {8.40f, 100.0f}
};

constexpr uint8_t OCV_TABLE_SIZE =
    sizeof(OCV_TABLE) / sizeof(OCV_TABLE[0]);

constexpr bool OCV_CALIBRATED = false;

// ======================================================
// 13 - BNO085 IMU
// ======================================================

// Sensor disabled until installation and validation.

constexpr uint16_t IMU_REPORT_PERIOD_MS = 10;
constexpr uint32_t IMU_TIMEOUT_MS = 100;

constexpr float IMU_ACCEL_FILTER_TAU_S = 0.03f;
constexpr float IMU_GYRO_FILTER_TAU_S = 0.03f;

constexpr float YAW_OFFSET_DEG = 0.0f;

constexpr uint8_t IMU_MIN_ACCURACY = 2;

constexpr bool IMU_USE_MAGNETOMETER = false;
constexpr bool IMU_ALIGNMENT_CALIBRATED = false;

// ======================================================
// 14 - MOTION / ODOMETRY
// ======================================================

// Robot frame:
// X positive = forward
// Y positive = left
// Z positive = up
// Yaw positive = counterclockwise

constexpr bool ENABLE_ZUPT = true;

constexpr float STATIONARY_SPEED_MPS = 0.015f;
constexpr float STATIONARY_ACCEL_MPS2 = 0.10f;
constexpr float STATIONARY_GYRO_DPS = 1.5f;

constexpr uint32_t STATIONARY_CONFIRM_MS = 500;

// Slip detection - initial calibration

constexpr float SLIP_ACCEL_ERROR_MPS2 = 0.50f;
constexpr uint32_t SLIP_CONFIRM_MS = 200;

// Impact and inclination diagnostics

constexpr float IMPACT_THRESHOLD_MPS2 = 5.0f;
constexpr float TILT_WARNING_DEG = 15.0f;
constexpr float TILT_CRITICAL_DEG = 25.0f;

constexpr uint32_t TILT_CONFIRM_MS = 200;

// ======================================================
// 15 - SWITCHES / COLLISION
// ======================================================

constexpr bool SWITCH_ACTIVE_LOW = true;
constexpr uint32_t DEBOUNCE_MS = 5;

enum class BumpState : uint8_t {
    NONE  = 0,
    RIGHT = 1,
    LEFT  = 2,
    BOTH  = 3
};

constexpr uint32_t SWITCH_STUCK_MS = 10000;

constexpr bool COLLISION_LATCH_ENABLED = true;
constexpr bool COLLISION_REQUIRE_ACK = true;

// ======================================================
// 16 - WATCHDOG / DIAGNOSTICS
// ======================================================

constexpr uint32_t WATCHDOG_TIMEOUT_MS = 3000;

constexpr uint32_t SAFETY_TASK_TIMEOUT_MS = 20;
constexpr uint32_t ENCODER_TASK_TIMEOUT_MS = 100;
constexpr uint32_t IMU_TASK_TIMEOUT_MS = 100;
constexpr uint32_t BATTERY_TASK_TIMEOUT_MS = 500;
constexpr uint32_t USB_TASK_TIMEOUT_MS = 250;

constexpr uint32_t MIN_FREE_HEAP_BYTES = 20000;

// No custom hardware watchdog is installed in V1.2. Task deadlines are supervised.
constexpr bool ENABLE_TASK_WATCHDOG = false;
constexpr bool ENABLE_TASK_TIMING = true;
constexpr bool ENABLE_SENSOR_TIMESTAMPS = true;
constexpr bool ENABLE_PACKET_COUNTER = true;

// ======================================================
// 17 - SAFETY POLICY
// ======================================================

constexpr bool REQUIRE_VALID_SAFETY = true;
constexpr bool REQUIRE_VALID_IMU_FOR_ODOMETRY = true;
constexpr bool REQUIRE_VALID_ENCODERS_FOR_ODOMETRY = true;

constexpr bool REQUIRE_STOP_ON_COMM_LOSS = true;

// Raspberry must enforce motor stop.
// ESP32 has no direct motor interlock yet.

// ======================================================
// END OF SYSTEM CONFIGURATION
// ======================================================

} // namespace Config
