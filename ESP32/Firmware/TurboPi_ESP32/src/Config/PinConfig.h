
#pragma once
#include <stdint.h>

// ======================================================
// TURBOPI - ESP32 S3
// HARDWARE PIN CONFIGURATION
// Firmware V1.2
// ======================================================

namespace Pins {

// ======================================================
// 01 - I2C BUS
// ======================================================

constexpr int8_t SDA_PIN = 8;
constexpr int8_t SCL_PIN = 9;

// ======================================================
// 02 - INA226
// ======================================================

constexpr uint8_t INA226_ADDR = 0x44;

// Optional alert signal - not connected

constexpr int8_t INA226_ALERT_PIN = -1;

// ======================================================
// 03 - BNO085
// ======================================================

// Confirm address after installation

constexpr uint8_t BNO085_ADDR = 0x4B;
constexpr uint8_t BNO085_ALT_ADDR = 0x4A;

// Polling mode - optional pins not connected

constexpr int8_t BNO085_INT_PIN = -1;
constexpr int8_t BNO085_RST_PIN = -1;

// ======================================================
// 04 - LEFT ENCODER
// ======================================================

constexpr int8_t ENC_L_A = 1;
constexpr int8_t ENC_L_B = 2;

// ======================================================
// 05 - RIGHT ENCODER
// ======================================================

constexpr int8_t ENC_R_A = 4;
constexpr int8_t ENC_R_B = 12;

// ======================================================
// 06 - COLLISION SWITCHES
// ======================================================

// Switch 1 = Right
// Switch 2 = Left

constexpr int8_t SW_R = 6;
constexpr int8_t SW_L = 5;

// ======================================================
// 07 - AVAILABLE GPIO
// ======================================================

constexpr int8_t FREE_GPIO[] = {
    7,
    10,
    11,
    13,
    14,
    15,
    16
};

constexpr uint8_t FREE_GPIO_COUNT =
    sizeof(FREE_GPIO) / sizeof(FREE_GPIO[0]);

// ======================================================
// 08 - RESERVED GPIO
// ======================================================

// Boot strapping pins - avoid using

constexpr int8_t BOOT_PIN = 0;
constexpr int8_t STRAPPING_PIN = 3;
constexpr int8_t STRAPPING_PIN_45 = 45;
constexpr int8_t STRAPPING_PIN_46 = 46;

// Native USB - reserved for Raspberry communication

constexpr int8_t USB_DM_PIN = 19;
constexpr int8_t USB_DP_PIN = 20;

// ======================================================
// 09 - OPTIONAL FUTURE HARDWARE
// ======================================================

// -1 means not connected

constexpr int8_t BATTERY_PRESENCE_PIN = -1;
constexpr int8_t CHARGER_STATUS_PIN = -1;
constexpr int8_t BATTERY_TEMP_PIN = -1;

constexpr int8_t MOTOR_INTERLOCK_PIN = -1;

// ======================================================
// END OF HARDWARE CONFIGURATION
// ======================================================

} // namespace Pins
