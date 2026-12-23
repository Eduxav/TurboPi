#include "SystemMonitor.h"
#include "../Sensors/I2CManager.h"
#include <esp_system.h>

namespace Diagnostics {
namespace {
using namespace Shared;
DataStore<TaskHealth> tasks[TASK_COUNT];
uint32_t storedDtc = 0;
uint32_t resetReason = 0;
uint32_t timeoutFor(size_t i) {
  switch (static_cast<TaskId>(i)) {
    case TaskId::SAFETY: return Config::SAFETY_TASK_TIMEOUT_MS;
    case TaskId::ENCODER: return Config::ENCODER_TASK_TIMEOUT_MS;
    case TaskId::IMU: return Config::IMU_TASK_TIMEOUT_MS;
    case TaskId::BATTERY: return Config::BATTERY_TASK_TIMEOUT_MS;
    case TaskId::USB: return Config::USB_TASK_TIMEOUT_MS;
    case TaskId::DIAGNOSTICS: return 1000;
    default: return 1000;
  }
}
}

void begin() {
  resetReason = static_cast<uint32_t>(esp_reset_reason());
  Shared::DiagnosticsData d{};
  d.reset_reason = resetReason;
  d.critical_fault = true; // remain stopped until sensor checks complete
  Shared::diagnostics.write(d);
}

void publishTask(Shared::TaskId id, const Shared::TaskHealth& health) {
  tasks[static_cast<size_t>(id)].write(health);
}

void update() {
  const auto s = Shared::safety.read();
  const auto e = Shared::encoders.read();
  const auto b = Shared::energy.read();
  const auto c = Shared::communication.read();
  const auto imu = Shared::imu.read();
  const auto bus = Sensors::i2c.getStatistics();
  DiagnosticsData d{};
  const uint32_t now = millis();
  d.timestamp_ms = d.uptime_ms = now;
  d.reset_reason = resetReason;
  d.free_heap_bytes = ESP.getFreeHeap();
  d.min_free_heap_bytes = ESP.getMinFreeHeap();
  d.i2c_error_count = bus.error_count;
  d.i2c_timeout_count = bus.bus_timeout_count;
  d.i2c_recovery_count = bus.recovery_count;
  uint32_t& f = d.active_dtc_mask;
  bool safetyValid = s.health.valid && now - s.health.timestamp_ms <= Config::SAFETY_TASK_TIMEOUT_MS;
  bool encoderFresh = e.health.valid && now - e.health.timestamp_ms <= Config::ENCODER_TASK_TIMEOUT_MS;
  bool batteryFresh = b.ina_ok && now - b.health.timestamp_ms <= Config::BATTERY_TASK_TIMEOUT_MS;
  bool hostFresh = c.heartbeat_received && now - c.last_heartbeat_ms <= Config::USB_TIMEOUT_MS;

  if (Config::ENABLE_BNO085 && (!imu.health.valid || now - imu.health.timestamp_ms > Config::IMU_TIMEOUT_MS)) f |= DTC_IMU_COMM;
  if (Config::ENABLE_BNO085 && imu.orientation_valid && now - imu.orientation_timestamp_ms <= Config::IMU_TIMEOUT_MS && imu.tilt_critical) f |= DTC_IMU_TILT;
  if (Config::ENABLE_BNO085 && !imu.calibrated) f |= DTC_IMU_CALIBRATION;
  if (Config::ENABLE_INA226 && !batteryFresh) f |= DTC_INA_COMM;
  if (batteryFresh && b.shunt_saturated) f |= DTC_INA_SATURATION;
  if (batteryFresh && b.undervoltage) f |= DTC_BATTERY_LOW;
  if (batteryFresh && b.overvoltage) f |= DTC_BATTERY_HIGH;
  if (batteryFresh && b.overcurrent) f |= DTC_BATTERY_CURRENT;
  if (batteryFresh && b.critical_voltage) f |= DTC_BATTERY_CRITICAL;
  if (Config::ENABLE_SOC && !b.soc_valid) f |= DTC_SOC_INVALID;
  if (!encoderFresh || !e.left.valid) f |= DTC_ENCODER_LEFT;
  if (!encoderFresh || !e.right.valid) f |= DTC_ENCODER_RIGHT;
  if (!safetyValid || !s.left.valid || s.left.stuck) f |= DTC_SWITCH_LEFT;
  if (!safetyValid || !s.right.valid || s.right.stuck) f |= DTC_SWITCH_RIGHT;
  if (!hostFresh) f |= DTC_USB_TIMEOUT;
  if (!bus.initialized || bus.consecutive_errors) f |= DTC_I2C_ERROR;
  if (d.free_heap_bytes < Config::MIN_FREE_HEAP_BYTES) f |= DTC_LOW_MEMORY;
  for (size_t i = 0; i < TASK_COUNT; ++i) {
    auto h = tasks[i].read();
    // The diagnostics worker is executing now, before its post-run update.
    h.timeout = h.enabled && (!h.running ||
          (i != static_cast<size_t>(TaskId::DIAGNOSTICS) &&
           now - h.last_execution_ms > timeoutFor(i)));
    // Timestamp can be newer than 'now' due to a concurrent worker update.
    if (h.running && static_cast<int32_t>(now - h.last_execution_ms) < 0) h.timeout = false;
    if (h.timeout) f |= DTC_TASK_TIMEOUT;
    d.tasks[i] = h;
  }
  storedDtc |= f;
  d.stored_dtc_mask = storedDtc; // in RAM, cleared at restart
  d.critical_fault = !safetyValid ||
    (f & (DTC_TASK_TIMEOUT | DTC_LOW_MEMORY | DTC_BATTERY_CRITICAL | DTC_BATTERY_HIGH | DTC_BATTERY_CURRENT)) != 0;
  d.system_ready = safetyValid && encoderFresh && batteryFresh && b.voltage_valid && !d.critical_fault;
  d.system_degraded = f != 0;
  Shared::diagnostics.write(d);
}
}
