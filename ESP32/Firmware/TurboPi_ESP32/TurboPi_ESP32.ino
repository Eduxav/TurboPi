#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "src/Config/SystemConfig.h"
#include "src/Config/SharedData.h"
#include "src/Sensors/I2CManager.h"
#include "src/Sensors/Encoder.h"
#include "src/Sensors/BNO085.h"
#include "src/Safety/CollisionDetector.h"
#include "src/Energy/BatteryManager.h"
#include "src/Communication/SerialProtocol.h"
#include "src/Diagnostics/SystemMonitor.h"

// TurboPi V1.3 - integration of the existing modular firmware.
// Native USB is telemetry only. Motor control remains with the Raspberry Pi.
namespace {
using Shared::TaskId;
using Shared::TaskHealth;
struct Worker {
  TaskId id;
  const char* name;
  void (*begin)();
  void (*update)();
  uint32_t period_ms;
  uint32_t timeout_ms;
  uint32_t stack_bytes;
  UBaseType_t priority;
  BaseType_t core;
};

void initSafety() { Safety::collisionDetector.begin(); }
void stepSafety() { Safety::collisionDetector.update(); }
void initEncoder() { Sensors::encoder.begin(); }
void stepEncoder() { Sensors::encoder.update(); }
void initBattery() {
  Sensors::i2c.begin();
  Energy::batteryManager.begin();
}
void stepBattery() {
  static uint32_t lastRetry = 0;
  const uint32_t now = millis();
  if (now - lastRetry >= Config::SENSOR_RETRY_MS) {
    lastRetry = now;
    // Do not reset the shared bus while IMU is active.
    if (!Sensors::i2c.isInitialized()) Sensors::i2c.begin();
    else if (!Config::ENABLE_BNO085 && Sensors::i2c.recoveryRecommended()) Sensors::i2c.recoverBus();
  }
  Energy::batteryManager.update();
}
void initUSB() { Communication::serialProtocol.begin(); }
void stepUSB() { Communication::serialProtocol.update(); }
void initMonitor() {}
void stepMonitor() { Diagnostics::update(); }

Worker workers[] = {
  {TaskId::IMU, "IMU", Sensors::beginIMU, Sensors::updateIMU, Config::IMU_PERIOD_MS, Config::IMU_TASK_TIMEOUT_MS, 8192, Config::PRIORITY_IMU, Config::CORE_IMU},
  {TaskId::SAFETY, "Safety", initSafety, stepSafety, 1, Config::SAFETY_TASK_TIMEOUT_MS, 4096, Config::PRIORITY_SAFETY, Config::CORE_SAFETY},
  {TaskId::ENCODER, "Encoder", initEncoder, stepEncoder, 1, Config::ENCODER_TASK_TIMEOUT_MS, 4096, Config::PRIORITY_ENCODERS, Config::CORE_ENCODERS},
  {TaskId::BATTERY, "Battery", initBattery, stepBattery, 10, Config::BATTERY_TASK_TIMEOUT_MS, 8192, Config::PRIORITY_BATTERY, Config::CORE_BATTERY},
  {TaskId::USB, "USB", initUSB, stepUSB, 1, Config::USB_TASK_TIMEOUT_MS, 8192, Config::PRIORITY_USB, Config::CORE_USB},
  {TaskId::DIAGNOSTICS, "Diagnostics", initMonitor, stepMonitor, 100, 1000, 6144, Config::PRIORITY_DIAGNOSTICS, Config::CORE_DIAGNOSTICS},
};

void runWorker(void* arg) {
  const Worker& w = *static_cast<Worker*>(arg);
  TaskHealth h{};
  h.enabled = true;
  h.running = true;
  h.last_execution_ms = millis();
  Diagnostics::publishTask(w.id, h);
  w.begin();
  TickType_t period = pdMS_TO_TICKS(w.period_ms);
  if (period == 0) period = 1;
  uint32_t frequencyStart = millis(), frequencyCount = 0;
  for (;;) {
    const uint32_t start = micros();
    const uint32_t now = millis();
    if (h.execution_count && now - h.last_execution_ms > w.timeout_ms)
      ++h.deadline_miss_count;
    w.update();
    h.execution_time_us = micros() - start;
    if (h.execution_time_us > h.max_execution_time_us)
      h.max_execution_time_us = h.execution_time_us;
    h.last_execution_ms = millis();
    ++h.execution_count;
    h.stack_free_bytes = uxTaskGetStackHighWaterMark(nullptr);
    if (h.last_execution_ms - frequencyStart >= 1000) {
      h.frequency_hz = 1000.0f * (h.execution_count - frequencyCount) /
                       (h.last_execution_ms - frequencyStart);
      frequencyStart = h.last_execution_ms;
      frequencyCount = h.execution_count;
    }
    Diagnostics::publishTask(w.id, h);
    // Yield on every iteration. Module-level schedules govern sensor rates.
    vTaskDelay(period);
  }
}
} // namespace

void setup() {
  Shared::IMUData imu{};
  imu.health.status = Shared::SensorStatus::NOT_INITIALIZED;
  Shared::imu.write(imu);
  Shared::MotionData motion{};
  motion.health.status = Shared::SensorStatus::SENSOR_DISABLED;
  Shared::motion.write(motion);

  Diagnostics::begin();
  // Declare all tasks before creating them; startup and task creation failures
  // are visible to the monitor. Do not wait for USB or a host handshake.
  for (const auto& w : workers) {
    if (w.id == TaskId::IMU && !Config::ENABLE_BNO085) continue;
    TaskHealth initial{};
    initial.enabled = true;
    Diagnostics::publishTask(w.id, initial);
  }
  for (auto& w : workers) {
    if (w.id == TaskId::IMU && !Config::ENABLE_BNO085) continue;
    // If creation fails, initial.running remains false and monitor flags it.
    xTaskCreatePinnedToCore(runWorker, w.name, w.stack_bytes, &w,
                           w.priority, nullptr, w.core);
  }
}

void loop() {
  // Work is performed in independently scheduled tasks.
  delay(1000);
}
