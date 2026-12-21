
#include "SharedData.h"

// ======================================================
// TURBOPI - ESP32 S3
// SHARED DATA IMPLEMENTATION
// Firmware V1.2
// ======================================================

namespace Shared {

// ======================================================
// GLOBAL DATA STORES
// ======================================================

DataStore<EnergyData> energy;

DataStore<EncoderData> encoders;

DataStore<IMUData> imu;

DataStore<MotionData> motion;

DataStore<SafetyData> safety;

DataStore<DiagnosticsData> diagnostics;

DataStore<CommunicationData> communication;

// ======================================================
// SYSTEM SNAPSHOT
// ======================================================

SystemSnapshot getSnapshot() {

    SystemSnapshot snapshot;

    snapshot.energy = energy.read();

    snapshot.encoders = encoders.read();

    snapshot.imu = imu.read();

    snapshot.motion = motion.read();

    snapshot.safety = safety.read();

    snapshot.diagnostics = diagnostics.read();

    snapshot.communication = communication.read();

    snapshot.timestamp_ms = millis();

    return snapshot;
}

} // namespace Shared
