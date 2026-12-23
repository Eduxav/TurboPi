#include "BNO085.h"
#include "I2CManager.h"
#include "../Config/SharedData.h"
#include <Adafruit_BNO08x.h>
#include <math.h>
namespace Sensors {
namespace {
Adafruit_BNO08x device(-1);
Shared::IMUData d{};
bool ready=false, attempted=false, haveYaw=false;
uint32_t lastAttempt=0, started=0, tiltSince=0;
bool tiltPending=false;
constexpr float DEG=57.295779513f;
constexpr uint32_t interval=Config::IMU_REPORT_PERIOD_MS*1000UL;
bool reports(){
 return device.enableReport(SH2_GAME_ROTATION_VECTOR,interval) &&
        device.enableReport(SH2_GYROSCOPE_CALIBRATED,40000UL) &&
        device.enableReport(SH2_LINEAR_ACCELERATION,40000UL);
}
I2CStatus initialize(TwoWire& wire,void*){
 bool ok=device.begin_I2C(Pins::BNO085_ADDR,&wire) && reports();
 wire.setClock(Config::I2C_CLOCK_HZ); // restored below if needed
 return ok?I2CStatus::OK:I2CStatus::BUS_ERROR;
}
void invalidate(){ d.acceleration_valid=d.gyro_valid=d.orientation_valid=false; d.health.valid=false; haveYaw=false; tiltPending=false; d.tilt_warning=d.tilt_critical=d.impact_detected=false; }
void consume(const sh2_SensorValue_t& v){
 uint32_t now=millis(); uint8_t accuracy=v.status & 3;
 switch(v.sensorId){
 case SH2_LINEAR_ACCELERATION:{
 auto a=v.un.linearAcceleration; d.acc_x=a.x; d.acc_y=a.y; d.acc_z=a.z;
 d.acceleration_norm=sqrtf(a.x*a.x+a.y*a.y+a.z*a.z);
 d.impact_detected=d.acceleration_norm>=Config::IMPACT_THRESHOLD_MPS2;
 d.acceleration_valid=isfinite(d.acceleration_norm); d.accel_accuracy=accuracy; d.acceleration_timestamp_ms=now; break;}
 case SH2_GYROSCOPE_CALIBRATED:{
 auto g=v.un.gyroscope; d.gyro_x=g.x*DEG; d.gyro_y=g.y*DEG; d.gyro_z=g.z*DEG; d.yaw_rate=d.gyro_z;
 d.gyro_valid=isfinite(d.gyro_x)&&isfinite(d.gyro_y)&&isfinite(d.gyro_z); d.gyro_accuracy=accuracy; d.gyro_timestamp_ms=now; break;}
 case SH2_GAME_ROTATION_VECTOR:{
 auto q=v.un.gameRotationVector; float w=q.real,x=q.i,y=q.j,z=q.k;
 float n=sqrtf(w*w+x*x+y*y+z*z); if(!isfinite(n)||n<0.01f){d.orientation_valid=false;haveYaw=false;break;}
 w/=n;x/=n;y/=n;z/=n; d.quat_w=w;d.quat_x=x;d.quat_y=y;d.quat_z=z;
 float yaw=atan2f(2*(w*z+x*y),1-2*(y*y+z*z))*DEG;
 d.roll=atan2f(2*(w*x+y*z),1-2*(x*x+y*y))*DEG;
 d.pitch=asinf(fmaxf(-1,fminf(1,2*(w*y-z*x))))*DEG;
 d.delta_yaw=haveYaw?remainderf(yaw-d.yaw,360):0;
 d.yaw_unwrapped=haveYaw?d.yaw_unwrapped+d.delta_yaw:yaw; d.yaw=yaw;haveYaw=true;
 d.tilt_angle=acosf(fmaxf(-1,fminf(1,1-2*(x*x+y*y))))*DEG;
 if(d.tilt_angle>=Config::TILT_WARNING_DEG){if(!tiltPending){tiltPending=true;tiltSince=now;} d.tilt_warning=now-tiltSince>=Config::TILT_CONFIRM_MS; d.tilt_critical=d.tilt_warning && d.tilt_angle>=Config::TILT_CRITICAL_DEG;}else{tiltPending=false;d.tilt_warning=d.tilt_critical=false;}
 d.orientation_valid=true;d.orientation_accuracy=accuracy;d.orientation_timestamp_ms=now;break;}
 default:break;
 }
}
I2CStatus poll(TwoWire&,void*){
 if(device.wasReset()){ ++d.reset_count; invalidate(); if(!reports())return I2CStatus::BUS_ERROR; started=millis(); }
 sh2_SensorValue_t v;
 if(device.getSensorEvent(&v))consume(v);
 return I2CStatus::OK;
}
}
void beginIMU(){d.health.status=Shared::SensorStatus::NOT_INITIALIZED;Shared::imu.write(d);}
void updateIMU(){
 uint32_t now=millis();
 if(!ready){
 if(attempted && now-lastAttempt<Config::SENSOR_RETRY_MS)return;
 if(!i2c.isInitialized())return;
 attempted=true;lastAttempt=now;invalidate();
 ready=i2c.executeLocked(Pins::BNO085_ADDR,initialize,nullptr)==I2CStatus::OK;
 d.installed=ready;started=millis();
 if(!ready){++d.health.error_count;d.health.status=Shared::SensorStatus::FAULT;Shared::imu.write(d);return;}
 }
 auto status=i2c.executeLocked(Pins::BNO085_ADDR,poll,nullptr); now=millis();
 if(status!=I2CStatus::OK){++d.health.error_count;}
 d.acceleration_valid &= now-d.acceleration_timestamp_ms<=Config::IMU_TIMEOUT_MS;
 d.gyro_valid &= now-d.gyro_timestamp_ms<=Config::IMU_TIMEOUT_MS;
 d.orientation_valid &= now-d.orientation_timestamp_ms<=Config::IMU_TIMEOUT_MS;
 if(!d.orientation_valid){haveYaw=false;tiltPending=false;d.tilt_warning=d.tilt_critical=false;}
 if(!d.acceleration_valid)d.impact_detected=false;
 d.health.valid=d.orientation_valid && d.gyro_valid && d.acceleration_valid; // Phase 3: all reports.
 d.calibrated=Config::IMU_ALIGNMENT_CALIBRATED && d.orientation_accuracy>=Config::IMU_MIN_ACCURACY && d.gyro_accuracy>=Config::IMU_MIN_ACCURACY && d.accel_accuracy>=Config::IMU_MIN_ACCURACY;
 d.health.calibrated=d.calibrated;
 d.health.status=d.health.valid?Shared::SensorStatus::OK:Shared::SensorStatus::DEGRADED;
 if(d.orientation_valid){
  if(d.health.timestamp_ms!=d.orientation_timestamp_ms){d.health.timestamp_ms=d.orientation_timestamp_ms;++d.health.sequence;}
 }
 if(!d.health.valid && now-started>1000){d.health.status=Shared::SensorStatus::TIMEOUT;}
 // Phase 3: no repeated begin_I2C after a stream timeout; preserve evidence.
 Shared::imu.write(d);
}
}
