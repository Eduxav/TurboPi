import time
from esp32_bridge import ESP32Bridge
from esp32_adapters import ESP32IMU,ESP32Battery,ESP32Bumpers,ESP32Encoders
b=ESP32Bridge(); imu=ESP32IMU(b); bat=ESP32Battery(b); sw=ESP32Bumpers(b); enc=ESP32Encoders(b)
b.start()
try:
    time.sleep(4); print('ZERO:',imu.zero_yaw(),enc.zero_reference())
    for i in range(60):
        print(i+1,'IMU',imu.sample(),'BAT',bat.sample(),'SW',sw.update(),'ENC',enc.sample(),flush=True); time.sleep(1)
finally:
    b.stop(); print('FINAL STOP:',b.snapshot()['stop_requested'])
