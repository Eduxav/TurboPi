#!/usr/bin/env python3
# encoding: utf-8
# stm32 python sdk
import enum
import time
import copy
import queue
import struct
import serial
import threading
from smbus2 import SMBus, i2c_msg
import sys
import smbus
import math

class PacketControllerState(enum.IntEnum):
    # 通信协议的格式
    # 0xAA 0x55 Length Function ID Data Checksum
    PACKET_CONTROLLER_STATE_STARTBYTE1 = 0
    PACKET_CONTROLLER_STATE_STARTBYTE2 = 1
    PACKET_CONTROLLER_STATE_LENGTH = 2
    PACKET_CONTROLLER_STATE_FUNCTION = 3
    PACKET_CONTROLLER_STATE_ID = 4
    PACKET_CONTROLLER_STATE_DATA = 5
    PACKET_CONTROLLER_STATE_CHECKSUM = 6

class PacketFunction(enum.IntEnum):
    # 可通过串口实现的控制功能
    PACKET_FUNC_SYS = 0
    PACKET_FUNC_LED = 1  # LED控制
    PACKET_FUNC_BUZZER = 2  # 蜂鸣器控制
    PACKET_FUNC_MOTOR = 3  # 电机控制
    PACKET_FUNC_PWM_SERVO = 4  # PWM舵机控制, 板子上从里到外依次为1-4
    PACKET_FUNC_BUS_SERVO = 5  # 总线舵机控制
    PACKET_FUNC_KEY = 6  # 按键获取
    PACKET_FUNC_IMU = 7  # IMU获取
    PACKET_FUNC_GAMEPAD = 8  # 手柄获取
    PACKET_FUNC_SBUS = 9  # 航模遥控获取
    PACKET_FUNC_OLED = 10 # OLED 显示内容设置
    PACKET_FUNC_RGB = 11 # 设置RGB颜色
    PACKET_FUNC_SONAR = 12   # leitura do sonar
    PACKET_FUNC_GROUND = 13  # sensor inferior
    PACKET_FUNC_NONE = 14

class PacketReportKeyEvents(enum.IntEnum):
    # 按键的不同状态
    KEY_EVENT_PRESSED = 0x01
    KEY_EVENT_LONGPRESS = 0x02
    KEY_EVENT_LONGPRESS_REPEAT = 0x04
    KEY_EVENT_RELEASE_FROM_LP = 0x08
    KEY_EVENT_RELEASE_FROM_SP = 0x10
    KEY_EVENT_CLICK = 0x20
    KEY_EVENT_DOUBLE_CLICK= 0x40
    KEY_EVENT_TRIPLE_CLICK = 0x80

crc8_table = [
    0, 94, 188, 226, 97, 63, 221, 131, 194, 156, 126, 32, 163, 253, 31, 65,
    157, 195, 33, 127, 252, 162, 64, 30, 95, 1, 227, 189, 62, 96, 130, 220,
    35, 125, 159, 193, 66, 28, 254, 160, 225, 191, 93, 3, 128, 222, 60, 98,
    190, 224, 2, 92, 223, 129, 99, 61, 124, 34, 192, 158, 29, 67, 161, 255,
    70, 24, 250, 164, 39, 121, 155, 197, 132, 218, 56, 102, 229, 187, 89, 7,
    219, 133, 103, 57, 186, 228, 6, 88, 25, 71, 165, 251, 120, 38, 196, 154,
    101, 59, 217, 135, 4, 90, 184, 230, 167, 249, 27, 69, 198, 152, 122, 36,
    248, 166, 68, 26, 153, 199, 37, 123, 58, 100, 134, 216, 91, 5, 231, 185,
    140, 210, 48, 110, 237, 179, 81, 15, 78, 16, 242, 172, 47, 113, 147, 205,
    17, 79, 173, 243, 112, 46, 204, 146, 211, 141, 111, 49, 178, 236, 14, 80,
    175, 241, 19, 77, 206, 144, 114, 44, 109, 51, 209, 143, 12, 82, 176, 238,
    50, 108, 142, 208, 83, 13, 239, 177, 240, 174, 76, 18, 145, 207, 45, 115,
    202, 148, 118, 40, 171, 245, 23, 73, 8, 86, 180, 234, 105, 55, 213, 139,
    87, 9, 235, 181, 54, 104, 138, 212, 149, 203, 41, 119, 244, 170, 72, 22,
    233, 183, 85, 11, 136, 214, 52, 106, 43, 117, 151, 201, 74, 20, 246, 168,
    116, 42, 200, 150, 21, 75, 169, 247, 182, 232, 10, 84, 215, 137, 107, 53
]

def checksum_crc8(data):
    # 校验
    check = 0
    for b in data:
        check = crc8_table[check ^ b]
    return check & 0x00FF

class SBusStatus:
    def __init__(self):
        self.channels = [0] * 16;
        self.channel_17 = False
        self.channel_18 = False
        self.signal_loss = True
        self.fail_safe = False

class Board:
    buttons_map = {
            'GAMEPAD_BUTTON_MASK_L2':        0x0001,
            'GAMEPAD_BUTTON_MASK_R2':        0x0002,
            'GAMEPAD_BUTTON_MASK_SELECT':    0x0004,
            'GAMEPAD_BUTTON_MASK_START':     0x0008,
            'GAMEPAD_BUTTON_MASK_L3':        0x0020,
            'GAMEPAD_BUTTON_MASK_R3':        0x0040,
            'GAMEPAD_BUTTON_MASK_CROSS':     0x0100,
            'GAMEPAD_BUTTON_MASK_CIRCLE':    0x0200,
            'GAMEPAD_BUTTON_MASK_SQUARE':    0x0800,
            'GAMEPAD_BUTTON_MASK_TRIANGLE':  0x1000,
            'GAMEPAD_BUTTON_MASK_L1':        0x4000,
            'GAMEPAD_BUTTON_MASK_R1':        0x8000
    }
    __units = {"mm":0, "cm":1}
    __dist_reg = 0

    __RGB_MODE = 2
    __RGB1_R = 3
    __RGB1_G = 4
    __RGB1_B = 5
    __RGB2_R = 6
    __RGB2_G = 7
    __RGB2_B = 8

    __RGB1_R_BREATHING_CYCLE = 9
    __RGB1_G_BREATHING_CYCLE = 10
    __RGB1_B_BREATHING_CYCLE = 11
    __RGB2_R_BREATHING_CYCLE = 12
    __RGB2_G_BREATHING_CYCLE = 13
    __RGB2_B_BREATHING_CYCLE = 14

       
    def __init__(self, device="/dev/serial0", baudrate=1000000, timeout=.5):
            


        a=67
        b=59
        wheel_diameter=65
        self.a = a
        self.b = b
        self.wheel_diameter = wheel_diameter
        self.velocity = 0
        self.direction = 0
        self.angular_rate = 0
        address=0x78
        bus=1
        self.Infra4_address = address
        self.bus = SMBus(bus)
        self.i2c_addr = 0x77
        self.i2c = 1
        try:
            # 1. Manda comando de medição
            self.bus.i2c_rdwr(i2c_msg.write(self.i2c_addr, [0x00, 0x51]))
            # 2. Espera a medição (~70-100 ms)
            time.sleep(0.1)
            # 3. Aponta para o registrador 0x02
            self.bus.i2c_rdwr(i2c_msg.write(self.i2c_addr, [0x02]))
        except BaseException as e:
            print(e)
        self.Pixels = [0,0]
        self.RGBMode = 0
        self.enable_recv = False
        self.frame = []
        self.recv_count = 0

        self.port = serial.Serial(None, baudrate, timeout=timeout)
        self.port.rts = False
        self.port.dtr = False
        self.port.setPort(device)
        self.port.open()

        self.state = PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE1
        self.servo_read_lock = threading.Lock()
        self.pwm_servo_read_lock = threading.Lock()
        
        self.sys_queue = queue.Queue(maxsize=1)
        self.bus_servo_queue = queue.Queue(maxsize=1)
        self.pwm_servo_queue = queue.Queue(maxsize=1)
        self.key_queue = queue.Queue(maxsize=1)
        self.imu_queue = queue.Queue(maxsize=1)
        self.gamepad_queue = queue.Queue(maxsize=1)
        self.sbus_queue = queue.Queue(maxsize=1)
        self.sonar_queue = queue.Queue(maxsize=1)
        self.ground_queue = queue.Queue(maxsize=1)
        self._v1_f = 0
        self._v2_f = 0
        self._v3_f = 0
        self._v4_f = 0

        self._last_time = time.time()

        # limites

        self.parsers = {
            PacketFunction.PACKET_FUNC_SYS: self.packet_report_sys,
            PacketFunction.PACKET_FUNC_KEY: self.packet_report_key,
            PacketFunction.PACKET_FUNC_IMU: self.packet_report_imu,
            PacketFunction.PACKET_FUNC_GAMEPAD: self.packet_report_gamepad,
            PacketFunction.PACKET_FUNC_BUS_SERVO: self.packet_report_serial_servo,
            PacketFunction.PACKET_FUNC_SBUS: self.packet_report_sbus,
            PacketFunction.PACKET_FUNC_PWM_SERVO: self.packet_report_pwm_servo,
            PacketFunction.PACKET_FUNC_SONAR: self.packet_report_sonar,
            PacketFunction.PACKET_FUNC_GROUND: self.packet_report_ground
        }

        threading.Thread(target=self.recv_task, daemon=True).start()
        time.sleep(0.1)
    def _slew(self, target, current, max_delta):
        if target > current:
            return min(target, current + max_delta)
        else:
            return max(target, current - max_delta)
    def packet_report_sys(self, data):
        try:
            self.sys_queue.put_nowait(data)
        except queue.Full:
            pass

    def packet_report_key(self, data):
        try:
            self.key_queue.put_nowait(data)
        except queue.Full:
            pass

    def packet_report_imu(self, data):
        try:
            self.imu_queue.put_nowait(data)
        except queue.Full:
            pass

    def packet_report_gamepad(self, data):
        try:
            self.gamepad_queue.put_nowait(data)
        except queue.Full:
            pass

    def packet_report_serial_servo(self, data):
        try:
            self.bus_servo_queue.put_nowait(data)
        except queue.Full:
            pass

    def packet_report_pwm_servo(self, data):
        try:
            self.pwm_servo_queue.put_nowait(data)
        except queue.Full:
            pass

    def packet_report_sbus(self, data):
        try:
            self.sbus_queue.put_nowait(data)
        except queue.Full:
            pass
            
    def packet_report_sonar(self, data):
        print("SONAR RAW:", list(data))  # debug

        try:
            self.sonar_queue.put_nowait(data)
        except queue.Full:
            pass

    def packet_report_ground(self, data):
        print("GROUND RAW:", list(data))  # debug

        try:
            self.ground_queue.put_nowait(data)
        except queue.Full:
            pass


    def get_battery(self):
        if self.enable_recv:
            try:
                data = self.sys_queue.get(block=False)
                if data[0] == 0x04:
                    return struct.unpack('<H', data[1:])[0]
                else:
                    None
            except queue.Empty:
                return None
        else:
            # print('enable reception first!')
            return None

    def get_button(self):
        if self.enable_recv:
            try:
                data = self.key_queue.get(block=False)
                key_id = data[0]
                key_event = PacketReportKeyEvents(data[1])
                if key_event == PacketReportKeyEvents.KEY_EVENT_CLICK:
                    return key_id, 0
                elif key_event == PacketReportKeyEvents.KEY_EVENT_PRESSED:
                    return key_id, 1
            except queue.Empty:
                return None
        else:
            # print('enable reception first!')
            return None

    def get_imu(self):
        if self.enable_recv:
            try:
                # ax, ay, az, gx, gy, gz
                return struct.unpack('<6f', self.imu_queue.get(block=False))
            except queue.Empty:
                return None
        else:
            # print('enable reception first!')
            return None

    def get_gamepad(self):
        if self.enable_recv:
            try:
                # buttons, hat, lx, ly, rx, ry
                gamepad_data = struct.unpack("<HB4b", self.gamepad_queue.get(block=False))
                # 'lx', 'ly', 'rx', 'ry', 'r2', 'l2', 'hat_x', 'hat_y'
                axes = [0, 0, 0, 0, 0, 0, 0, 0]
                # 'cross', 'circle', '', 'square', 'triangle', '', 'l1', 'r1', 'l2', 'r2', 'select', 'start', '', 'l3', 'r3', ''
                buttons = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] 
                for b in self.buttons_map:
                    if self.buttons_map[b] & gamepad_data[0]:
                        if b == 'GAMEPAD_BUTTON_MASK_R2':
                            axes[4] = 1
                        elif b == 'GAMEPAD_BUTTON_MASK_L2':
                            axes[5] = 1
                        elif b == 'GAMEPAD_BUTTON_MASK_CROSS':
                            buttons[0] = 1
                        elif b == 'GAMEPAD_BUTTON_MASK_CIRCLE':
                            buttons[1] = 1
                        elif b == 'GAMEPAD_BUTTON_MASK_SQUARE':
                            buttons[3] = 1
                        elif b == 'GAMEPAD_BUTTON_MASK_TRIANGLE':
                            buttons[4] = 1
                        elif b == 'GAMEPAD_BUTTON_MASK_L1':
                            buttons[6] = 1
                        elif b == 'GAMEPAD_BUTTON_MASK_R1':
                            buttons[7] = 1
                        elif b == 'GAMEPAD_BUTTON_MASK_SELECT':
                            buttons[10] = 1
                        elif b == 'GAMEPAD_BUTTON_MASK_START':
                            buttons[11] = 1
               
                if gamepad_data[2] > 0:
                    axes[0] = -gamepad_data[2] / 127
                elif gamepad_data[2] < 0:
                    axes[0] = -gamepad_data[2] / 128

                if gamepad_data[3] > 0:
                    axes[1] = gamepad_data[3] / 127
                elif gamepad_data[3] < 0:
                    axes[1] = gamepad_data[3] / 128

                if gamepad_data[4] > 0:
                    axes[2] = -gamepad_data[4] / 127
                elif gamepad_data[4] < 0:
                    axes[2] = -gamepad_data[4] / 128

                if gamepad_data[5] > 0:
                    axes[3] = gamepad_data[5] / 127
                elif gamepad_data[5] < 0:
                    axes[3] = gamepad_data[5] / 128
            
                if gamepad_data[1] == 9:
                    axes[6] = 1
                elif gamepad_data[1] == 13:
                    axes[6] = -1
                
                if gamepad_data[1] == 11:
                    axes[7] = -1
                elif gamepad_data[1] == 15:
                    axes[7] = 1
                return axes, buttons
            except queue.Empty:
                return None
        else:
            # print('enable reception first!')
            return None

    def get_sbus(self):
        if self.enable_recv:
            try:
                sbus_data = self.sbus_queue.get(block=False)
                status = SBusStatus()
                *status.channels, ch17, ch18, sig_loss, fail_safe = struct.unpack("<16hBBBB", sbus_data)
                status.channel_17 = ch17 != 0
                status.channel_18 = ch18 != 0
                status.signal_loss = sig_loss != 0
                status.fail_safe = fail_safe != 0
                data = []
                if status.signal_loss:
                    data = 16 * [0.5]
                    data[4] = 0
                    data[5] = 0
                    data[6] = 0
                    data[7] = 0
                else:
                    for i in status.channels:
                        data.append((i - 192)/(1792 - 192))
                return data
            except queue.Empty:
                return None
        else:
            # print('enable reception first!')
            return None

    def get_sonar(self):
        """
        senão cai n I2C.
        """

        # fallback garantido
        return self.getDistance()/10

    def get_ground(self):
        if self.enable_recv:
            try:
            # supondo que envie 3 sensores digitais (esquerda, centro, direita)
                return struct.unpack('<3B', self.ground_queue.get(block=False))
            except queue.Empty:
                return None
            return None

    def buf_write(self, func, data):
        buf = [0xAA, 0x55, int(func)]
        buf.append(len(data))
        buf.extend(data)
        buf.append(checksum_crc8(bytes(buf[2:])))
        self.port.write(buf)
    
    def set_rgb(self, pixels):
        data = [0x01, len(pixels), ]
        for index, r, g, b in pixels:
            data.extend(struct.pack("<BBBB", int(index - 1), int(r), int(g), int(b)))
        self.buf_write(PacketFunction.PACKET_FUNC_RGB, data)             
   
    def set_led(self, on_time, off_time, repeat=1, led_id=1):
        on_time = int(on_time*1000)
        off_time = int(off_time*1000)
        self.buf_write(PacketFunction.PACKET_FUNC_LED, struct.pack("<BHHH", led_id, on_time, off_time, repeat))

    def set_buzzer(self, freq, on_time, off_time, repeat=1):
        on_time = int(on_time*1000)
        off_time = int(off_time*1000)
        self.buf_write(PacketFunction.PACKET_FUNC_BUZZER, struct.pack("<HHHH", freq, on_time, off_time, repeat))

    def set_motor_speed(self, speeds):
        data = [0x01, len(speeds)]
        for i in speeds:
            data.extend(struct.pack("<Bf", int(i[0] - 1), float(i[1])))
        self.buf_write(PacketFunction.PACKET_FUNC_MOTOR, data)

    def set_oled_text(self, line, text):
        data = [line, len(text)] # 子命令为 0x01 设置 SSID, 第二个字节是字符串长度，该长度包含'\0'字符串结束符
        data.extend(bytes(text, encoding='utf-8'))
        self.buf_write(PacketFunction.PACKET_FUNC_OLED, data)

    def set_rgb(self, pixels):
        data = [0x01, len(pixels), ]
        for index, r, g, b in pixels:
            data.extend(struct.pack("<BBBB", int(index - 1), int(r), int(g), int(b)))
        self.buf_write(PacketFunction.PACKET_FUNC_RGB, data)

    def set_motor_duty(self, dutys):
        data = [0x05, len(dutys)]
        for i in dutys:
            data.extend(struct.pack("<Bf", int(i[0] - 1), float(i[1])))
        self.buf_write(PacketFunction.PACKET_FUNC_MOTOR, data)

    def pwm_servo_set_position(self, duration, positions):
        duration = int(duration * 1000)
        data = [0x01, duration & 0xFF, 0xFF & (duration >> 8), len(positions)]
        for i in positions:
            data.extend(struct.pack("<BH", i[0], i[1]))
        self.buf_write(PacketFunction.PACKET_FUNC_PWM_SERVO, data)
    
    def pwm_servo_set_angle_limit(self, servo_id, limit):
        data = struct.pack("<BBHH", 0x30, servo_id, int(limit[0]), int(limit[1]))
        self.buf_write(PacketFunction.PACKET_FUNC_PWM_SERVO, data)
        
    def pwm_servo_set_offset(self, servo_id, offset):
        data = struct.pack("<BBb", 0x07, servo_id, int(offset))
        self.buf_write(PacketFunction.PACKET_FUNC_PWM_SERVO, data)

    def pwm_servo_read_and_unpack(self, servo_id, cmd, unpack):
        with self.servo_read_lock:
            self.buf_write(PacketFunction.PACKET_FUNC_PWM_SERVO, [cmd, servo_id])
            data = self.pwm_servo_queue.get(block=True)
            servo_id, cmd, info = struct.unpack(unpack, data)
            return info

    def pwm_servo_read_offset(self, servo_id):
        return self.pwm_servo_read_and_unpack(servo_id, 0x09, "<BBb")

    def pwm_servo_read_position(self, servo_id):
        return self.pwm_servo_read_and_unpack(servo_id, 0x05, "<BBH")

    def bus_servo_enable_torque(self, servo_id, enable):
        if enable:
            data = struct.pack("<BB", 0x0B, servo_id)
        else:
            data = struct.pack("<BB", 0x0C, servo_id)
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, data)
        time.sleep(0.02)

    def bus_servo_set_id(self, servo_id_now, servo_id_new):
        data = struct.pack("<BBB", 0x10, servo_id_now, servo_id_new)
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, data)
        time.sleep(0.02)

    def bus_servo_set_offset(self, servo_id, offset):
        data = struct.pack("<BBb", 0x20, servo_id, int(offset))
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, data)
        time.sleep(0.02)

    def bus_servo_save_offset(self, servo_id):
        data = struct.pack("<BB", 0x24, servo_id)
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, data)
        time.sleep(0.02)

    def bus_servo_set_angle_limit(self, servo_id, limit):
        data = struct.pack("<BBHH", 0x30, servo_id, int(limit[0]), int(limit[1]))
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, data)
        time.sleep(0.02)

    def bus_servo_set_vin_limit(self, servo_id, limit):
        data = struct.pack("<BBHH", 0x34, servo_id, int(limit[0]), int(limit[1]))
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, data)
        time.sleep(0.02)

    def bus_servo_set_temp_limit(self, servo_id, limit):
        data = struct.pack("<BBb", 0x38, servo_id, int(limit))
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, data)
        time.sleep(0.02)

    def bus_servo_stop(self, servo_id):
        data = [0x03, len(servo_id)] 
        data.extend(struct.pack("<"+'B'*len(servo_id), *servo_id))
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, data)

    def bus_servo_set_position(self, duration, positions):
        duration = int(duration * 1000)
        data = [0x01, duration & 0xFF, 0xFF & (duration >> 8), len(positions)] # 0x00 is bus servo sub command
        for i in positions:
            data.extend(struct.pack("<BH", i[0], i[1]))
        self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, data)

    def bus_servo_read_and_unpack(self, servo_id, cmd, unpack):
        with self.servo_read_lock:
            self.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, [cmd, servo_id])
            data = self.bus_servo_queue.get(block=True)
            servo_id, cmd, success, *info = struct.unpack(unpack, data)
            if success == 0:
                return info

    def bus_servo_read_id(self, servo_id=254):
        return self.bus_servo_read_and_unpack(servo_id, 0x12, "<BBbB")

    def bus_servo_read_offset(self, servo_id):
        return self.bus_servo_read_and_unpack(servo_id, 0x22, "<BBbb")

    def bus_servo_read_position(self, servo_id):
        return self.bus_servo_read_and_unpack(servo_id, 0x05, "<BBbh")

    def bus_servo_read_vin(self, servo_id):
        return self.bus_servo_read_and_unpack(servo_id, 0x07, "<BBbH")
    
    def bus_servo_read_temp(self, servo_id):
        return self.bus_servo_read_and_unpack(servo_id, 0x09, "<BBbB")

    def bus_servo_read_temp_limit(self, servo_id):
        return self.bus_servo_read_and_unpack(servo_id, 0x3A, "<BBbB")

    def bus_servo_read_angle_limit(self, servo_id):
        return self.bus_servo_read_and_unpack(servo_id, 0x32, "<BBb2H")

    def bus_servo_read_vin_limit(self, servo_id):
        return self.bus_servo_read_and_unpack(servo_id, 0x36, "<BBb2H")

    def bus_servo_read_torque_state(self, servo_id):
        return self.bus_servo_read_and_unpack(servo_id, 0x0D, "<BBbb")

    def enable_reception(self, enable=True):
        self.enable_recv = enable

    def recv_task(self):
        """
        Loop de recepção com máquina de estados:
          AA 55  [FUNC] [LEN] [DATA * LEN] [CRC8]
        CRC8 é calculado sobre FUNC+LEN+DATA (sem os start bytes).
        Requisitos:
          - self.port: serial.Serial com timeout pequeno (ex.: 0.05)
          - self.stop_event: threading.Event para parar a thread
          - self.enable_recv: bool para pausar leitura
          - self.state: estado inicial = PACKET_CONTROLLER_STATE_STARTBYTE1
          - self.parsers: dict { PacketFunction: callable(bytes_data) }
        """
        MAX_LEN = 256  # limite de payload (ajuste conforme protocolo)
        self.frame = []
        self.recv_count = 0

        while not getattr(self, "stop_event", None) or not self.stop_event.is_set():
            if not getattr(self, "enable_recv", True):
                time.sleep(0.05)
                continue
            try:
                n = getattr(self.port, "in_waiting", 0)
                recv_data = self.port.read(n or 1)  # nunca bloqueia indefinidamente
                if not recv_data:
                    # timeout da serial; apenas itere
                    continue

                for dat in recv_data:
                    # START BYTE 1
                    if self.state == PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE1:
                        if dat == 0xAA:
                            self.state = PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE2
                        # else: fica aguardando 0xAA
                        continue

                    # START BYTE 2
                    if self.state == PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE2:
                        if dat == 0x55:
                            self.state = PacketControllerState.PACKET_CONTROLLER_STATE_FUNCTION
                        else:
                            # se veio 0xAA de novo, mantenha chance de sincronizar rápido
                            self.state = (PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE2
                                          if dat == 0xAA else
                                          PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE1)
                        continue

                    # FUNCTION
                    if self.state == PacketControllerState.PACKET_CONTROLLER_STATE_FUNCTION:
                        try:
                            # valida função pelo Enum; se inválida, reseta
                            _ = PacketFunction(dat)
                            self.frame = [dat, 0]   # [func, length, ...data...]
                            self.state = PacketControllerState.PACKET_CONTROLLER_STATE_LENGTH
                        except ValueError:
                            # função desconhecida
                            self.frame = []
                            self.state = PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE1
                        continue

                    # LENGTH
                    if self.state == PacketControllerState.PACKET_CONTROLLER_STATE_LENGTH:
                        length = int(dat)
                        # sanidade
                        if length < 0 or length > MAX_LEN:
                            # comprimento absurdo → descarta quadro
                            self.frame = []
                            self.state = PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE1
                            continue
                        self.frame[1] = length
                        self.recv_count = 0
                        self.state = (PacketControllerState.PACKET_CONTROLLER_STATE_CHECKSUM
                                      if length == 0 else
                                      PacketControllerState.PACKET_CONTROLLER_STATE_DATA)
                        continue

                    # DATA
                    if self.state == PacketControllerState.PACKET_CONTROLLER_STATE_DATA:
                        self.frame.append(dat)
                        self.recv_count += 1
                        if self.recv_count >= self.frame[1]:
                            self.state = PacketControllerState.PACKET_CONTROLLER_STATE_CHECKSUM
                        continue

                    # CHECKSUM
                    if self.state == PacketControllerState.PACKET_CONTROLLER_STATE_CHECKSUM:
                        # CRC8 é calculado sobre [func, len, data...]
                        crc8 = checksum_crc8(bytes(self.frame))
                        if crc8 == dat:
                            try:
                                func = PacketFunction(self.frame[0])
                                data = bytes(self.frame[2:])  # payload
                                parser = self.parsers.get(func)
                                if parser:
                                    parser(data)
                            except Exception as e:
                                # não quebre o loop por erro do parser
                                print(f"[recv] erro no parser de {self.frame[0]}: {e}")
                        else:
                            print("[recv] falha de checksum")
                        # sempre reseta após checksum (ok ou erro)
                        self.frame = []
                        self.state = PacketControllerState.PACKET_CONTROLLER_STATE_STARTBYTE1
                        continue

            except (serial.SerialException, OSError, ValueError) as e:
                print(f"[recv] erro serial: {e!r}")
                # tenta reabrir a porta se tiver helper
                try:
                    if hasattr(self, "_open_serial"):
                        time.sleep(0.5)
                        self._open_serial()
                    else:
                        time.sleep(0.5)
                except Exception as e2:
                    print(f"[recv] falha ao reabrir porta: {e2!r}")
                    time.sleep(1.0)

        # fim do while → encerramento limpo
        try:
            if getattr(self, "port", None) and self.port.is_open:
                self.port.close()
        except Exception:
            pass
        print("recv_task: END")


    def __getattr(self, attr):
        if attr in self.__units:
            return self.__units[attr]
        if attr == "Distance":
            return self.getDistance()
        else:
            raise AttributeError('Unknow attribute : %s'%attr)

    def setRGBMode(self, mode):
        try:
            with SMBus(self.i2c) as bus:
                bus.write_byte_data(self.i2c_addr, self.__RGB_MODE, mode)
        except BaseException as e:
            print(e)

    def show(self): #占位，与扩展板RGB保持调用一致
        pass

    def numPixels(self):
        return 2

    def setPixelColor(self, index, rgb):
        color = (rgb[0] << 16) | (rgb[1] << 8) | rgb[2]
        try:
            if index != 0 and index != 1:
                return 
            start_reg = 3 if index == 0 else 6
            with SMBus(self.i2c) as bus:
                bus.write_byte_data(self.i2c_addr, start_reg, 0xFF & (color >> 16))
                bus.write_byte_data(self.i2c_addr, start_reg+1, 0xFF & (color >> 8))
                bus.write_byte_data(self.i2c_addr, start_reg+2, 0xFF & color)
                self.Pixels[index] = color
        except BaseException as e:
            print(e)

    def getPixelColor(self, index):
        if index != 0 and index != 1:
            raise ValueError("Invalid pixel index", index)
        return ((self.Pixels[index] >> 16) & 0xFF,
                (self.Pixels[index] >> 8) & 0xFF,
                self.Pixels[index] & 0xFF)

    def setBreathCycle(self, index, rgb, cycle):
        try:
            if index != 0 and index != 1:
                return
            if rgb < 0 or rgb > 2:
                return
            start_reg = 9 if index == 0 else 12
            cycle = int(cycle / 100)
            with SMBus(self.i2c) as bus:
                bus.write_byte_data(self.i2c_addr, start_reg + rgb, cycle)
        except BaseException as e:
            print(e)

    def startSymphony(self):
        self.setRGBMode(1)
        self.setBreathCycle(1,0, 2000)
        self.setBreathCycle(1,1, 3300)
        self.setBreathCycle(1,2, 4700)
        self.setBreathCycle(2,0, 4600)
        self.setBreathCycle(2,1, 2000)
        self.setBreathCycle(2,2, 3400)


    def getDistance(self):
        """
        Leitura do sonar via I2C (Hiwonder/TurboPi).
        Dispara medição a cada chamada e lê 2 bytes do registrador 0x02.
        Retorna distância em cm ou None.
        """
        dist = 99999
        try:
            with SMBus(self.i2c) as bus:
                msg = i2c_msg.write(self.i2c_addr, [0,])
                self.bus.i2c_rdwr(msg)
                read = i2c_msg.read(self.i2c_addr, 2)
                self.bus.i2c_rdwr(read)
                dist = int.from_bytes(bytes(list(read)), byteorder='little', signed=False)
                if dist > 5000:
                    dist = 5000
        except BaseException as e:
            print(e)
        return dist
    

    def readData4InfraRed(self, register=0x01):
        try:
            value = self.bus.read_byte_data(self.Infra4_address, register)
            return [True if value & v > 0 else False for v in [0x01, 0x02, 0x04, 0x08]]
        except Exception as e:
            
            return None   
    
    def reset_motors(self):
        self.set_motor_duty([[1, 0], [2, 0], [3, 0], [4, 0]])
        self._v1_f = 0.0
        self._v2_f = 0.0
        self._v3_f = 0.0
        self._v4_f = 0.0            
        self.velocity = 0
        self.direction = 0
        self.angular_rate = 0

    def set_velocity(self, velocity, direction, angular_rate, cal, fake=False):
        """
        Use coordenadas polares para controlar o movimento.

        Convenção:
          direction em graus
          velocity em mm/s
          angular_rate em rad/s

        Slew:
          limita quanto cada roda pode mudar por chamada
        """
        rad_per_deg = math.pi / 180.0

        vx = velocity * math.cos(direction * rad_per_deg)
        vy = velocity * math.sin(direction * rad_per_deg)
        vp = -angular_rate * (self.a + self.b)

        # mistura base
        v1 = float(vy + vx - vp)
        v2 = float(vy - vx + vp)
        v3 = float(vy - vx - vp)
        v4 = float(vy + vx + vp)

        # ganhos por roda
        v1 *= cal.k_m1
        v2 *= cal.k_m2
        v3 *= cal.k_m3
        v4 *= cal.k_m4

        # inicializa memória se não existir
        if not hasattr(self, "_v1_f"):
            self._v1_f = 0.0
            self._v2_f = 0.0
            self._v3_f = 0.0
            self._v4_f = 0.0

        # slew máximo por chamada
        slew_step = float(getattr(cal, "duty_slew_step", 12.0))

        def apply_slew(target: float, current: float, step: float) -> float:
            delta = target - current
            if delta > step:
                delta = step
            elif delta < -step:
                delta = -step
            return current + delta

        self._v1_f = apply_slew(v1, self._v1_f, slew_step)
        self._v2_f = apply_slew(v2, self._v2_f, slew_step)
        self._v3_f = apply_slew(v3, self._v3_f, slew_step)
        self._v4_f = apply_slew(v4, self._v4_f, slew_step)

        if fake:
            return {
                "vx": vx,
                "vy": vy,
                "vp": vp,
                "raw": [v1, v2, v3, v4],
                "slewed": [self._v1_f, self._v2_f, self._v3_f, self._v4_f],
                "slew_step": slew_step,
            }

        self.set_motor_duty([
            [1, -int(round(self._v1_f))],
            [2,  int(round(self._v2_f))],
            [3, -int(round(self._v3_f))],
            [4,  int(round(self._v4_f))]
        ])

        self.velocity = velocity
        self.direction = direction
        self.angular_rate = angular_rate
  
    def translation(self, velocity_x, velocity_y, cal, fake=False):
        velocity = math.hypot(velocity_x, velocity_y)

        direction = math.degrees(math.atan2(velocity_x, velocity_y))
        if direction < 0:
            direction += 360

        if fake:
            return velocity, direction

        return self.set_velocity(velocity, direction, 0, cal,fake=False)
   
