
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
新IMU(WT)设备类实现
替换原有的Modbus IMU系统，保持相同的功能接口
"""

import threading
import time
import serial
from serial import SerialException, EIGHTBITS, PARITY_NONE, STOPBITS_ONE
import struct
import numpy as np

# 协议常量定义
FRAME_HEAD = 0xfc   # 十进制：252
FRAME_END = 0xfd
TYPE_IMU = 0x40     # 十进制：64
TYPE_AHRS = 0x41    # 十进制：65
TYPE_INSGPS = 0x42
TYPE_GEODETIC_POS = 0x5c
TYPE_GROUND = 0xf0  # 十进制：240
TYPE_SYS_STATE = 0x50
TYPE_BODY_ACCELERATION = 0x62
TYPE_ACCELERATION = 0x61
TYPE_MSG_BODY_VEL = 0x60

# 数据长度定义
IMU_LEN = 0x38      # 56字节
AHRS_LEN = 0x30     # 48字节
INSGPS_LEN = 0x48   # 72字节
GEODETIC_POS_LEN = 0x20  # 32字节
SYS_STATE_LEN = 0x64     # 100字节
BODY_ACCELERATION_LEN = 0x10  # 16字节
ACCELERATION_LEN = 0x0c       # 12字节

PI = 3.141592653589793
DEG_TO_RAD = 0.017453292519943295
RAD_TO_DEG = 57.29577951308232


class SerialConfig:
    """串口配置类"""
    def __init__(self):
        self.portName = ''
        self.baud = 921600
        self.timeout = 1.0


class DeviceModelWT:
    """新IMU(WT)设备模型类，兼容原有接口"""
    
    def __init__(self, deviceName, portName, baud, addrLis, lean_angle, last_lean_angle, lean_angle_vel, callback_method):
        print("初始化WT IMU设备模型")
        
        # 设备基本信息
        self.deviceName = deviceName
        self.addrLis = addrLis  # 保持兼容，但实际不使用Modbus地址
        self.deviceData = {}
        self.isOpen = False
        self.loop = False
        
        # 串口配置
        self.serialConfig = SerialConfig()
        self.serialConfig.portName = portName
        self.serialConfig.baud = baud
        self.serialPort = None
        
        # 数据存储
        self.lean_angle = lean_angle
        self.last_lean_angle = last_lean_angle
        self.lean_angle_vel = lean_angle_vel
        self.callback_method = callback_method
        
        # 初始化设备数据字典（兼容原接口）
        for addr in addrLis:
            self.deviceData[addr] = {}
        
        # 数据缓存
        self.latest_imu_data = {}
        self.latest_ahrs_data = {}
        self.latest_insgps_data = {}
        
        # 线程控制
        self.read_thread = None
        self.loop_thread = None
        
        print(f"WT IMU设备初始化完成: {deviceName}, 端口: {portName}, 波特率: {baud}")
    
    def openDevice(self):
        """打开设备"""
        self.closeDevice()
        try:
            self.serialPort = serial.Serial(
                port=self.serialConfig.portName,
                baudrate=self.serialConfig.baud,
                bytesize=EIGHTBITS,
                parity=PARITY_NONE,
                stopbits=STOPBITS_ONE,
                timeout=self.serialConfig.timeout
            )
            self.isOpen = True
            print(f"{self.serialConfig.portName} 已打开，波特率: {self.serialConfig.baud}")
            
            # 启动数据接收线程
            self.read_thread = threading.Thread(target=self._readDataThread, daemon=True)
            self.read_thread.start()
            print("WT IMU设备打开成功")
            
        except SerialException as e:
            print(f"打开 {self.serialConfig.portName} 失败: {e}")
            self.isOpen = False
    
    def closeDevice(self):
        """关闭设备"""
        self.isOpen = False
        if self.serialPort is not None:
            try:
                self.serialPort.close()
                print("串口已关闭")
            except:
                pass
            self.serialPort = None
        print("WT IMU设备关闭了")
    
    def _readDataThread(self):
        """数据接收线程"""
        print("启动WT IMU数据接收线程")
        
        while self.isOpen:
            try:
                if not self.serialPort or not self.serialPort.is_open:
                    time.sleep(0.1)
                    continue
                
                # 读取帧头
                head_byte = self.serialPort.read(1)
                if len(head_byte) == 0:
                    continue
                    
                if head_byte[0] != FRAME_HEAD:
                    continue
                
                # 读取数据类型
                type_byte = self.serialPort.read(1)
                if len(type_byte) == 0:
                    continue
                
                data_type = type_byte[0]
                
                # 读取数据长度
                len_byte = self.serialPort.read(1)
                if len(len_byte) == 0:
                    continue
                
                data_len = len_byte[0]
                
                # 验证数据类型和长度的匹配
                if not self._validateDataType(data_type, data_len):
                    continue
                
                # 读取序列号和校验信息（4字节）
                header_info = self.serialPort.read(4)
                if len(header_info) != 4:
                    continue
                
                # 读取数据负载
                payload = self.serialPort.read(data_len)
                if len(payload) != data_len:
                    continue
                
                # 解析数据
                self._parseData(data_type, payload)
                
            except Exception as e:
                if self.isOpen:  # 只有在设备开启状态下才打印错误
                    print(f"WT IMU数据读取错误: {e}")
                time.sleep(0.1)
        
        print("WT IMU数据接收线程结束")
    
    def _validateDataType(self, data_type, data_len):
        """验证数据类型和长度"""
        type_len_map = {
            TYPE_IMU: IMU_LEN,
            TYPE_AHRS: AHRS_LEN,
            TYPE_INSGPS: INSGPS_LEN,
            TYPE_GEODETIC_POS: GEODETIC_POS_LEN,
            TYPE_SYS_STATE: SYS_STATE_LEN,
            TYPE_BODY_ACCELERATION: BODY_ACCELERATION_LEN,
            TYPE_ACCELERATION: ACCELERATION_LEN,
            TYPE_MSG_BODY_VEL: ACCELERATION_LEN,
        }
        
        return data_type in type_len_map and type_len_map[data_type] == data_len
    
    def _parseData(self, data_type, payload):
        """解析数据"""
        try:
            if data_type == TYPE_IMU:
                self._parseIMUData(payload)
            if data_type == TYPE_AHRS:
                self._parseAHRSData(payload)
            # elif data_type == TYPE_INSGPS:
            #     self._parseINSGPSData(payload)
            # 可以添加其他数据类型的解析
            
        except Exception as e:
            print(f"数据解析错误: {e}")
    
    def _parseIMUData(self, payload):
        """解析IMU数据"""
        if len(payload) >= 56:
            imu_data = struct.unpack('12f ii', payload[0:56])
            
            self.latest_imu_data = {
                'gyro_x': imu_data[0],      # rad/s
                'gyro_y': imu_data[1],      # rad/s  
                'gyro_z': imu_data[2],      # rad/s
                'acc_x': imu_data[3],       # m/s^2
                'acc_y': imu_data[4],       # m/s^2
                'acc_z': imu_data[5],       # m/s^2
                'mag_x': imu_data[6],       # mG
                'mag_y': imu_data[7],       # mG
                'mag_z': imu_data[8],       # mG
                'temperature': imu_data[9],
                'pressure': imu_data[10],
                'pressure_temp': imu_data[11],
                'timestamp': imu_data[12]
            }
    
    def _parseAHRSData(self, payload):
        """解析AHRS数据（最重要的姿态数据）"""
        if len(payload) >= 48:
            ahrs_data = struct.unpack('10f ii', payload[0:48])
            
            self.latest_ahrs_data = {
                'roll_speed': ahrs_data[0],    # rad/s
                'pitch_speed': ahrs_data[1],   # rad/s
                'yaw_speed': ahrs_data[2],     # rad/s
                'roll': ahrs_data[3],          # rad - 这是我们需要的倾角！
                'pitch': ahrs_data[4],         # rad
                'yaw': ahrs_data[5],           # rad
                'q1': ahrs_data[6],            # 四元数
                'q2': ahrs_data[7],
                'q3': ahrs_data[8], 
                'q4': ahrs_data[9],
                'timestamp': ahrs_data[10]
            }
            
            # 更新设备数据字典（兼容原接口）
            if len(self.addrLis) > 0:
                addr = self.addrLis[0]  # 使用第一个地址作为默认地址
                
                # 将弧度转换为度数，匹配原系统
                roll_deg = ahrs_data[3] * RAD_TO_DEG
                pitch_deg = ahrs_data[4] * RAD_TO_DEG
                yaw_deg = ahrs_data[5] * RAD_TO_DEG
                
                # 更新设备数据（兼容原接口命名）
                self.deviceData[addr]["AngX"] = round(roll_deg, 3)   # Roll -> AngX
                self.deviceData[addr]["AngY"] = round(pitch_deg, 3)
                self.deviceData[addr]["AngZ"] = round(yaw_deg, 3)
                
                # 添加AHRS角速度数据
                self.deviceData[addr]["AsX"] = round(ahrs_data[0] * RAD_TO_DEG, 3)  # 转换为度/秒
                self.deviceData[addr]["AsY"] = round(ahrs_data[1] * RAD_TO_DEG, 3)
                self.deviceData[addr]["AsZ"] = round(ahrs_data[2] * RAD_TO_DEG, 3)

                # 添加AHRS时间戳
                self.deviceData[addr]["Timestamp_AHRS"] = ahrs_data[10]
                
                # 如果有IMU数据，也添加加速度
                if self.latest_imu_data:
                    # 原始陀螺仪角速度（保留原始协议单位 rad/s）
                    self.deviceData[addr]["GyroX"] = round(self.latest_imu_data['gyro_x'], 6)
                    self.deviceData[addr]["GyroY"] = round(self.latest_imu_data['gyro_y'], 6)
                    self.deviceData[addr]["GyroZ"] = round(self.latest_imu_data['gyro_z'], 6)

                    # 线加速度
                    self.deviceData[addr]["AccX"] = round(self.latest_imu_data['acc_x'], 3)
                    self.deviceData[addr]["AccY"] = round(self.latest_imu_data['acc_y'], 3)
                    self.deviceData[addr]["AccZ"] = round(self.latest_imu_data['acc_z'], 3)
                    self.deviceData[addr]["Temperature"] = round(self.latest_imu_data['temperature'], 3)

                    # 添加IMU时间戳
                    self.deviceData[addr]["Timestamp_IMU"] = self.latest_imu_data['timestamp']
                # 如果没有，则置零
                else:
                    self.deviceData[addr]["GyroX"] = 0.0
                    self.deviceData[addr]["GyroY"] = 0.0
                    self.deviceData[addr]["GyroZ"] = 0.0
                    self.deviceData[addr]["AccX"] = 0.0
                    self.deviceData[addr]["AccY"] = 0.0
                    self.deviceData[addr]["AccZ"] = 9.8
                    self.deviceData[addr]["Temperature"] = 0.0
                    self.deviceData[addr]["Timestamp_IMU"] = self.deviceData[addr]["Timestamp_AHRS"]
                
                # 触发回调函数
                if self.callback_method:
                    self.callback_method(self)
    
    def _parseINSGPSData(self, payload):
        """解析INSGPS数据"""
        if len(payload) >= 72:
            insgps_data = struct.unpack('16f ii', payload[0:72])
            
            self.latest_insgps_data = {
                'body_vel_x': insgps_data[0],   # m/s
                'body_vel_y': insgps_data[1],   # m/s
                'body_vel_z': insgps_data[2],   # m/s
                'body_acc_x': insgps_data[3],   # m/s^2
                'body_acc_y': insgps_data[4],   # m/s^2
                'body_acc_z': insgps_data[5],   # m/s^2
                'pos_north': insgps_data[6],    # m
                'pos_east': insgps_data[7],     # m
                'pos_down': insgps_data[8],     # m
                'vel_north': insgps_data[9],    # m/s
                'vel_east': insgps_data[10],    # m/s
                'vel_down': insgps_data[11],    # m/s
                'acc_north': insgps_data[12],   # m/s^2
                'acc_east': insgps_data[13],    # m/s^2
                'acc_down': insgps_data[14],    # m/s^2
                'altitude': insgps_data[15],    # m
                'timestamp': insgps_data[16]
            }
    
    # 兼容原接口的方法
    def set(self, ADDR, key, value):
        """设置设备数据（兼容原接口）"""
        if ADDR in self.deviceData:
            self.deviceData[ADDR][key] = value
    
    def get(self, ADDR, key):
        """获取设备数据（兼容原接口）"""
        if ADDR in self.deviceData:
            if key in self.deviceData[ADDR]:
                return self.deviceData[ADDR][key]
        return None
    
    def remove(self, ADDR, key):
        """删除设备数据（兼容原接口）"""
        if ADDR in self.deviceData:
            if key in self.deviceData[ADDR]:
                del self.deviceData[ADDR][key]
    
    def startLoopRead(self):
        """开始循环读取（兼容原接口）"""
        self.loop = True
        print("WT IMU循环读取已启动（数据通过回调自动更新）")
        
        # 由于WT IMU是主动发送数据，这里只需要保持循环状态
        self.loop_thread = threading.Thread(target=self._loopMonitor, daemon=True)
        self.loop_thread.start()
    
    def _loopMonitor(self):
        """循环监控线程"""
        while self.loop and self.isOpen:
            time.sleep(1.0)  # WT IMU自动发送数据，无需主动请求
        print("WT IMU循环监控结束")
    
    def stopLoopRead(self):
        """停止循环读取（兼容原接口）"""
        self.loop = False
        print("WT IMU循环读取已停止")
    
    # 以下方法为兼容原接口，但在WT IMU中不需要实现
    def readReg(self, ADDR, regAddr, regCount):
        """读取寄存器（兼容接口，WT IMU不需要）"""
        pass
    
    def writeReg(self, ADDR, regAddr, sValue):
        """写入寄存器（兼容接口，WT IMU不需要）"""
        pass
    
    def unlock(self, ADDR):
        """解锁（兼容接口，WT IMU不需要）"""
        pass
    
    def save(self, ADDR):
        """保存（兼容接口，WT IMU不需要）"""
        pass
    
    def sendData(self, data):
        """发送数据（兼容接口）"""
        if self.serialPort and self.serialPort.is_open:
            try:
                self.serialPort.write(data)
            except Exception as e:
                print(f"发送数据失败: {e}")
    
    def get_crc(self, datas, dlen):
        """CRC校验（兼容接口，WT IMU协议中不需要）"""
        return 0
    
    # 新增方法：获取最新数据
    def getLatestIMUData(self):
        """获取最新IMU数据"""
        return self.latest_imu_data.copy()
    
    def getLatestAHRSData(self):
        """获取最新AHRS数据"""
        return self.latest_ahrs_data.copy()
    
    def getLatestINSGPSData(self):
        """获取最新INSGPS数据"""
        return self.latest_insgps_data.copy()


# 为了完全兼容，创建一个别名
DeviceModel = DeviceModelWT
