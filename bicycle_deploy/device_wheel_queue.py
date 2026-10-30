import device_imu
import serial
import time
import threading
import logging
from serial import SerialException
from collections import deque
from threading import Lock

# control_reg_addr = [
#     'heart_beat': 0x1770,
#     'duty_cycle': 0x1775
# ]

class DeviceWheel(device_imu.DeviceModel):
    def __init__(
        self,
        deviceName,
        portName,
        baud,
        addrLis,
        frame_lin_vel,
        callback_method,
        wheel_rpm=None,
        wheel_timestamp_ns=None,
        wheel_system_timestamp_ns=None,
        read_interval_s=0.5,
    ):
        print("初始化设备模型")
        # 设备名称（自定义） Device Name
        self.deviceName = deviceName
        # 串口号 Serial port number
        self.serialConfig.portName = portName
        # 串口波特率 baud
        self.serialConfig.baud = baud
        # modbus ID 设备地址
        self.addrLis = addrLis
        self.deviceData = {}
        # 车身速度
        self.frame_lin_vel = frame_lin_vel
        self.wheel_rpm = wheel_rpm
        self.wheel_timestamp_ns = wheel_timestamp_ns
        self.wheel_system_timestamp_ns = wheel_system_timestamp_ns
        self.latest_rpm = 0.0
        self.latest_timestamp_ns = 0
        self.latest_system_timestamp_ns = 0
        self.read_interval_s = read_interval_s
        # 数据回调方法 Data callback method
        self.callback_method = callback_method
        # 初始化设备数据字典 Initialize device data dictionary
        for addr in addrLis:
            self.deviceData[addr] = {}
        self.default_duty_cycle = 10
        self.default_current = 100

        # 初始化消息队列
        self.send_queue = deque(maxlen=5)  
        self.send_lock = Lock()  
        self.expected_response = None  
        self.response_event = threading.Event()  
        self.response_timeout = 0.1  # 100ms timeout (115200 baud 正常响应 <5ms)  
    
    # region open and loop read
    def openDevice(self):
        self.closeDevice()
        try:
            self.serialPort = serial.Serial(self.serialConfig.portName, self.serialConfig.baud, timeout=0.5)
            self.isOpen = True
            print("{}已打开".format(self.serialConfig.portName))
            # 开启一个线程持续监听串口数据 Start a thread to continuously listen to serial port data
            t = threading.Thread(target=self.readDataTh, args=("Data-Received-Thread", 10,))
            t.start()
            print("设备打开成功")
        except SerialException:
            print("打开" + self.serialConfig.portName + "失败")

    def readDataTh(self, threadName, delay):
        print("启动" + threadName)
        recv_buf = bytearray()
        while self.isOpen:
            try:
                tLen = self.serialPort.inWaiting()
                if tLen > 0:
                    recv_buf.extend(self.serialPort.read(tLen))
                    self._parse_modbus_buffer(recv_buf)
                else:
                    time.sleep(0.001)
            except Exception as ex:
                print(ex)

    def _parse_modbus_buffer(self, buf):
        """从持久缓冲区中逐帧解析 Modbus RTU 响应，解决粘包和拆包问题。"""
        # 读取响应 (0x04): addr(1) + fc(1) + byteCount(1) + data(2) + crc(2) = 7 字节
        # 写入响应 (0x06): addr(1) + fc(1) + regAddr(2) + value(2) + crc(2) = 8 字节
        while len(buf) >= 5:
            if len(buf) >= 7 and buf[1] == 0x04:
                self._process_rpm_frame(buf[:7])
                del buf[:7]
            elif len(buf) >= 8 and buf[1] == 0x06:
                del buf[:8]  # 写入响应（心跳/控制），跳过
            elif buf[1] in (0x04, 0x06):
                break  # 帧不完整，等下次读入更多字节
            else:
                del buf[:1]  # 无法识别的字节，跳过重新对齐
        # 防止缓冲区无限增长
        if len(buf) > 256:
            buf.clear()

    def _process_rpm_frame(self, frame):
        """处理一帧完整的转速读取响应。"""
        rpm = ((frame[3] << 8) | frame[4]) / 50
        lin_vel_m = rpm * 0.0346
        lin_vel_km = lin_vel_m * 3.6
        if lin_vel_m < 0.0:
            lin_vel_m = 0.0
        self.frame_lin_vel.value = lin_vel_m
        self.latest_rpm = rpm
        self.latest_timestamp_ns = time.monotonic_ns()
        self.latest_system_timestamp_ns = time.time_ns()
        if self.wheel_rpm is not None:
            self.wheel_rpm.value = rpm
        if self.wheel_timestamp_ns is not None:
            self.wheel_timestamp_ns.value = self.latest_timestamp_ns
        if self.wheel_system_timestamp_ns is not None:
            self.wheel_system_timestamp_ns.value = self.latest_system_timestamp_ns
        print('Current rpm: ', rpm, '\t Vel: ', f'{lin_vel_m:.3f}', 'm/s = ',
              f'{lin_vel_km:.3f}', 'km/h', end='\r')  

    def _validate_response(self, data):  
        # Basic Modbus response validation  
        if len(data) < self.expected_response['min_length']:  
            return False  
        if data[0] != self.expected_response['device_id']:  
            return False  
        if data[1] != self.expected_response['function_code']:  
            return False  
        # Add CRC validation here if needed  
        return True
    
    def startLoopRead(self):
        # 循环读取控制
        self.loop = True
        # 开启读取线程 Enable read thread
        t = threading.Thread(target=self.loopRead, args=())
        t.start()
    
    def loopRead(self):
        print("循环读取开始")
        while self.loop:
            for addr in self.addrLis:
                # 直接写串口，绕过 send_queue，确保读取请求不被丢弃
                read_cmd = bytes(self.get_readBytes(addr, 0x138A, 1))
                try:
                    with self.send_lock:
                        self.serialPort.write(read_cmd)
                except Exception:
                    pass
                time.sleep(self.read_interval_s)
        print("循环读取结束")
    
    def readReg(self, ADDR, regAddr, regCount):
        # 从指令中获取起始寄存器 （处理回传数据需要用到） Get start register from instruction
        self.statReg = regAddr
        # 封装读取指令并向串口发送数据 Encapsulate read instructions and send data to the serial port
        # print("读取寄存器")
        self.sendData(self.get_readBytes(ADDR, regAddr, regCount))
    
    def get_readBytes(self, devid, regAddr, regCount):
        # 初始化
        tempBytes = [None] * 8
        # 设备modbus地址
        tempBytes[0] = devid
        # 读取功能码
        tempBytes[1] = 0x04
        # 寄存器高8位
        tempBytes[2] = regAddr >> 8
        # 寄存器低8位
        tempBytes[3] = regAddr & 0xff
        # 读取寄存器个数高8位
        tempBytes[4] = regCount >> 8
        # 读取寄存器个数低8位
        tempBytes[5] = regCount & 0xff
        # 获得CRC校验
        tempCrc = self.get_crc(tempBytes, len(tempBytes) - 2)
        # CRC校验高8位
        tempBytes[6] = tempCrc >> 8
        # CRC校验低8位
        tempBytes[7] = tempCrc & 0xff
        return tempBytes
    # endregion
    
    # region start threads
    def startDataSend(self):
        t_heart_beat = threading.Thread(target=self.heartBeatThread, args=())
        t_heart_beat.start()
        print("心跳线程启动成功")

        # t_duty_cycle = threading.Thread(target=self.dutyCycleThread, args=(0,))    # 50-100 is fine, bigger duty cycle bigger force and faster
        # t_duty_cycle.start()
        # print("占空比线程启动成功")
        # t_duty_cycle.join()

        # t_current = threading.Thread(target=self.currentThread, args=(100,))        # around 100 is fine
        # t_current.start()
        # print("电流控制线程启动成功")
        # t_current.join()

        # t_rpm = threading.Thread(target=self.rpmThread, args=(1000,))
        # t_rpm.start()
        # print("转速控制线程启动成功")
        # t_rpm.join()

        # t_position = threading.Thread(target=self.positionThread, args=(0,))
        # t_position.start()
        # print("位置控制线程启动成功")
        # t_position.join()

        # Start send thread  
        send_thread = threading.Thread(target=self._send_worker)  
        send_thread.start()
    # endregion

    # region Heartbeat Thread
    def heartBeatThread(self):
        heart_beat_reg = 1
        ref_time = time.time()
        while True:
            if time.time() - ref_time > 0.3:
                # heart_beat_reg = self.setHeartBeat(heart_beat_reg)
                self.writeReg(0x01, 0x1770, heart_beat_reg, write_reg_type='heartbeat')
                heart_beat_reg += 1
                ref_time = time.time()
            time.sleep(0.3)
    
    def setHeartBeat(self, reg):
        # send heart beat signal
        # data format: 01 06 17 70 00 01 + CRC
        ADDR = 0x01
        regAddr = 0x1770
        sValue = reg #.to_bytes(1, byteorder='big')
        # print("发送心跳信号")
        self.writeReg(ADDR, regAddr, sValue, write_reg_type='heartbeat')
        # log success
        # logging.info("Heart beat signal sent.")
        return reg + 1
    # endregion
    
    # region Duty Cycle Thread
    def dutyCycleThread(self, duty_cycle):
        # duty_cycle ranges from -1000 to 1000, means -100% to 100%
        # time.sleep(0.7)
        ADDR = 0x01
        regAddr = 0x1775
        sValue = duty_cycle #.to_bytes(1, byteorder='big')
        print("设置占空比")
        self.writeReg(ADDR, regAddr, sValue, write_reg_type='duty_cycle')
        print("Duty cycle set to {}.".format(duty_cycle))
        # time.sleep(0.1)
    # endregion

    # region current thread
    def currentThread(self, current):
        # duty_cycle ranges from -1000 to 1000, means -100% to 100%
        # time.sleep(0.3)
        ADDR = 0x01
        regAddr = 0x1772
        sValue = current #.to_bytes(1, byteorder='big')
        print("设置电流")
        self.writeReg(ADDR, regAddr, self.default_current, write_reg_type='current')
        logging.info("Current set to {}.".format(current))
        # time.sleep(1.5)
        self.writeReg(ADDR, regAddr, sValue, write_reg_type='current')
        # time.sleep(1)
    # endregion

    # region rpm Thread
    # def rpmThread(self, rpm):
    #     # rpm usually set to 1500
    #     # time.sleep(1.5)
    #     ADDR = 0x01
    #     regAddr = 0x1773
    #     sValue = rpm #.to_bytes(1, byteorder='big')
    #     print("设置转速")
    #     self.writeReg(ADDR, regAddr, sValue, write_reg_type='rpm')
    #     logging.info("RPM set to {}.".format(rpm))
    #     # time.sleep(0.1)
    # endregion

    # region position Thread
    # def positionThread(self, position):
    #     # position ranges from -1000 to 1000, means -100% to 100%
    #     # time.sleep(0.3)
    #     ADDR = 0x01
    #     regAddr = 0x1776
    #     sValue = position #.to_bytes(1, byteorder='big')
    #     print("设置位置")
    #     self.writeReg(ADDR, regAddr, sValue, write_reg_type='position')
    #     logging.info("Position set to {}.".format(position))
    #     # time.sleep(0.1)
    # endregion
    
    # region Ctrl Mode
    def set_control_mode(self, mode):
        if mode == 'duty_cycle':
            self.sendData(self.get_writeBytes(0x01, 0x1771, 2))
        elif mode == 'current':
            self.sendData(self.get_writeBytes(0x01, 0x1771, 0))
        elif mode == 'rpm':
            self.sendData(self.get_writeBytes(0x01, 0x1771, 1))
        elif mode == 'brake':
            self.sendData(self.get_writeBytes(0x01, 0x1771, 6))
        elif mode == 'position':
            self.sendData(self.get_writeBytes(0x01, 0x1771, 3))
    
    # region Write Register
    def writeReg(self, ADDR, regAddr, sValue, write_reg_type):
        # 解锁 unlock
        # self.unlock(ADDR)
        # 延迟100ms Delay 100ms
        # time.sleep(0.1)
        # 封装写入指令并向串口发送数据
        if write_reg_type == 'heartbeat':
            self.sendData(self.get_writeBytes(ADDR, regAddr, sValue))
        elif write_reg_type == 'duty_cycle':
            # duty_cycle_code = 2
            # self.sendData(self.get_writeBytes(ADDR, 0x1771, duty_cycle_code))
            self.sendData(self.get_writeBytes(ADDR, regAddr, sValue))
            # print('send duty cycle: ', sValue)
        elif write_reg_type == 'current':       # 电流控制不好用，建议占空比
            # current_code = 0
            # self.sendData(self.get_writeBytes(ADDR, 0x1771, current_code))
            self.sendData(self.get_writeBytes(ADDR, regAddr, sValue))
            # print('send current: ', sValue)
        elif write_reg_type == 'rpm':
            # rpm_code = 1
            # self.sendData(self.get_writeBytes(ADDR, 0x1771, rpm_code))
            self.sendData(self.get_writeBytes_multi(ADDR, regAddr, sValue))
        elif write_reg_type == 'brake':
            # brake_code = 6
            # self.sendData(self.get_writeBytes(ADDR, 0x1771, brake_code))
            self.sendData(self.get_writeBytes(ADDR, regAddr, sValue))
            # print('send brake value: ', sValue)
        elif write_reg_type == 'position':
            # position_code = 3
            # self.sendData(self.get_writeBytes(ADDR, 0x1771, position_code))
            # 位置指令仅在模式切换的那一刻生成一段路径规划，即控制位置之前需要把模式切换到空模式
            # 首先设置空模式
            self.sendData(self.get_writeBytes(0x01, 0x1771, -1))
            # 设置位置数据
            self.sendData(self.get_writeBytes_multi(ADDR, regAddr, sValue))
            # 设置位置控制模式
            self.sendData(self.get_writeBytes(0x01, 0x1771, 3))
            # print('send position value: ', sValue)
    
    def sendData(self, data):  
        self.send_queue.append({  
            'data': bytes(data),  
            'expect_callback': self._create_expected_pattern(data)  
        })  

    def _create_expected_pattern(self, data):  
        # Create expected response pattern based on Modbus protocol  
        # Example: Check device ID and function code  
        return {  
            'min_length': 5,  # Minimum Modbus response length  
            'device_id': data[0],  
            'function_code': data[1]  
        }  

    def _send_worker(self):  
        while self.isOpen:  
            try:  
                # 使用popleft()代替get()，因为deque没有get方法
                if len(self.send_queue) > 0:
                    task = self.send_queue.popleft()
                    with self.send_lock:  
                        self._process_send_task(task)  
                else:
                    # 队列为空时，短暂休眠避免CPU占用过高
                    time.sleep(0.01)
            except Exception as e:  
                continue  

    def _process_send_task(self, task):
        # 发送后不阻塞等待响应，由 readDataTh 异步处理
        self.serialPort.write(task['data'])
        time.sleep(0.005)  # 5ms 间隔，满足 Modbus RTU 帧间隔要求
    
    def get_writeBytes(self, ADDR, regAddr, sValue):
        # 初始化
        tempBytes = [None] * 8
        # 设备modbus地址
        tempBytes[0] = ADDR
        # 写入功能码
        tempBytes[1] = 0x06     # 6是写，3是读
        # 寄存器高8位
        tempBytes[2] = regAddr >> 8
        # 寄存器低8位
        tempBytes[3] = regAddr & 0xff
        # 处理负数，转换为16位二进制补码表示
        if sValue < 0:
            # 对于负数，计算16位二进制补码
            sValue = 0x10000 + sValue  # 65536 + 负数 = 16位补码表示
        # 数据高8位
        tempBytes[4] = (sValue >> 8) & 0xff
        # 数据低8位
        tempBytes[5] = sValue & 0xff
        # 获得CRC校验
        tempCrc = self.get_crc(tempBytes, len(tempBytes) - 2)
        # CRC校验高8位
        tempBytes[6] = tempCrc >> 8
        # CRC校验低8位
        tempBytes[7] = tempCrc & 0xff
        return tempBytes
    
    def get_writeBytes_multi(self, ADDR, regAddr, sValue):  
        """  
        创建写入单个值到多个寄存器的485报文  
        将一个32位值写入两个连续的16位寄存器  
        
        参数:  
        ADDR -- 设备地址（1字节）  
        regAddr -- 起始寄存器地址  
        sValue -- 要写入的值，将被拆分为高16位和低16位存入两个寄存器  
        
        返回:  
        构建好的报文字节列表  
        """  
        # 固定为2个寄存器（32位值）  
        registerCount = 2  
        # 计算字节数（每个寄存器2字节）  
        byteCount = registerCount * 2  
        
        # 计算报文总长度  
        messageLength = 7 + byteCount + 2  
        
        # 初始化报文字节列表  
        tempBytes = [None] * messageLength  
        
        # 设备地址  
        tempBytes[0] = ADDR  
        # 写入多个寄存器的功能码 0x10(16)  
        tempBytes[1] = 0x10  
        # 起始寄存器地址高8位  
        tempBytes[2] = regAddr >> 8  
        # 起始寄存器地址低8位  
        tempBytes[3] = regAddr & 0xff  
        # 寄存器数量高8位  
        tempBytes[4] = 0x00  # 固定为2个寄存器，高8位为0  
        # 寄存器数量低8位  
        tempBytes[5] = 0x02  # 固定为2个寄存器，低8位为2  
        # 字节数  
        tempBytes[6] = 0x04  # 固定为4字节  
        
        # 处理负数，转换为32位二进制补码表示  
        if sValue < 0:  
            sValue = 0x100000000 + sValue  # 2^32 + 负数 = 32位补码表示  
        
        # 高16位寄存器值 (高16位的高8位)  
        tempBytes[7] = (sValue >> 24) & 0xff  
        # 高16位寄存器值 (高16位的低8位)  
        tempBytes[8] = (sValue >> 16) & 0xff  
        # 低16位寄存器值 (低16位的高8位)  
        tempBytes[9] = (sValue >> 8) & 0xff  
        # 低16位寄存器值 (低16位的低8位)  
        tempBytes[10] = sValue & 0xff  
        
        # 计算CRC校验  
        tempCrc = self.get_crc(tempBytes, messageLength - 2)  
        # CRC校验高8位  
        tempBytes[messageLength - 2] = tempCrc >> 8  
        # CRC校验低8位  
        tempBytes[messageLength - 1] = tempCrc & 0xff  
        
        return tempBytes  
    # endregion
