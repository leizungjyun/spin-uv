import device_imu
import serial
import time
import threading
import logging
from serial import SerialException

# control_reg_addr = [
#     'heart_beat': 0x1770,
#     'duty_cycle': 0x1775
# ]

class DeviceWheel(device_imu.DeviceModel):
    def __init__(self, deviceName, portName, baud, addrLis, callback_method):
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
        # 数据回调方法 Data callback method
        self.callback_method = callback_method
        # 初始化设备数据字典 Initialize device data dictionary
        for addr in addrLis:
            self.deviceData[addr] = {}
        self.default_duty_cycle = 10
        self.default_current = 100
    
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
        while True:
            # 如果串口打开了
            if self.isOpen:
                try:
                    tLen = self.serialPort.inWaiting()
                    if tLen > 0:
                        data = self.serialPort.read(tLen)
                        # self.onDataReceived(data)
                        print("收到数据：<<<<<<", [hex(i) for i in data])
                        # bytes to dec
                        # data_dec = [int.from_bytes(i, byteorder='big') for i in data]
                        # print("收到数据：", data_dec)
                except Exception as ex:
                    print(ex)
            else:
                time.sleep(0.1)
                print("串口未打开")
                break
    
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
                self.readReg(addr, 0x138B, 1)
                time.sleep(1)
        print("循环读取结束")
    
    def readReg(self, ADDR, regAddr, regCount):
        # 从指令中获取起始寄存器 （处理回传数据需要用到） Get start register from instruction
        self.statReg = regAddr
        # 封装读取指令并向串口发送数据 Encapsulate read instructions and send data to the serial port
        print("读取寄存器")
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
        t_duty_cycle = threading.Thread(target=self.dutyCycleThread, args=(50,))    # 50-100 is fine, bigger duty cycle bigger force and faster
        t_duty_cycle.start()
        print("占空比线程启动成功")
        t_current = threading.Thread(target=self.currentThread, args=(100,))        # around 100 is fine
        t_current.start()
        print("电流控制线程启动成功")
        # t_rpm = threading.Thread(target=self.rpmThread, args=(1500,))
        # t_rpm.start()
        # print("转速控制线程启动成功")
    # endregion

    # region Heartbeat Thread
    def heartBeatThread(self):
        heart_beat_reg = 1
        ref_time = time.time()
        while True:
            if time.time() - ref_time > 0.5:
                heart_beat_reg = self.setHeartBeat(heart_beat_reg)
                ref_time = time.time()
            time.sleep(0.1)
    
    def setHeartBeat(self, reg):
        # send heart beat signal
        # data format: 01 06 17 70 00 01 + CRC
        ADDR = 0x01
        regAddr = 0x1770
        sValue = reg #.to_bytes(1, byteorder='big')
        print("发送心跳信号")
        self.writeReg(ADDR, regAddr, sValue, write_reg_type='heartbeat')
        # log success
        logging.info("Heart beat signal sent.")
        return reg + 1
    # endregion
    
    # region Duty Cycle Thread
    def dutyCycleThread(self, duty_cycle):
        # duty_cycle ranges from -1000 to 1000, means -100% to 100%
        time.sleep(0.7)
        ADDR = 0x01
        regAddr = 0x1775
        sValue = duty_cycle #.to_bytes(1, byteorder='big')
        print("设置占空比")
        self.writeReg(ADDR, regAddr, sValue, write_reg_type='duty_cycle')
        print("Duty cycle set to {}.".format(duty_cycle))
        time.sleep(0.1)
    # endregion

    # region current thread
    def currentThread(self, current):
        # duty_cycle ranges from -1000 to 1000, means -100% to 100%
        time.sleep(0.3)
        ADDR = 0x01
        regAddr = 0x1772
        sValue = current #.to_bytes(1, byteorder='big')
        print("设置电流")
        self.writeReg(ADDR, regAddr, self.default_current, write_reg_type='current')
        logging.info("Current set to {}.".format(current))
        time.sleep(1.5)
        self.writeReg(ADDR, regAddr, sValue, write_reg_type='current')
        time.sleep(1)
    # endregion

    # region rpm Thread
    def rpmThread(self, rpm):
        # rpm usually set to 1500
        time.sleep(1.5)
        ADDR = 0x01
        regAddr = 0x1773
        sValue = rpm #.to_bytes(1, byteorder='big')
        print("设置转速")
        self.writeReg(ADDR, regAddr, sValue, write_reg_type='rpm')
        logging.info("RPM set to {}.".format(rpm))
        time.sleep(0.1)
    # endregion
    
    # region Write Register
    def writeReg(self, ADDR, regAddr, sValue, write_reg_type):
        # 解锁 unlock
        # self.unlock(ADDR)
        # 延迟100ms Delay 100ms
        time.sleep(0.1)
        # 封装写入指令并向串口发送数据
        if write_reg_type == 'heartbeat':
            self.sendData(self.get_writeBytes(ADDR, regAddr, sValue))
        elif write_reg_type == 'duty_cycle':
            self.sendData(self.get_writeBytes(ADDR, regAddr, sValue))
            time.sleep(0.1)
            duty_cycle_code = 2
            self.sendData(self.get_writeBytes(ADDR, 0x1771, duty_cycle_code))
        elif write_reg_type == 'current':       # 电流控制不好用，建议占空比
            self.sendData(self.get_writeBytes(ADDR, regAddr, sValue))
            # current_code = 0
            # self.sendData(self.get_writeBytes(ADDR, 0x1771, current_code))
        elif write_reg_type == 'rpm':
            self.sendData(self.get_writeBytes_multi(ADDR, regAddr, 2, sValue))
            rpm_code = 1
            self.sendData(self.get_writeBytes(ADDR, 0x1771, rpm_code))
        # 延迟100ms Delay 100ms
        time.sleep(0.1)
        # 保存 save
        # self.save(ADDR)
    
    def sendData(self, data):
        try:
            print("发送数据：>>>>>>", [hex(i) for i in data])
            # print("发送数据：>>>>>>", data)
            self.serialPort.write(data)
        except Exception as ex:
            print(ex)
    
    def get_writeBytes(self, ADDR, regAddr, regCount):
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
    
    def get_writeBytes_multi(self, ADDR, regAddr, regCount, sValue):
        # 初始化
        tempBytes = [None] * (9 + regCount * 2)
        # 设备modbus地址
        tempBytes[0] = ADDR
        # 写入功能码
        tempBytes[1] = 0x10     # 10: 多寄存器写
        # 寄存器高8位
        tempBytes[2] = regAddr >> 8
        # 寄存器低8位
        tempBytes[3] = regAddr & 0xff
        # number of registers, high byte
        tempBytes[4] = regCount >> 8
        # number of registers, low byte
        tempBytes[5] = regCount & 0xff
        # number of bytes to write, 1 byte
        tempBytes[6] = regCount * 2
        # regCount set to 2
        tempBytes[7] = sValue >> 8
        tempBytes[8] = sValue & 0xff
        # 写入数据
        tempBytes[9] = sValue >> 8
        tempBytes[10] = sValue & 0xff
        # 获得CRC校验
        tempCrc = self.get_crc(tempBytes, len(tempBytes) - 2)
        # CRC校验高8位
        tempBytes[11] = tempCrc >> 8
        # CRC校验低8位
        tempBytes[12] = tempCrc & 0xff
        return tempBytes
    # endregion