import time
import sys
import math
import device_imu
import device_wheel_queue
# import device_wheel
from evdev import InputDevice, ecodes  
import threading  
import evdev

sys.path.append('../../lib')
from unitree_actuator_sdk import *  # type: ignore

# global variables
current_q = 0.0
previous_q = 0.0
delta_q = 0.0
q_to_send = 0.0
accelerator = 30
last_accelerator = 30

# 摇杆状态存储  
axis_states = {  
    ecodes.ABS_X: 0,    # 左摇杆X  
    ecodes.ABS_Y: 0,    # 左摇杆Y  
    ecodes.ABS_RX: 0,   # 右摇杆X  
    ecodes.ABS_RY: 0,   # 右摇杆Y  
    ecodes.ABS_Z: 0,        # L2扳机  
    ecodes.ABS_RZ: 0,       # R2扳机  
    ecodes.ABS_HAT0X: "方向键X",  
    ecodes.ABS_HAT0Y: "方向键Y"
}  

# Data update event, callbak function
def updateData(DeviceModel):
    global current_q
    global previous_q
    global delta_q

    current_q = DeviceModel.deviceData[80]["AngZ"]  # degree
    delta_q = current_q - previous_q
    delta_q = handleWrapping(delta_q)
    previous_q = current_q

    # print("AccX:", DeviceModel.deviceData[80]["AccX"], "\t", 
    #       "AccY:", DeviceModel.deviceData[80]["AccY"], "\t", 
    #       "AccZ:", DeviceModel.deviceData[80]["AccZ"], "\t", 
    #       "AngX:", DeviceModel.deviceData[80]["AngX"], "\t", 
    #       "AngY:", DeviceModel.deviceData[80]["AngY"], "\t", 
    #       "AngZ:", DeviceModel.deviceData[80]["AngZ"])

def handleWrapping(q):
    if q > 180:
        q -= 360
    elif q < -180:
        q += 360
    return q

def read_gamepad(device):  
    global q_to_send  
    global accelerator  
    global last_accelerator
    """持续读取手柄事件的线程函数"""  
    last_update = 0  # 上次更新时间戳  
    interval = 0.05  # 50ms间隔  
    
    try:  
        for event in device.read_loop():  
            if event.type == ecodes.EV_ABS and event.code in axis_states:  
                axis_states[event.code] = event.value  
                q_to_send = -axis_states[ecodes.ABS_X]/32768.0*20  
                
                # left reigger 控制油门  
                # current_time = time.monotonic()  
                # if current_time - last_update >= interval:  
                #     accelerator = axis_states[ecodes.ABS_Z]  
                #     # print('accelerator:', accelerator)  
                #     last_update = current_time  # 更新最后记录时间  
                
                if axis_states[ecodes.ABS_HAT0Y] == -1:
                    # last_accelerator = accelerator
                    accelerator += 10
                elif axis_states[ecodes.ABS_HAT0Y] == 1:
                    # last_accelerator = accelerator
                    accelerator -= 10
                if accelerator > 200:
                    accelerator = 200
                elif accelerator < 30:
                    accelerator = 30
                # print('油门:', accelerator)
    except:  
        pass

def find_joystick_path():
    devices = [InputDevice(path) for path in evdev.list_devices()]  
    for device in devices:
        if device.name == "Microsoft X-Box 360 pad":
            return device.path
    return None

if __name__ == "__main__":
    start_time = time.time()
    '''
    JoyStick
    '''
    # region: JoyStick
    # 初始化设备  
    dev = InputDevice(find_joystick_path())  # 替换为实际设备路径  
    dev.grab()  # 独占模式避免其他程序干扰  
    
    # 启动读取线程  
    read_thread = threading.Thread(target=read_gamepad, args=(dev,))  
    read_thread.daemon = True  
    read_thread.start()
    # endregion
    '''
    JoyStick End
    '''

    '''
    Motor
    '''
    # # region: Motor
    # # serial configs of motor
    # serial_motor = SerialPort('/dev/ttyUSB0')   # type: ignore
    # cmd_motor = MotorCmd()                      # type: ignore
    # data_motor = MotorData()                    # type: ignore
    # # endregion
    '''
    Motor End
    '''

    '''
    IMU
    '''
    # # region: IMU
    # # serial configs of imu
    # name_imu = 'imu'
    # serial_imu = '/dev/ttyUSB1'
    # baud_rate_imu = 115200
    # addrLis_imu = [0x50]    # List of Modbus addresses read

    # # 拿到设备模型 Get the device model
    # device_imu = device_imu.DeviceModel(name_imu, serial_imu, baud_rate_imu, addrLis_imu, updateData)
    # # 开启设备 Turn on the device
    # device_imu.openDevice()
    # # 开启轮询 Enable loop reading
    # device_imu.startLoopRead()
    # # endregion
    '''
    IMU End
    '''

    '''
    Wheel
    '''
    # region: Wheel
    # serial configs of wheel
    name_wheel = 'wheel'
    serial_wheel = '/dev/ttyUSB0'
    baud_rate_wheel = 115200
    addrLis_wheel = [0x01]    # List of Modbus addresses read

    device_wheel = device_wheel_queue.DeviceWheel(name_wheel, serial_wheel, baud_rate_wheel, addrLis_wheel, None)
    device_wheel.openDevice()
    device_wheel.startDataSend()
    device_wheel.startLoopRead()
    print('油门:', accelerator)

    while True:
        # if time.time() - start_time > 1:
        if last_accelerator != accelerator:
            print("油门:", accelerator)
            # print("last_accelerator:", last_accelerator)
            ADDR = 0x01
            regAddr = 0x1775
            device_wheel.writeReg(0x01, 0x1775, accelerator, write_reg_type='duty_cycle')
            last_accelerator = accelerator
            start_time = time.time()
    # endregion
    '''
    Wheel End
    '''

    # region: Motor Ctrl
    # while True:
    #     # q_to_send += delta_q
    #     # print("q_to_send:", q_to_send)

    #     data_motor.motorType = MotorType.GO_M8010_6     # type: ignore
    #     cmd_motor.motorType = MotorType.GO_M8010_6      # type: ignore
    #     cmd_motor.mode = queryMotorMode(MotorType.GO_M8010_6,MotorMode.FOC)  # type: ignore
    #     cmd_motor.id   = 0
    #     cmd_motor.q    = q_to_send/180*math.pi*6.33
    #     cmd_motor.dq   = 0 #6.28*queryGearRatio(MotorType.GO_M8010_6)
    #     cmd_motor.kp   = 0.5
    #     cmd_motor.kd   = 0.003
    #     cmd_motor.tau  = 0.0
    #     serial_motor.sendRecv(cmd_motor, data_motor)

    #     time.sleep(0.01) # 200 us
    # endregion

