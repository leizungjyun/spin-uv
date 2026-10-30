import time
import sys
import importlib
import numpy as np
import math
import device_imu
import device_wheel_queue
from device_imu_wt import DeviceModelWT
from imu_filter import ComplementaryFilter
from evdev import InputDevice, ecodes   # type: ignore
import threading
import evdev    # type: ignore
import pexpect
import glob
import pyrealsense2 as rs
import cv2
from threading import Thread
import queue
from collections import deque
from sim2real_utils import *
import multiprocessing as mp
from multiprocessing import Process, Queue, Value, shared_memory, Lock, Event, Array
import os
from pathlib import Path
import yaml
from baseline import LQRController, PIDController

mp.set_start_method('spawn', force=True)

# 摇杆状态存储字典保持不变
axis_states = {  
    ecodes.ABS_X: 0,    # 左摇杆X  
    ecodes.ABS_Y: 0,    # 左摇杆Y  
    ecodes.BTN_TL: 0,   # L1按键
    ecodes.ABS_RX: 0,   # 右摇杆X  
    ecodes.ABS_RY: 0,   # 右摇杆Y  
    ecodes.BTN_TR: 0,   # R1按键
    ecodes.ABS_Z: 0,    # L2扳机  
    ecodes.ABS_RZ: 0,   # R2扳机  
    ecodes.ABS_HAT0X: "方向键X",  
    ecodes.ABS_HAT0Y: "方向键Y",
    ecodes.BTN_A: 0,    # A键
    ecodes.BTN_B: 0,    # B键
    ecodes.BTN_X: 0,    # X键
    ecodes.BTN_Y: 0,    # Y键
    ecodes.BTN_SELECT: 0,  # 选择键
    ecodes.BTN_START: 0,   # 开始键
}

# 进程间共享数据结构
# region SharedData
class SharedData:
    def __init__(self):
        # 运行模式
        self.run_mode = Value('i', 0)  # 0 for legacy control, 1 for human data collection
        self.recording_enabled = Value('i', 0)
        self.steering_motor_mode = Value('i', 0)  # 0 for active control, 1 for passive observe
        self.session_start_ns = Value('q', 0)

        # 控制模式
        self.human_or_algo = Value('i', 0)    # 0 for human, 1 for algo
        
        # 角度和速度
        self.steering_angle = Value('f', 0.0)  # 转向角
        self.steering_angle_calib = Value('f', -3.0)  # 转向角calib
        self.current_steer_obs = Value('f', 0.0)  # 当前观测到的转向角
        self.frame_lin_vel = Value('f', 0.0)  # 车架线速度
        self.lean_angle = Value('f', 0.0)  # 倾角
        self.last_lean_angle = Value('f', 0.0)  # 上一时刻的倾角
        self.lean_angle_vel = Value('f', 0.0)  # 倾角速度
        self.steering_cmd_angle = Value('f', 0.0)
        self.imu_calib = Value('f', 1.0)  # IMU校准量
        self.front_position = Value('i', 0)  # 前轮毂电机位置
        self.steering_rate_deg_s = Value('f', 0.0)
        self.roll_deg = Value('f', 0.0)
        self.roll_rate_deg_s = Value('f', 0.0)
        self.pitch_deg = Value('f', 0.0)
        self.yaw_deg = Value('f', 0.0)
        self.wheel_rpm = Value('f', 0.0)

        # 原始IMU观测
        self.gyro_x = Value('f', 0.0)
        self.gyro_y = Value('f', 0.0)
        self.gyro_z = Value('f', 0.0)
        self.acc_x = Value('f', 0.0)
        self.acc_y = Value('f', 0.0)
        self.acc_z = Value('f', 0.0)
        self.ambient_temperature = Value('f', 0.0)

        # 时间戳
        self.imu_device_timestamp = Value('d', 0.0)
        self.imu_host_timestamp_ns = Value('q', 0)
        self.imu_system_timestamp_ns = Value('q', 0)
        self.steer_timestamp_ns = Value('q', 0)
        self.steer_system_timestamp_ns = Value('q', 0)
        self.wheel_timestamp_ns = Value('q', 0)
        self.wheel_system_timestamp_ns = Value('q', 0)
        
        # 加速相关
        self.accelerator = Value('i', 0)  # 加速值
        self.brake = Value('i', 1)  # 刹车状态（1 = 刹车，0 = 不刹车）
        self.duty_cycle_or_rpm = Value('i', 0)  # 控制模式（-1=只观测，0=占空比，1=RPM，2=位控）
        self.joystick_or_nomad = Value('i', 0)  # 算法模式下的指令输入形式（0=手柄，1=nomad）
        
        # 同步/控制信号
        self.running = Value('i', 1)  # 程序运行标志
        self.accelerator_lock = Lock()  # 加速器锁
        self.brake_lock = Lock()  # 刹车锁
        self.steering_lock = Lock()  # 转向锁
        self.state_lock = Lock()  # 状态锁

# 公共函数：查找手柄
def find_joystick_path():
    devices = [InputDevice(path) for path in evdev.list_devices()]  
    for device in devices:
        if device.name == "Microsoft X-Box 360 pad":
            return device.path
    return None

# 角度包裹处理
def handleWrapping(q):
    if q > 180:
        q -= 360
    elif q < -180:
        q += 360
    return q

# 为设备设置权限
def chmod():
    password = "nvidia"  # 实际使用时建议从安全存储获取  
    devices = glob.glob('/dev/ttyUSB*')  

    for dev in devices:  
        child = pexpect.spawn(f'sudo chmod 777 {dev}')  
        child.expect('password')  
        child.sendline(password)  
        child.expect(pexpect.EOF)  
    print(f"已设置权限")


def import_unitree_actuator_sdk():
    module_name = "unitree_actuator_sdk"

    try:
        return importlib.import_module(module_name)
    except ModuleNotFoundError:
        pass

    candidate_paths = []

    for env_key in ("UNITREE_ACTUATOR_SDK_PYTHONPATH", "UNITREE_ACTUATOR_SDK_ROOT"):
        env_value = os.environ.get(env_key, "").strip()
        if not env_value:
            continue
        env_path = Path(env_value).expanduser()
        if env_key.endswith("_ROOT"):
            candidate_paths.extend([env_path / "lib", env_path / "python", env_path])
        else:
            candidate_paths.append(env_path)

    file_dir = Path(__file__).resolve().parent
    candidate_paths.extend(
        [
            file_dir / "third_party" / "unitree_actuator_sdk" / "lib",
            file_dir / "third_party" / "unitree_actuator_sdk" / "python",
            file_dir.parent / "unitree_actuator_sdk" / "lib",
            file_dir.parent / "unitree_actuator_sdk" / "python",
            file_dir.parent.parent / "unitree_actuator_sdk" / "lib",
            file_dir.parent.parent / "unitree_actuator_sdk" / "python",
            file_dir / "lib",
        ]
    )

    for candidate in candidate_paths:
        try:
            resolved = candidate.resolve()
        except Exception:
            resolved = candidate
        if not resolved.exists():
            continue
        resolved_str = str(resolved)
        if resolved_str not in sys.path:
            sys.path.insert(0, resolved_str)
        try:
            return importlib.import_module(module_name)
        except ModuleNotFoundError:
            continue

    searched_paths = "\n".join(f"  - {str(path)}" for path in candidate_paths)
    raise ModuleNotFoundError(
        "无法导入 unitree_actuator_sdk。\n"
        "请确认 Unitree 官方 SDK 已安装，并设置其中一个环境变量：\n"
        "  export UNITREE_ACTUATOR_SDK_ROOT=/path/to/unitree_actuator_sdk\n"
        "或：\n"
        "  export UNITREE_ACTUATOR_SDK_PYTHONPATH=/path/to/unitree_actuator_sdk/lib\n"
        "当前尝试的路径有：\n"
        f"{searched_paths}"
    )

# =============== 手柄控制进程 ===============
# region joystick_process
def joystick_process(shared_data):
    # 多线程读取手柄事件
    def read_gamepad(device, shared_data):
        interval = 0.05  # 50ms间隔
        accelerator_unit = 50  # 油门单位，rpm模式下50=0.666m/s
        accelerator_threshold_max = 500  # 油门最大阈值
        
        try:
            for event in device.read_loop():
                # 检查进程是否应该终止
                if shared_data.running.value == 0:
                    break
                # print(event.code)
                    
                if event.type == ecodes.EV_KEY and event.code in axis_states:
                    axis_states[event.code] = event.value
                    # 切换控制模式
                    if axis_states[ecodes.BTN_A] == 1:  # A键：算法控模式下切换手柄/nomad指令输入
                        with shared_data.state_lock:
                            if shared_data.human_or_algo.value == 1:
                                shared_data.joystick_or_nomad.value = 1 - shared_data.joystick_or_nomad.value
                                if shared_data.joystick_or_nomad.value == 0:
                                    print('\nJoystick Steering Input')
                                else:
                                    print('\nNomad Steering Input')
                            else:
                                pass
                    elif axis_states[ecodes.BTN_B] == 1:  # B键：切换人控/算法控
                        with shared_data.state_lock:
                            shared_data.human_or_algo.value = 1 - shared_data.human_or_algo.value
                            if shared_data.human_or_algo.value == 0:
                                print('\nHuman control')
                            else:
                                print('\nAlgorithm control')
                    elif axis_states[ecodes.BTN_Y] == 1:  # Y键：切换占空比/转速/位置控制
                        with shared_data.accelerator_lock:
                            # 在0(占空比), 1(转速), 2(位置控制)之间循环切换
                            if shared_data.duty_cycle_or_rpm.value == 2:
                                shared_data.duty_cycle_or_rpm.value = 0
                            else:
                                shared_data.duty_cycle_or_rpm.value += 1
                        # 根据当前模式显示相应信息
                        mode_name = '占空比控制' if shared_data.duty_cycle_or_rpm.value == 0 else '转速控制' if shared_data.duty_cycle_or_rpm.value == 1 else '位置控制'
                        print(f'\n当前控制模式: {mode_name} ({shared_data.duty_cycle_or_rpm.value})')
                    elif axis_states[ecodes.BTN_X] == 1:  # X键：终止程序
                        print("\n程序终止")
                        shared_data.running.value = 0
                        os._exit(0)  # 强制终止
                    elif axis_states[ecodes.BTN_TL] == 1:  # L1键：IMU校准量减小
                        with shared_data.steering_lock:
                            shared_data.imu_calib.value -= 0.3
                            print("\n IMU CALIB LEFT: ", shared_data.imu_calib.value)
                    elif axis_states[ecodes.BTN_TR] == 1:  # R1键：IMU校准量增大
                        with shared_data.steering_lock:
                            shared_data.imu_calib.value += 0.3
                            print("\n IMU CALIB RIGHT: ", shared_data.imu_calib.value)
                    elif axis_states[ecodes.BTN_SELECT] == 1:  # 选择键，车把向左校准1度
                        with shared_data.steering_lock:
                            shared_data.steering_angle_calib.value += 1.0
                            print("\n STEER CALIB LEFT: ", shared_data.steering_angle_calib.value)
                    elif axis_states[ecodes.BTN_START] == 1:  # 开始键，车把向右校准1度
                        with shared_data.steering_lock:
                            shared_data.steering_angle_calib.value -= 1.0
                            print("\n STEER CALIB RIGHT: ", shared_data.steering_angle_calib.value)
                    

                if event.type == ecodes.EV_ABS and event.code in axis_states:
                    axis_states[event.code] = event.value

                    if shared_data.human_or_algo.value == 0:  # 人控模式
                        # 更新转向角度
                        with shared_data.steering_lock:
                            # 左摇杆X轴控制车把转向角度
                            shared_data.steering_angle.value = -axis_states[ecodes.ABS_X]/32768.0*45.0
                            # 左摇杆Y轴控制前轮毂电机位置，值为-10000到10000的整数
                            # shared_data.front_position.value = int(axis_states[ecodes.ABS_Y]/32768.0*10000)
                        
                        # 十字上下键控制油门
                        with shared_data.accelerator_lock:
                            # 如果是占空比模式，则使用左摇杆Y轴控制占空比
                            if shared_data.duty_cycle_or_rpm.value == 0:
                                current_accel = -int(axis_states[ecodes.ABS_Y]/32768.0*50)
                            # 如果是转速模式，则使用十字上下键控制转速
                            elif shared_data.duty_cycle_or_rpm.value == 1:
                                current_accel = shared_data.accelerator.value
                                if axis_states[ecodes.ABS_HAT0Y] == -1:
                                    if current_accel < 50:
                                        current_accel += accelerator_unit * 2
                                    else:
                                        current_accel += accelerator_unit
                                elif axis_states[ecodes.ABS_HAT0Y] == 1:
                                    current_accel -= accelerator_unit   # 需缓慢减速可改为10
                            # 如果是位置控制模式，则不做控制
                            elif shared_data.duty_cycle_or_rpm.value == 2:
                                current_accel = 0
                                
                            # 油门阈值限制
                            if current_accel > accelerator_threshold_max:
                                current_accel = accelerator_threshold_max
                            # 如果进行正反转测试，需将此elif注释
                            elif current_accel < 0:
                                current_accel = 0
                            # 正反转测试只限制正负最大阈值，不限制0阈值
                            # elif current_accel < -accelerator_threshold_max:
                            #     current_accel = -accelerator_threshold_max
                                
                            shared_data.accelerator.value = current_accel
                        
                        # 十字左右键控制刹车
                        with shared_data.brake_lock:
                            if axis_states[ecodes.ABS_HAT0X] == -1:
                                shared_data.accelerator.value = 0
                                shared_data.brake.value = 1
                                print('\nBrake')
                            elif axis_states[ecodes.ABS_HAT0X] == 1:
                                shared_data.accelerator.value = 0
                                shared_data.brake.value = 0
                                print("\nGo")
                    elif shared_data.human_or_algo.value == 1:  # algo
                        # 更新cmd_x、IMU校准量
                        with shared_data.steering_lock:
                            # 需要精细调节，转向指令的范围与速度相关，低速不容易打急弯
                            if shared_data.joystick_or_nomad.value == 0:
                                shared_data.steering_cmd_angle.value = -axis_states[ecodes.ABS_X]/32768.0*0.75  # track lean方案可取0.05，track forward方案可取0.75；倾角模式不加负号，方向模式加负号
                            # shared_data.imu_calib.value = -axis_states[ecodes.ABS_RX]/32768.0*1.0
                        
                        # 十字上下键控制油门
                        with shared_data.accelerator_lock:
                            # 如果是占空比模式，则使用左摇杆Y轴控制占空比
                            if shared_data.duty_cycle_or_rpm.value == 0:
                                current_accel = -int(axis_states[ecodes.ABS_Y]/32768.0*30)
                            # 如果是转速模式，则使用十字上下键控制转速
                            elif shared_data.duty_cycle_or_rpm.value == 1:
                                current_accel = shared_data.accelerator.value
                                if axis_states[ecodes.ABS_HAT0Y] == -1:
                                    if current_accel < 50:
                                        current_accel += accelerator_unit * 3
                                    else:
                                        current_accel += accelerator_unit
                                elif axis_states[ecodes.ABS_HAT0Y] == 1:
                                    current_accel -= accelerator_unit   # 需缓慢减速可改为10
                            # 如果是位置控制模式，则不做控制
                            elif shared_data.duty_cycle_or_rpm.value == 2:
                                current_accel = 0
                                
                            # 油门阈值限制
                            if current_accel > accelerator_threshold_max:
                                current_accel = accelerator_threshold_max
                            elif current_accel < 0 and current_accel != -1000:
                                current_accel = 0
                                
                            shared_data.accelerator.value = current_accel
        except Exception as e:
            print(f"Joystick error: {e}")
            pass

    # 主进程逻辑
    try:
        # 初始化手柄设备
        joystick_path = find_joystick_path()
        if joystick_path:
            dev = InputDevice(joystick_path)
            # 创建读取线程
            read_thread = threading.Thread(target=read_gamepad, args=(dev, shared_data))
            read_thread.daemon = True
            read_thread.start()
            
            # 保持进程运行
            while shared_data.running.value:
                time.sleep(0.1)
                
        else:
            print("未找到手柄设备")
    except Exception as e:
        print(f"Joystick process error: {e}")
    finally:
        print("Joystick process exiting")

# =============== 转向电机进程 ===============
# region motor_process
def motor_process(shared_data, dev_path):
    unitree_sdk = import_unitree_actuator_sdk()
    SerialPort = unitree_sdk.SerialPort
    MotorCmd = unitree_sdk.MotorCmd
    MotorData = unitree_sdk.MotorData
    MotorType = unitree_sdk.MotorType
    MotorMode = unitree_sdk.MotorMode
    queryMotorMode = unitree_sdk.queryMotorMode
    queryGearRatio = unitree_sdk.queryGearRatio
    
    # 电机控制线程
    def motor_control_thread(serial_motor, shared_data):
        sync_wheel_ratio = 24.0/33.0  # 同步轮比例
        
        cmd_motor = MotorCmd()
        data_motor = MotorData()
        
        # 配置电机类型和模式
        data_motor.motorType = MotorType.GO_M8010_6
        cmd_motor.motorType = MotorType.GO_M8010_6
        cmd_motor.mode = queryMotorMode(MotorType.GO_M8010_6, MotorMode.FOC)
        cmd_motor.id = 0
        cmd_motor.kp = 3.0
        cmd_motor.kd = 0.15
        cmd_motor.tau = 0.0
        
        # start_time = time.time()
        motor_max_dq = 15.0  # deg, max: 20.0

        # ---------- 零位标定：读取上电时编码器位置作为零位偏移 ----------
        initial_q_deg = 0.0
        try:
            calib_cmd = MotorCmd()
            calib_cmd.motorType = MotorType.GO_M8010_6
            calib_cmd.mode = queryMotorMode(MotorType.GO_M8010_6, MotorMode.FOC)
            calib_cmd.id = 0
            calib_cmd.kp = 0.0
            calib_cmd.kd = 0.0
            calib_cmd.tau = 0.0
            calib_cmd.q = 0.0
            calib_cmd.dq = 0.0
            serial_motor.sendRecv(calib_cmd, data_motor)
            initial_q_deg = data_motor.q / 6.33 * 180 / math.pi  # 上电时编码器角度(度)
            print(f"转向零位标定: 上电编码器角度={initial_q_deg:.2f}°, "
                  f"原calib={shared_data.steering_angle_calib.value:.2f}°, "
                  f"新calib={initial_q_deg:.2f}°")
            shared_data.steering_angle_calib.value = initial_q_deg
        except Exception as e:
            print(f"转向零位标定失败，使用默认calib: {e}")
        # ----------------------------------------------------------------

        while shared_data.running.value:
            try:
                steer_mode = shared_data.steering_motor_mode.value if hasattr(shared_data, "steering_motor_mode") else 0

                # 获取当前转向角度
                with shared_data.steering_lock:
                    # 原地起步模式：低速下限制转向角度
                    if steer_mode == 1:
                        steering_angle_to_send = shared_data.current_steer_obs.value
                    elif shared_data.frame_lin_vel.value < 1.0 and shared_data.human_or_algo.value == 1:
                        steering_angle_to_send = 0  # shared_data.steering_angle.value * (shared_data.frame_lin_vel.value ** 2)
                    elif shared_data.frame_lin_vel.value > 10.0 and shared_data.human_or_algo.value == 1:
                        steering_angle_to_send = 0
                    else:
                        steering_angle_to_send = shared_data.steering_angle.value
                
                if steer_mode == 1:
                    # 低干预观测模式：保持FOC通信链路，仅发送零增益零扭矩指令来读取反馈。
                    # 这里根据Unitree官方示例推断 sendRecv 在 FOC 下会返回反馈数据。
                    cmd_motor.kp = 0.0
                    cmd_motor.kd = 0.0
                    cmd_motor.tau = 0.0
                    cmd_motor.q = data_motor.q
                    cmd_motor.dq = 0.0
                else:
                    cmd_motor.kp = 3.0
                    cmd_motor.kd = 0.15
                    cmd_motor.tau = 0.0

                    # 计算电机指令
                    motor_angle = steering_angle_to_send / sync_wheel_ratio + shared_data.steering_angle_calib.value  # deg

                    # action limit
                    if motor_angle - (data_motor.q / 6.33 * 180 / math.pi) > motor_max_dq:
                        motor_angle = data_motor.q / 6.33 * 180 / math.pi + motor_max_dq
                    elif motor_angle - (data_motor.q / 6.33 * 180 / math.pi) < -motor_max_dq:
                        motor_angle = data_motor.q / 6.33 * 180 / math.pi - motor_max_dq
                    cmd_motor.q = motor_angle / 180 * math.pi * 6.33  # rad
                    cmd_motor.dq = 0.0
                
                # 发送命令并接收反馈
                serial_motor.sendRecv(cmd_motor, data_motor)
                
                # 更新观测到的转向角度
                current_steer = (data_motor.q / 6.33 * 180 / math.pi - shared_data.steering_angle_calib.value) * sync_wheel_ratio
                shared_data.current_steer_obs.value = current_steer
                shared_data.steering_rate_deg_s.value = data_motor.dq / 6.33 * 180 / math.pi * sync_wheel_ratio
                shared_data.steer_timestamp_ns.value = time.monotonic_ns()
                shared_data.steer_system_timestamp_ns.value = time.time_ns()
                
                time.sleep(0.02)  # 50Hz控制频率
            except Exception as e:
                print(f"Motor control error: {e}")
                time.sleep(0.1)
    
    # 主进程逻辑
    try:
        # 初始化电机串口
        serial_motor = SerialPort(dev_path)
        
        # 创建控制线程
        control_thread = threading.Thread(target=motor_control_thread, args=(serial_motor, shared_data))
        control_thread.daemon = True
        control_thread.start()
        
        # 保持进程运行
        while shared_data.running.value:
            time.sleep(0.1)
            
    except Exception as e:
        print(f"Motor process error: {e}")
    finally:
        print("Motor process exiting")

# =============== IMU传感器进程 ===============
# region imu_process
def imu_process(shared_data, dev_path):
    # IMU回调函数
    def imu_update_callback(DeviceModel, shared_data):
        # 更新全局变量
        # current_q = DeviceModel.deviceData[80]["AngZ"]  # degree
        # previous_q = current_q  # 仅用于增量计算，在多进程中不需要全局变量
        # delta_q = 0
        
        # 获取IMU数据
        current_lean = DeviceModel.deviceData[80]["AngY"]  # 倾角
        # print(f"time: {time.time():.3f}, lean: {current_lean:.3f}")

        with shared_data.steering_lock:  # 使用同一个锁简化
            current_time = time.time()
            
            # 安全检查
            if np.abs(current_lean) > 30.0:
                print("倾角过大，紧急停止")
                shared_data.running.value = 0
                os._exit(0)  # 强制终止程序
            
            # 更新倾角和倾角速度
            last_time = getattr(imu_update_callback, 'last_time', current_time-0.02)
            last_lean = shared_data.last_lean_angle.value
            
            # 计算倾角速度
            lean_vel = (current_lean - last_lean) / (current_time - last_time)
            
            # 更新共享数据
            shared_data.lean_angle.value = current_lean
            shared_data.lean_angle_vel.value = lean_vel
            shared_data.last_lean_angle.value = current_lean
            
            # 保存上次时间戳
            imu_update_callback.last_time = current_time
    
    # 自定义更新函数，传递共享数据
    def update_data_wrapper(DeviceModel):
        imu_update_callback(DeviceModel, shared_data)
    
    # 主进程逻辑
    try:
        # 初始化IMU设备
        name_imu = 'imu'
        baud_rate_imu = 115200
        addrLis_imu = [0x50]  # Modbus地址列表
        
        # 创建IMU设备模型
        device_imu0 = device_imu.DeviceModel(name_imu, dev_path, baud_rate_imu, addrLis_imu, 
                                             None, None, None, update_data_wrapper)
        
        # 开启设备和轮询
        device_imu0.openDevice()
        device_imu0.startLoopRead()
        
        # 保持进程运行
        while shared_data.running.value:
            time.sleep(0.1)
            
    except Exception as e:
        print(f"IMU process error: {e}")
    finally:
        print("IMU process exiting")

# =============== 轮趣IMU传感器进程 ===============
# region wt_imu_process
def imu_wt_process(shared_data, dev_path):
    """
    WT IMU传感器进程
    
    Args:
        shared_data: 共享数据对象，包含lean_angle, lean_angle_vel等
        dev_path: 设备路径（串口路径）
    """

    # IMU校准，车身完全直立时的IMU读数，减去以进行校准
    # IMU_CALIB = -1.0
    
    def imu_update_callback(DeviceModel, shared_data, cf: ComplementaryFilter):
        """IMU回调函数"""
        try:
            # 获取设备地址（兼容原接口）
            if not DeviceModel.addrLis:
                return
            
            addr = DeviceModel.addrLis[0]  # 使用第一个地址
            
            # 检查是否有数据
            if addr not in DeviceModel.deviceData:
                return
            
            if "AngX" not in DeviceModel.deviceData[addr]:
                return
            
            # 获取IMU数据（AngX对应倾角）
            current_lean = DeviceModel.deviceData[addr]["AngX"] - shared_data.imu_calib.value  # 倾角（度）
            current_lean_vel = DeviceModel.deviceData[addr]["AsX"]  # 角速度（度/秒）
            latest_imu = DeviceModel.getLatestIMUData()
            latest_ahrs = DeviceModel.getLatestAHRSData()
            current_pitch = DeviceModel.deviceData[addr].get("AngY", 0.0)
            current_yaw = DeviceModel.deviceData[addr].get("AngZ", 0.0)
            host_timestamp_ns = time.monotonic_ns()
            system_timestamp_ns = time.time_ns()

            # 进行滤波
            # current_lean_from_gyro = cf.calculate_tilt_angles_from_accel(current_accX, current_accY, current_accZ)
            # current_lean_filtered = cf.update(current_lean_from_gyro, current_lean_vel, timestamp)
            
            with shared_data.steering_lock:  # 使用锁保护共享数据
                # 安全检查：仅保留旧控制模式下的紧急停止逻辑，采集模式下不强退。
                if shared_data.run_mode.value == 0 and np.abs(current_lean) > 30.0:
                    print(f"WT IMU检测到倾角过大: {current_lean:.3f}°，紧急停止")
                    shared_data.running.value = 0
                    os._exit(0)  # 强制终止程序

                # 更新共享数据
                shared_data.lean_angle.value = current_lean     # 左负右正
                shared_data.lean_angle_vel.value = current_lean_vel
                shared_data.roll_deg.value = current_lean
                shared_data.roll_rate_deg_s.value = current_lean_vel
                shared_data.pitch_deg.value = current_pitch
                shared_data.yaw_deg.value = current_yaw
                shared_data.gyro_x.value = latest_imu.get('gyro_x', 0.0)
                shared_data.gyro_y.value = latest_imu.get('gyro_y', 0.0)
                shared_data.gyro_z.value = latest_imu.get('gyro_z', 0.0)
                shared_data.acc_x.value = latest_imu.get('acc_x', 0.0)
                shared_data.acc_y.value = latest_imu.get('acc_y', 0.0)
                shared_data.acc_z.value = latest_imu.get('acc_z', 0.0)
                shared_data.ambient_temperature.value = latest_imu.get('temperature', 0.0)
                shared_data.imu_device_timestamp.value = float(
                    latest_ahrs.get('timestamp', latest_imu.get('timestamp', 0.0))
                )
                shared_data.imu_host_timestamp_ns.value = host_timestamp_ns
                shared_data.imu_system_timestamp_ns.value = system_timestamp_ns
                
        except Exception as e:
            print(f"WT IMU回调函数错误: {e}")
    
    def update_data_wrapper(DeviceModel):
        """数据更新包装函数，传递共享数据"""
        imu_update_callback(DeviceModel, shared_data, complementary_filter)
    
    # 主进程逻辑
    try:
        print("启动WT IMU进程...")
        
        # WT IMU设备配置
        name_imu = 'wt_imu'
        baud_rate_imu = 921600  # WT IMU默认波特率
        addrLis_imu = [0x50]    # 保持兼容地址（实际不使用Modbus）

        # 互补滤波器
        complementary_filter = ComplementaryFilter(alpha=0.98)
        
        # 创建WT IMU设备模型
        device_imu = DeviceModelWT(
            deviceName=name_imu,
            portName=dev_path,
            baud=baud_rate_imu,
            addrLis=addrLis_imu,
            lean_angle=None,
            last_lean_angle=None,
            lean_angle_vel=None,
            callback_method=update_data_wrapper
        )
        
        # 开启设备
        device_imu.openDevice()
        
        if not device_imu.isOpen:
            print("WT IMU设备打开失败")
            return
        
        # 开始循环读取（WT IMU会自动发送数据）
        device_imu.startLoopRead()

        print("WT IMU进程运行中...")
        
        # 保持进程运行
        while shared_data.running.value:
            time.sleep(0.1)
            
            # 检查设备状态
            if not device_imu.isOpen:
                print("WT IMU设备断开，尝试重连...")
                time.sleep(1.0)
                device_imu.openDevice()
                if device_imu.isOpen:
                    device_imu.startLoopRead()
                    print("WT IMU设备重连成功")
                else:
                    print("WT IMU设备重连失败")
        
    except KeyboardInterrupt:
        print("WT IMU进程收到中断信号")
    except Exception as e:
        print(f"WT IMU进程错误: {e}")
    finally:
        # 清理资源
        try:
            if 'device_imu' in locals():
                device_imu.stopLoopRead()
                device_imu.closeDevice()
        except:
            pass
        print("WT IMU进程退出")

# =============== 轮毂电机进程 ===============
# region wheel_process
def wheel_process(shared_data, dev_path):
    # 电机控制线程
    def wheel_control_thread(device_wheel, shared_data):
        # 控制电机的线程
        already_set_brake = False
        last_accelerator = 0
        
        while shared_data.running.value:
            try:
                # 获取当前控制状态
                with shared_data.brake_lock, shared_data.accelerator_lock:
                    brake = shared_data.brake.value
                    accelerator = shared_data.accelerator.value
                    duty_cycle_or_rpm = shared_data.duty_cycle_or_rpm.value
                    front_position = shared_data.front_position.value

                if duty_cycle_or_rpm == -1:
                    # 采集模式下的只观测模式：保留轮速读取线程，但不向轮毂发送任何控制指令。
                    already_set_brake = False
                    last_accelerator = accelerator
                    time.sleep(0.2)
                    continue
                 
                # 刹车逻辑
                if brake:
                    if not already_set_brake:
                        if duty_cycle_or_rpm == 0:
                            # duty_cycle模式
                            device_wheel.writeReg(0x01, 0x1775, accelerator, write_reg_type='duty_cycle')
                            device_wheel.set_control_mode('duty_cycle')
                        elif duty_cycle_or_rpm == 1:
                            # rpm模式
                            device_wheel.writeReg(0x01, 0x1773, 0, write_reg_type='rpm')
                            device_wheel.set_control_mode('rpm')
                        elif duty_cycle_or_rpm == 2:
                            # 位置控制模式下的刹车逻辑沿用rpm即可，实现车轮不动
                            device_wheel.writeReg(0x01, 0x1774, 0, write_reg_type='rpm')
                            device_wheel.set_control_mode('position')
                        already_set_brake = True
                        last_accelerator = accelerator
                else:
                    # 油门逻辑
                    if last_accelerator != accelerator:
                        # if last_accelerator < 0:
                        #     accelerator = 0
                        # if accelerator - last_accelerator > 2*25 and last_accelerator != -1000:
                        #     accelerator = 2*25
                        print("\n油门:", accelerator)
                        
                        if duty_cycle_or_rpm == 0:
                            # duty_cycle模式
                            device_wheel.writeReg(0x01, 0x1775, accelerator, write_reg_type='duty_cycle')
                            device_wheel.set_control_mode('duty_cycle')
                        elif duty_cycle_or_rpm == 1:
                            # rpm模式
                            device_wheel.writeReg(0x01, 0x1773, accelerator*20, write_reg_type='rpm')
                            device_wheel.writeReg(0x01, 0x1780, 2000, write_reg_type='rpm')
                            device_wheel.set_control_mode('rpm')
                        
                        last_accelerator = accelerator
                        already_set_brake = False
                
                    elif duty_cycle_or_rpm == 2:
                        # position模式
                        device_wheel.writeReg(0x01, 0x1776, front_position, write_reg_type='position')
                        device_wheel.set_control_mode('position')
                
                if duty_cycle_or_rpm == 2:
                    time.sleep(0.1)  # 位控需要较高频率
                else:
                    time.sleep(0.2)  # 控制频率
            except Exception as e:
                print(f"Wheel control error: {e}")
                time.sleep(0.1)
    
    # 速度读取线程函数
    def wheel_read_run(device_wheel, shared_data):
        device_wheel.openDevice()
        if not device_wheel.isOpen:
            print("轮毂设备打开失败，轮速读取线程未启动。")
            return
        device_wheel.startDataSend()
        device_wheel.startLoopRead()
        print('\n油门:', shared_data.accelerator.value)
    
    # 主进程逻辑
    try:
        # 初始化轮毂电机设备
        name_wheel = 'wheel'
        baud_rate_wheel = 115200
        addrLis_wheel = [0x01]  # Modbus地址列表
        
        # 创建设备对象
        read_interval_s = 0.05 if shared_data.run_mode.value == 1 else 0.5
        device_wheel = device_wheel_queue.DeviceWheel(name_wheel, dev_path, baud_rate_wheel, 
                                                     addrLis_wheel, shared_data.frame_lin_vel, None,
                                                     wheel_rpm=shared_data.wheel_rpm,
                                                     wheel_timestamp_ns=shared_data.wheel_timestamp_ns,
                                                     wheel_system_timestamp_ns=shared_data.wheel_system_timestamp_ns,
                                                     read_interval_s=read_interval_s)
        
        # 创建读取和控制线程
        read_thread = threading.Thread(target=wheel_read_run, args=(device_wheel, shared_data))
        control_thread = threading.Thread(target=wheel_control_thread, args=(device_wheel, shared_data))
        
        read_thread.daemon = True
        control_thread.daemon = True
        
        read_thread.start()
        control_thread.start()
        
        # 保持进程运行
        while shared_data.running.value:
            time.sleep(0.1)
            
    except Exception as e:
        print(f"Wheel process error: {e}")
    finally:
        print("Wheel process exiting")

# =============== 神经网络推理进程 ===============
# region infer_process
def network_process(shared_data):
    # 神经网络推理线程
    def inference_thread(shared_data):
        # 加载模型
        # folder_path = '/home/nvidia/code/bike_deploy/python/standalized_0805/model_weights/bicycle_sim2real_ckpt_0609/ckpts_0609/'
        # folder_path = '/home/nvidia/code/bike_deploy/python/standalized_0805/model_weights/selected_0712/track_lean_angle/'
        folder_path = '/home/nvidia/code/bike_deploy/python/standalized_0805/model_weights/selected_0712/track_forward_angle/'
        # folder_path = '/home/nvidia/code/bike_deploy/python/standalized_0805/model_weights/selected_0712/20250928_ckpt/'
        ckpt_name = '15_model_1100'
        # ckpt_name = '16_model_700'
        # ckpt_name = 'model_1000_new_track_lean'
        ckpt_path = folder_path + ckpt_name + '.pt'
        device = 'cuda' if torch.cuda.is_available() else 'cpu'
        
        print(f"使用设备: {device}进行神经网络推理")
        
        try:
            loaded_dict = torch.load(ckpt_path)
            
            # 创建Actor-Critic模型
            actor_critic = ActorCritic(
                num_actor_obs=8,
                num_critic_obs=8,
                num_actions=2,
                # actor_hidden_dims=[256,128,64],
                # critic_hidden_dims=[256,128,64],
                actor_hidden_dims=[512,256,128,64],
                critic_hidden_dims=[512,256,128,64],
                # actor_hidden_dims=[512,256,128],
                # critic_hidden_dims=[512,256,128],
                # actor_hidden_dims=[512,512,256,256,128],
                # critic_hidden_dims=[512,512,256,256,128],
                activation="elu",
                init_noise_std=1.0,
                noise_std_type="scalar",
            )
            
            actor_critic.load_state_dict(loaded_dict["model_state_dict"])
            actor_critic.eval()
            actor_critic.to(device)
            policy = actor_critic.act_inference
            
            # 初始化输入输出
            input_tensor = torch.zeros(1, 8).to(device)
            output_tensor = torch.zeros(1, 2).to(device)
            # 推理次数
            inference_count = 0

            # 创建baseline控制器
            lqr = LQRController()
            pid = PIDController()
            
            # 创建日志文件
            os.makedirs('data_logs', exist_ok=True)
            
            def log_to_file(message, filename='data_logs/sim2real.log'):
                with open(filename, 'a', encoding='utf-8') as f:
                    timestamp = time.strftime('%Y-%m-%d %H:%M:%S', time.localtime())
                    f.write(f'{timestamp} - INFO - {message}\n')
                    f.flush()
            
            # 主推理循环
            while shared_data.running.value:
                # 如果是算法控制模式
                if shared_data.human_or_algo.value == 1:
                    # 收集输入数据
                    input_tensor[0, 0] = shared_data.lean_angle.value
                    input_tensor[0, 1] = shared_data.lean_angle_vel.value
                    input_tensor[0, 2] = shared_data.current_steer_obs.value
                    input_tensor[0, 3] = shared_data.frame_lin_vel.value
                    input_tensor[0, 4] = output_tensor[0, 0].item()  # 上一时刻的输出
                    input_tensor[0, 5] = output_tensor[0, 1].item()  # 上一时刻的输出
                    input_tensor[0, 6] = shared_data.accelerator.value*20/1445  # cmd_y
                    input_tensor[0, 7] = shared_data.steering_cmd_angle.value  # cmd_angle
                    # input_tensor[0, 7] = 2.0  # cmd_y
                    '''
                    Note: 如果切换策略, 该部分需要进行修改
                    1. 如果是原始训练方案, input[6]为cmd_x, input[7]为cmd_y, cmd_x的值可采用shared_data.steering_cmd_angle.value作为输入量
                    2. 如果是track forward/lean angle方案, input[6]为cmd_y, input[7]为cmd_angle
                    '''
                    
                    # 记录日志
                    log_message = (f'lean_angle: {shared_data.lean_angle.value:.3f}, '
                                 f'lean_angle_vel: {shared_data.lean_angle_vel.value:.3f}, '
                                 f'steering_angle: {shared_data.current_steer_obs.value:.3f}, '
                                 f'frame_lin_vel: {shared_data.frame_lin_vel.value:.3f}, '
                                 f'last_out_steer: {output_tensor[0, 0].item()/math.pi*180:.3f}, '
                                 f'last_out_wheel: {output_tensor[0, 1].item():.3f}, '
                                 f'cmd_vel: {input_tensor[0, 6].item():.3f}, '
                                 f'cmd_steer: {input_tensor[0, 7].item():.3f}, '
                                 f'erpm: {shared_data.accelerator.value*20}')
                    log_to_file(log_message)
                    print(log_message)
                    
                    # 计时开始
                    # start_time = time.time()

                    # LQR控制器推理
                    steering_cmd = lqr.get_action(current_state = input_tensor[0, 0:3]*math.pi/180,  # 输入要求为弧度
                        current_v = input_tensor[0, 3],
                        target_steering_angle = input_tensor[0, 7], # 要求输入为弧度，本来就是弧度
                        dt = 0.1
                    )
                    # PID控制器推理
                    # steering_cmd = pid.get_action(current_state = input_tensor[0, 0:3]*math.pi/180,  # 输入要求为弧度
                    #     current_v = input_tensor[0, 3],
                    #     target_steering_angle = input_tensor[0, 7]    # 要求输入为弧度，本来就是弧度
                    # )
                    
                    # 执行推理
                    output_tensor = policy(input_tensor)
                    # 传统控制器覆盖神经网络输出
                    output_tensor[0, 0] = torch.as_tensor(steering_cmd, device = output_tensor.device, dtype = output_tensor.dtype)
                    
                    # 计时结束
                    # inference_time = (time.time() - start_time) * 1000
                    # print(f"推理时间: {inference_time:.2f}ms")
                    
                    # 更新输出
                    if inference_count < 20:
                        with shared_data.steering_lock:
                            shared_data.steering_angle.value = max(min(-output_tensor[0, 0].item()/math.pi*180, 0.04*inference_count), -0.04*inference_count)
                    else:
                        with shared_data.steering_lock:
                            shared_data.steering_angle.value = max(min(-output_tensor[0, 0].item()/math.pi*180, 45.0), -45.0)
                    # shared_data.steering_angle.value = 0
                        # 直接设置为0，注释显示这是一个特意的行为
                    
                    inference_count += 1
                
                time.sleep(0.02)  # 50Hz推理频率
                
        except Exception as e:
            print(f"Neural network inference error: {e}")
            import traceback
            traceback.print_exc()
    
    # 主进程逻辑
    try:
        # 创建并启动推理线程
        infer_thread = threading.Thread(target=inference_thread, args=(shared_data,))
        infer_thread.daemon = True
        infer_thread.start()
        
        # 保持进程运行
        while shared_data.running.value:
            # 处理相机数据
            # try:
            #     if not frame_queue.empty():
            #         color_frame, depth_frame = frame_queue.get(timeout=0.1)
            #         # 可以在这里对图像进行预处理，例如调整大小、标准化等
            # except:
            #     pass
            
            time.sleep(0.02)
            
    except Exception as e:
        print(f"Network process error: {e}")
    finally:
        print("Network process exiting")

# =============== 相机进程 ===============
# region camera_process
def camera_process(shared_data, frame_queue):
    # 相机捕获类
    class RealsenseStreamer:
        def __init__(self, max_stack_size=10):
            self.max_stack_size = max_stack_size
            self.frame_stack = deque(maxlen=max_stack_size)
            self.lock = threading.Lock()
            self.stop_event = threading.Event()
            self.thread = None

        def _capture_frames(self):
            pipeline = rs.pipeline()
            config = rs.config()
            
            try:
                pipeline_wrapper = rs.pipeline_wrapper(pipeline)
                pipeline_profile = config.resolve(pipeline_wrapper)
                device = pipeline_profile.get_device()
                
                if not any(s.get_info(rs.camera_info.name) == 'RGB Camera' for s in device.sensors):
                    raise RuntimeError("Requires depth camera with color sensor")

                config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
                product_line = str(device.get_info(rs.camera_info.product_line))
                color_res = (960, 540) if product_line == 'L500' else (640, 480)
                config.enable_stream(rs.stream.color, *color_res, rs.format.bgr8, 30)

                pipeline.start(config)

                while not self.stop_event.is_set() and shared_data.running.value:
                    frames = pipeline.wait_for_frames()
                    
                    align = rs.align(rs.stream.color)
                    aligned_frames = align.process(frames)
                    depth_frame = aligned_frames.get_depth_frame()
                    color_frame = aligned_frames.get_color_frame()
                    
                    if not depth_frame or not color_frame:
                        continue

                    color_image = np.asanyarray(color_frame.get_data())
                    depth_image = np.asanyarray(depth_frame.get_data())
                    depth_colormap = cv2.applyColorMap(
                        cv2.convertScaleAbs(depth_image, alpha=0.03),
                        cv2.COLORMAP_JET
                    )

                    # 将帧放入队列供其他进程使用
                    with self.lock:
                        self.frame_stack.append((color_image, depth_colormap))
                    
                    # 发送帧到队列以便其他进程访问
                    try:
                        frame_queue.put((color_image.copy(), depth_colormap.copy()), block=False)
                    except queue.Full:
                        # 队列满时，移除最旧的数据，然后添加新数据
                        try:
                            frame_queue.get(block=False)  # 移除最旧的数据
                            frame_queue.put((color_image.copy(), depth_colormap.copy()), block=False)  # 添加新数据
                        except:
                            pass  # 忽略任何异常
                    except:
                        pass  # 忽略其他异常

            finally:
                pipeline.stop()

        def start(self):
            self.thread = Thread(target=self._capture_frames)
            self.thread.daemon = True
            self.thread.start()

        def get_frame(self):
            with self.lock:
                return self.frame_stack[-1] if self.frame_stack else None

        def stop(self):
            self.stop_event.set()
            if self.thread:
                self.thread.join(timeout=1.0)
    
    # 显示线程
    def display_thread(streamer):
        while shared_data.running.value:
            frame = streamer.get_frame()
            if frame:
                color, depth = frame
                cv2.imshow('Color', color)
                cv2.imshow('Depth', depth)
            
            key = cv2.waitKey(1)
            if key & 0xFF == ord('q'):
                shared_data.running.value = 0
                break
            
            time.sleep(0.033)  # ~30 FPS
    
    # 主进程逻辑
    try:
        # 初始化相机
        streamer = RealsenseStreamer()
        streamer.start()
        
        # 创建显示线程
        # disp_thread = threading.Thread(target=display_thread, args=(streamer,))
        # disp_thread.daemon = True
        # disp_thread.start()
        
        # 保持进程运行
        while shared_data.running.value:
            time.sleep(0.1)
            
    except Exception as e:
        print(f"Camera process error: {e}")
    finally:
        streamer.stop()
        cv2.destroyAllWindows()
        print("Camera process exiting")

# =============== 导航算法进程 ===============
# region nomad_process
def nomad_process(shared_data, frame_queue):
    """
    导航算法进程，使用神经网络预测轨迹并控制自行车转向
    
    Args:
        shared_data: 共享数据结构
        frame_queue: 相机图像队列
    """
    from diffusers.schedulers.scheduling_ddpm import DDPMScheduler  # type: ignore
    from vint_train.training.train_utils import get_action  # type: ignore
    
    # 确保从正确模块导入所需函数
    from nomad import nomad_args, load_model, transform_images, to_numpy
    
    # 设置设备
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"导航模块使用设备: {device}")
    
    try:
        # 初始化参数和模型路径
        args = nomad_args()
        MODEL_CONFIG_PATH = "config/models.yaml"  # 确保路径正确
        
        # 初始化上下文队列和相关变量
        context_queue = []  # 上下文队列
        trajectory_lock = threading.Lock()
        current_trajectory = None
        chosen_waypoint = None
        last_chosen_trajectory = None
        min_diff_idx = 0
        RATE = 15
        
        # 加载模型配置
        with open(MODEL_CONFIG_PATH, "r") as f:
            model_paths = yaml.safe_load(f)
        
        model_config_path = model_paths[args.model]["config_path"]
        with open(model_config_path, "r") as f:
            model_params = yaml.safe_load(f)
        
        context_size = model_params["context_size"]
        
        # 加载模型权重
        ckpth_path = model_paths[args.model]["ckpt_path"]
        if os.path.exists(ckpth_path):
            print(f"Loading navigation model from {ckpth_path}")
        else:
            raise FileNotFoundError(f"Navigation model weights not found at {ckpth_path}")
        
        model = load_model(
            ckpth_path,
            model_params,
            device,
        )
        model = model.to(device)
        print("Navigation model loaded to:", device)
        model.eval()
        
        # 设置扩散模型参数
        num_diffusion_iters = model_params["num_diffusion_iters"]
        noise_scheduler = DDPMScheduler(
            num_train_timesteps=model_params["num_diffusion_iters"],
            beta_schedule='squaredcos_cap_v2',
            clip_sample=True,
            prediction_type='epsilon'
        )
        
        # waypoint = None
        # sampled_actions = None
        # start_time_steer = time.time()
        
        # 确保帧显示函数可以在进程中工作
        def display_trajectories_local(trajectories, min_diff_idx, background_image):
            """  
            将轨迹叠加显示在背景图像上，并将所有轨迹起点锚定在图像下边缘  
            
            参数:  
            trajectories: 形状为(8, 8, 2)的numpy数组，表示8条轨迹，每条轨迹有8个点，每个点是(x,y)坐标  
            background_image: 360×360的背景图像  
            
            返回:  
            result_image: 添加了轨迹的图像  
            """  
            # 检查输入  
            assert trajectories.shape == (8, 8, 2), f"轨迹应为8×8×2的形状，当前为{trajectories.shape}"  
            assert background_image.shape[:2] == (360, 360), f"背景图像应为360×360，当前为{background_image.shape[:2]}"  
            
            # 复制背景图像，避免修改原图  
            result_image = background_image.copy()  
            
            # 获取图像的高度和宽度  
            height, width = result_image.shape[:2]  
            
            # 对所有轨迹点执行旋转变换  
            rotated_trajectories = np.zeros_like(trajectories)  
            for i in range(trajectories.shape[0]):  
                for j in range(trajectories.shape[1]):  
                    # 逆时针旋转90度: (x, y) -> (-y, x) 但使用提供的公式  
                    rotated_trajectories[i, j, 0] = -trajectories[i, j, 1]  
                    rotated_trajectories[i, j, 1] = -trajectories[i, j, 0]  
            
            # 找出所有轨迹起点的最小和最大X坐标  
            start_x_min = min([rotated_trajectories[i, 0, 0] for i in range(8)])  
            start_x_max = max([rotated_trajectories[i, 0, 0] for i in range(8)])  
            
            # 找出所有轨迹点的最小和最大Y坐标  
            y_min_all = np.min(rotated_trajectories[:, :, 1])  
            y_max_all = np.max(rotated_trajectories[:, :, 1])  
            
            # 找出每条轨迹的Y范围  
            y_ranges = []  
            for i in range(8):  
                y_min = min([rotated_trajectories[i, j, 1] for j in range(8)])  
                y_max = max([rotated_trajectories[i, j, 1] for j in range(8)])  
                y_ranges.append(y_max - y_min)  
            
            # 计算最大Y范围，用于缩放  
            max_y_range = max(y_ranges)  
            
            # 计算X轴的缩放因子，使轨迹水平方向适应图像宽度，留出一定边距  
            x_range = start_x_max - start_x_min  
            horizontal_margin = 30  
            scale_x = (width - 2 * horizontal_margin) / x_range if x_range > 0 else 1  
            
            # 计算Y轴的缩放因子，确保最长的轨迹不会超出图像上方  
            bottom_margin = 20  # 距离底部的边距  
            top_margin = 20     # 距离顶部的边距  
            
            # 计算所有轨迹中的最大Y范围  
            all_y_range = y_max_all - y_min_all  
            scale_y = (height - bottom_margin - top_margin) / all_y_range if all_y_range > 0 else 1  
            
            # 选择较小的缩放因子，确保轨迹不会超出图像  
            scale_factor = min(scale_x, scale_y)*0.65
            scale_factor_y = 0.6
            
            # 先绘制所有未选中的轨迹（蓝色）
            for i in range(trajectories.shape[0]):
                if i != min_diff_idx:  # 跳过选中的轨迹
                    # 确定轨迹颜色：蓝色 (BGR格式)
                    color = (255, 0, 0)
                    
                    # 计算该轨迹起点在X轴的位置
                    # 所有轨迹的起点都应该位于图像下边缘中心
                    bottom_center_x = width // 2
                    bottom_center_y = height - bottom_margin
                    
                    # 计算X方向的偏移量，使轨迹起点位于图像下边缘中心
                    x_offset = bottom_center_x - rotated_trajectories[i, 0, 0] * scale_factor
                    
                    # 计算Y方向的偏移量，使轨迹起点位于图像下边缘
                    y_offset = bottom_center_y - rotated_trajectories[i, 0, 1] * scale_factor - 15
                    
                    # 绘制轨迹
                    for j in range(trajectories.shape[1] - 1):
                        # 获取当前点和下一个点
                        x1 = int(rotated_trajectories[i, j, 0] * scale_factor + x_offset)
                        y1 = int(rotated_trajectories[i, j, 1] * scale_factor * scale_factor_y + y_offset)
                        x2 = int(rotated_trajectories[i, j+1, 0] * scale_factor + x_offset)
                        y2 = int(rotated_trajectories[i, j+1, 1] * scale_factor * scale_factor_y + y_offset)
                        
                        # 绘制线段
                        cv2.line(result_image, (x1, y1), (x2, y2), color, 2)
                    
                    # 在每条轨迹的起点和终点绘制圆点
                    start_x = int(rotated_trajectories[i, 0, 0] * scale_factor + x_offset)
                    start_y = int(rotated_trajectories[i, 0, 1] * scale_factor * scale_factor_y + y_offset)
                    end_x = int(rotated_trajectories[i, -1, 0] * scale_factor + x_offset)
                    end_y = int(rotated_trajectories[i, -1, 1] * scale_factor * scale_factor_y + y_offset)
                    
                    cv2.circle(result_image, (start_x, start_y), 5, color, -1)  # 起点
                    cv2.circle(result_image, (end_x, end_y), 5, color, -1)     # 终点
            
            # 最后绘制选中的轨迹（黄色），确保它显示在最上层
            if min_diff_idx >= 0 and min_diff_idx < trajectories.shape[0]:
                i = min_diff_idx
                # 确定轨迹颜色：黄色 (BGR格式)
                color = (0, 255, 255)
                
                # 计算该轨迹起点在X轴的位置
                # 所有轨迹的起点都应该位于图像下边缘中心
                bottom_center_x = width // 2
                bottom_center_y = height - bottom_margin
                
                # 计算X方向的偏移量，使轨迹起点位于图像下边缘中心
                x_offset = bottom_center_x - rotated_trajectories[i, 0, 0] * scale_factor
                
                # 计算Y方向的偏移量，使轨迹起点位于图像下边缘
                y_offset = bottom_center_y - rotated_trajectories[i, 0, 1] * scale_factor - 15
                
                # 绘制轨迹
                for j in range(trajectories.shape[1] - 1):
                    # 获取当前点和下一个点
                    x1 = int(rotated_trajectories[i, j, 0] * scale_factor + x_offset)
                    y1 = int(rotated_trajectories[i, j, 1] * scale_factor * scale_factor_y + y_offset)
                    x2 = int(rotated_trajectories[i, j+1, 0] * scale_factor + x_offset)
                    y2 = int(rotated_trajectories[i, j+1, 1] * scale_factor * scale_factor_y + y_offset)
                    
                    # 绘制线段
                    cv2.line(result_image, (x1, y1), (x2, y2), color, 2)
                
                # 在每条轨迹的起点和终点绘制圆点
                start_x = int(rotated_trajectories[i, 0, 0] * scale_factor + x_offset)
                start_y = int(rotated_trajectories[i, 0, 1] * scale_factor * scale_factor_y + y_offset)
                end_x = int(rotated_trajectories[i, -1, 0] * scale_factor + x_offset)
                end_y = int(rotated_trajectories[i, -1, 1] * scale_factor * scale_factor_y + y_offset)
                
                cv2.circle(result_image, (start_x, start_y), 5, color, -1)  # 起点
                cv2.circle(result_image, (end_x, end_y), 5, color, -1)     # 终点
            
            # 显示结果图像
            cv2.namedWindow('Navigation Trajectories', cv2.WINDOW_NORMAL)
            cv2.resizeWindow('Navigation Trajectories', 640, 640)
            cv2.imshow('Navigation Trajectories', cv2.resize(result_image, (640, 640), interpolation=cv2.INTER_LINEAR))
            cv2.waitKey(1)  
            # cv2.destroyAllWindows()  
        
        # 计算转向指令
        def cal_steer_cmd():
            # 取current_trajectory的第一个点
            if current_trajectory is not None:
                current_waypoint = current_trajectory[0]
                # 计算current_waypoint到chosen_waypoint的夹角，范围为[-pi, pi]
                angle = np.arctan2(chosen_waypoint[1] - current_waypoint[1], chosen_waypoint[0] - current_waypoint[0])/np.pi*180
                # 裁切
                # delta = angle - last_steering_angle
                # clamped_angle = last_steering_angle + max(min(delta, 10), -10)
                final_angle = max(min(angle, 45), -45)
                steer_cmd = final_angle / 45.0 * 0.5
                return steer_cmd
            else:
                return 0
        
        # 计算当前轨迹簇中每一条轨迹的最后一个点和第一个点的角度，然后输出角度绝对值最小的下标
        # 输入trajectories的shape为(8,8,2), 代表着8条轨迹，每条轨迹有8个点，每个点有2个坐标
        # 首先计算每条轨迹的角度，然后输出角度绝对值最小的下标
        def cal_min_angle_idx(trajectories):
            # 计算最后一个点和第一个点的角度
            last_point = trajectories[:,-1,:]
            first_point = trajectories[:,0,:]
            angle = np.arctan2(last_point[:,1] - first_point[:,1], last_point[:,0] - first_point[:,0])/np.pi*180
            # print('Init angle:', angle)
            # 输出角度绝对值最小的下标
            min_index = np.argmin(np.abs(angle))
            return min_index
        
        print("导航进程已启动，等待图像数据...")
        
        # 主循环
        while shared_data.running.value:
            try:
                # 检查是否处于算法控制模式
                if shared_data.human_or_algo.value == 1 and shared_data.joystick_or_nomad.value == 1:
                    # 从队列获取相机图像, 进行contex_push
                    if not frame_queue.empty():
                        color_frame, _ = frame_queue.get(timeout=0.1)
                        # center_crop
                        height, width = color_frame.shape[:2]
                        square_size = height
                        start_x = (width - square_size) // 2
                        start_y = 0
                        square_img = color_frame[start_y:start_y+square_size,   
                                    start_x:start_x+square_size, :] 
                        # resize
                        # final_img = cv2.resize(square_img, (96, 96))
                        # context_push
                        if context_size is not None:
                            if len(context_queue) < context_size + 1:
                                context_queue.append(square_img)
                            else:
                                context_queue.pop(0)
                                context_queue.append(square_img)
                        time.sleep(1/RATE)
                    
                    # 确保上下文队列中有足够的图像帧
                    if len(context_queue) > model_params["context_size"]:
                        # 预处理图像
                        obs_images = transform_images(
                            context_queue, 
                            model_params["image_size"], 
                            center_crop=False
                        )
                        obs_images = obs_images.to(device)
                        fake_goal = torch.randn((1, 3, *model_params["image_size"])).to(device)
                        mask = torch.ones(1).long().to(device)  # 忽略目标
                        
                        # 进行轨迹推理
                        with torch.no_grad():
                            # 编码视觉特征
                            obs_cond = model(
                                'vision_encoder', 
                                obs_img=obs_images, 
                                goal_img=fake_goal, 
                                input_goal_mask=mask
                            )
                            
                            # 扩展批次维度
                            if len(obs_cond.shape) == 2:
                                obs_cond = obs_cond.repeat(args.num_samples, 1)
                            else:
                                obs_cond = obs_cond.repeat(args.num_samples, 1, 1)
                            
                            # 从高斯噪声初始化动作
                            noisy_action = torch.randn(
                                (args.num_samples, model_params["len_traj_pred"], 2), 
                                device=device
                            )
                            naction = noisy_action
                            
                            # 初始化扩散调度器
                            noise_scheduler.set_timesteps(num_diffusion_iters)
                            
                            # 扩散过程
                            for k in noise_scheduler.timesteps[:]:
                                # 预测噪声
                                noise_pred = model(
                                    'noise_pred_net',
                                    sample=naction,
                                    timestep=k,
                                    global_cond=obs_cond
                                )
                                
                                # 反向扩散步骤（去除噪声）
                                naction = noise_scheduler.step(
                                    model_output=noise_pred,
                                    timestep=k,
                                    sample=naction
                                ).prev_sample
                        
                        # 将预测转换为numpy数组
                        naction = to_numpy(get_action(naction))
                        # sampled_actions = np.concatenate((np.array([0]), naction.flatten()))
                        
                        # 选择最佳轨迹
                        if last_chosen_trajectory is None:
                            # 选择角度最小的轨迹
                            min_angle_idx = cal_min_angle_idx(naction)
                            naction_selected = naction[min_angle_idx]  # 可以基于启发式方法修改
                            last_chosen_trajectory = naction_selected
                        else:
                            # 计算当前轨迹簇与上一次轨迹的差异(MSE)
                            current_diff = np.mean((naction - last_chosen_trajectory)**2, axis=(1,2))
                            # print('current_diff:', current_diff)
                            # 从中选取差异最小的一条, 以保证轨迹连贯性
                            min_diff_idx = np.argmin(current_diff)
                            naction_selected = naction[min_diff_idx]
                            # 更新上一次轨迹
                            last_chosen_trajectory = naction_selected
                        
                        # 显示观测图像和轨迹
                        if len(context_queue) > 0:
                            display_img = cv2.resize(context_queue[-1], (360, 360))
                            display_trajectories_local(naction, min_diff_idx, display_img)
                        
                        # 更新当前轨迹
                        with trajectory_lock:
                            current_trajectory = naction_selected.copy()
                        
                        # 选择导航点并计算转向角度
                        chosen_waypoint = naction_selected[args.waypoint]
                        
                        # 计算并设置转向角度
                        steering_cmd = cal_steer_cmd()  # 确认为左正右负
                        # last_steering_angle = steering_cmd
                        
                        # 更新共享数据中的转向命令
                        with shared_data.steering_lock:
                            shared_data.steering_cmd_angle.value = steering_cmd
                
                # 控制循环频率
                time.sleep(0.05)
                
            except Exception as e:
                print(f"导航进程错误: {e}")
                import traceback
                traceback.print_exc()
                time.sleep(0.1)
    
    except Exception as e:
        print(f"导航进程初始化错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("导航进程退出")
        cv2.destroyAllWindows()

# =============== 车道检测进程 ===============
# region lane_process
def lane_process(shared_data, frame_queue):
    from PIL import Image
    import scipy.special
    import torchvision.transforms as transforms
    from lanedetection.model.model import parsingNet
    from lanedetection.data.constant import tusimple_row_anchor
    from simple_pid import PID

# -------------------------- 1. 算法参数配置 --------------------------
    # 车道线检测模型参数（根据实际模型调整）
    backbone = '18'  # 骨干网络：18/34/50
    griding_num = 100  # 网格数量
    cls_num_per_lane = 56  # 每条车道的分类数
    net_W = 800 # 网络输入图像的宽度
    net_H = 288 # 网络输入图像的高度
    row_anchor = tusimple_row_anchor  # 行锚点（适配Tusimple数据集格式）
    test_model_path = "lanedetection/tusimple_18.pth"  # 预训练模型路径
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    steer_cmd = 0
    pid = PID(1, 0, 0.1, setpoint=0, sample_time=None)

    # -------------------------- 2. 模型初始化 --------------------------
    try:
        # 初始化车道线检测模型
        net = parsingNet(
            weights=None,
            backbone=backbone,
            cls_dim=(griding_num + 1, cls_num_per_lane, 4),  # (网格数+1, 行分类数, 车道数)
            use_aux=False  # 测试阶段不使用辅助分割
        ).to(device)
        net.eval()  # 推理模式

        state_dict = torch.load(test_model_path, map_location='cpu')['model']
        compatible_state_dict = {}
        for k, v in state_dict.items():
            if 'module.' in k:
                compatible_state_dict[k[7:]] = v  # 去掉module.前缀
            else:
                compatible_state_dict[k] = v
        net.load_state_dict(compatible_state_dict, strict=False)
        print("车道线检测模型加载成功")

    except Exception as e:
        print(f"导航进程初始化失败: {e}")
        import traceback
        traceback.print_exc()
        return

    # -------------------------- 3. 核心函数定义 --------------------------
    def preprocess_image(color_frame):
        # BGR转RGB（cv2默认BGR，PIL默认RGB）
        rgb_frame = cv2.cvtColor(color_frame, cv2.COLOR_BGR2RGB)
        # 转换为PIL Image以适配transforms
        pil_img = Image.fromarray(rgb_frame)
        # 图像预处理流水线（与parsingNet训练时一致）
        img_w, img_h = pil_img.size
        scale = net_H/img_h
        if scale*img_w >= net_W:
            pil_img = pil_img.resize((int(scale*img_w), net_H))
            crop_l = int((int(scale*img_w)-net_W)/2)
            crop_r = crop_l + 800
            pil_img = pil_img.crop((crop_l, 0, crop_r, net_H))
        else:
            scale = net_W/img_w
            pil_img = pil_img.resize((net_W, int(scale*img_h)))
            crop_u = int((int(scale*img_h)-net_H)/2)
            crop_d = crop_u + 288
            pil_img = pil_img.crop((0, crop_u, net_W, crop_d))
        return pil_img

    def parse_lane_output(out_tensor, cv_img):        
        # 提取输出并转换为numpy数组
        out_j = out_tensor[0].data.cpu().numpy()  # (griding_num+1, cls_num_per_lane, 4)
        out_j = out_j[:, ::-1, :]  # 行维度倒序（适配行锚点顺序）

        # 计算车道线位置概率（softmax归一化）
        prob = scipy.special.softmax(out_j[:-1, :, :], axis=0)  # (griding_num, cls_num_per_lane, 4)
        idx = np.arange(griding_num) + 1  # 网格索引（1~griding_num）
        idx = idx.reshape(-1, 1, 1)  # (griding_num, 1, 1)

        # 计算车道线列坐标（概率加权平均）
        loc = np.sum(prob * idx, axis=0)  # (cls_num_per_lane, 4)
        # 过滤无效车道（模型输出为griding_num表示无车道）
        out_j_argmax = np.argmax(out_j, axis=0)  # (cls_num_per_lane, 4)
        loc[out_j_argmax == griding_num] = 0  # 无效位置归零
        out_j = loc

        # 计算网格宽度（适配原始图像宽度）
        col_sample = np.linspace(0, net_W - 1, griding_num)
        col_sample_w = col_sample[1] - col_sample[0]

        for i in range(out_j.shape[1] - 1):  # 遍历列
            # 筛选出点数大于阈值的两条车道线
            if np.sum(out_j[:, i] != 0) >= 20 and np.sum(out_j[:, i+1] != 0) >= 20:
                valid_points_l = [] # 左车道
                valid_points_r = [] # 右车道
                for k in range(out_j.shape[0]):  # 遍历行
                    # 左车道
                    if out_j[k, i] > 0:
                        # 计算实际图像坐标
                        x = int(out_j[k, i] * col_sample_w) - 1
                        y = row_anchor[cls_num_per_lane - 1 - k] - 1
                        valid_points_l.append((x, y))

                        # -------------------------- 绘图 --------------------------
                        cv2.circle(cv_img,(x, y),4,(0, 255, 255),-1)
                        # ---------------------------------------------------------
                    # 右车道
                    if out_j[k, i+1] > 0:
                        # 计算实际图像坐标
                        x = int(out_j[k, i+1] * col_sample_w) - 1
                        y = row_anchor[cls_num_per_lane - 1 - k] - 1
                        valid_points_r.append((x, y))
                        
                        # -------------------------- 绘图 --------------------------
                        cv2.circle(cv_img,(x, y),4,(0, 255, 255),-1)
                        # ---------------------------------------------------------

                # 提取x和y坐标
                y_coords_l = np.array([p[1] for p in valid_points_l], dtype=np.float32)
                x_coords_l = np.array([p[0] for p in valid_points_l], dtype=np.float32)
                y_coords_r = np.array([p[1] for p in valid_points_r], dtype=np.float32)
                x_coords_r = np.array([p[0] for p in valid_points_r], dtype=np.float32)

                # 带L2正则化的最小二乘拟合
                X_1 = np.vstack([y_coords_l**2, y_coords_l, np.ones_like(y_coords_l), np.zeros_like(y_coords_l), np.zeros_like(y_coords_l)]).T
                X_2 = np.vstack([y_coords_r**2, np.zeros_like(y_coords_r), np.zeros_like(y_coords_r), y_coords_r, np.ones_like(y_coords_r)]).T
                X = np.vstack([X_1, X_2])
                XTX = X.T @ X
                lambda_list = [10**-2.5, 10**-3.5, 0, 10**-3.5, 0]  # 正则化系数
                XTX_reg = XTX + np.diag(lambda_list)
                coeffs = np.linalg.inv(XTX_reg) @ X.T @ np.hstack([x_coords_l, x_coords_r])

                # 车道底部坐标
                x_fit_l_end = coeffs[0] * (net_H - 1)**2 + coeffs[1] * (net_H - 1) + coeffs[2]
                x_fit_r_end = coeffs[0] * (net_H - 1)**2 + coeffs[3] * (net_H - 1) + coeffs[4]

                # 如果是主车道就返回偏移量
                if x_fit_l_end <= net_W/2 and x_fit_r_end >= net_W/2:
                    ROI_up = int(net_H*5/8)
                    ROI_down = int(net_H*7/8)
                    y_fit = np.arange(ROI_up , ROI_down)
                    center = (np.sum(coeffs[0] * y_fit**2 + coeffs[1] * y_fit + coeffs[2]) + np.sum(coeffs[0] * y_fit**2 + coeffs[3] * y_fit + coeffs[4]))/(2*len(y_fit))
                    bias = center - net_W/2

                    # -------------------------- 绘图 --------------------------
                    # 生成拟合曲线
                    y_fit_l = np.arange(y_coords_l[-1], net_H)
                    x_fit_l = coeffs[0] * y_fit_l**2 + coeffs[1] * y_fit_l + coeffs[2]
                    y_fit_r = np.arange(y_coords_r[-1], net_H)
                    x_fit_r = coeffs[0] * y_fit_r**2 + coeffs[3] * y_fit_r + coeffs[4]

                    # 绘制拟合曲线
                    for j in range(len(y_fit_l) - 1):
                        x1, y1 = int(x_fit_l[j]), int(y_fit_l[j])
                        x2, y2 = int(x_fit_l[j+1]), int(y_fit_l[j+1])
                        # 确保点在图像范围内
                        if 0 <= x1 < net_W and 0 <= y1 < net_H and 0 <= x2 < net_W and 0 <= y2 < net_H:
                            cv2.line(cv_img, (x1, y1), (x2, y2), (0, 255, 0), 3)  # 线宽为3
                    for j in range(len(y_fit_r) - 1):
                        x1, y1 = int(x_fit_r[j]), int(y_fit_r[j])
                        x2, y2 = int(x_fit_r[j+1]), int(y_fit_r[j+1])
                        # 确保点在图像范围内
                        if 0 <= x1 < net_W and 0 <= y1 < net_H and 0 <= x2 < net_W and 0 <= y2 < net_H:
                            cv2.line(cv_img, (x1, y1), (x2, y2), (0, 255, 0), 3)  # 线宽为3
                  
                    # 显示center值
                    cv2.putText(cv_img, f"Center: {center:.2f}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)                    
                    # 显示bias值
                    cv2.putText(cv_img, f"Bias: {bias:.2f}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
                    # 绘制偏移线
                    line_y = int((ROI_down + ROI_up) / 2)
                    start_x, end_x = (int(round(center)), int(net_W / 2)) if int(net_W / 2) > int(round(center)) else (int(net_W / 2), int(round(center)))
                    cv2.line(cv_img, (start_x, line_y), (end_x, line_y), (140, 13, 212), 2)
                    cv2.line(cv_img, (int(net_W / 2)-5, line_y), (int(net_W / 2)+5, line_y), (0, 255, 0), 2)
                    cv2.line(cv_img, (int(net_W / 2), line_y-5), (int(net_W / 2), line_y+5), (0, 255, 0), 2)
                    # ---------------------------------------------------------

                    return bias, True

        return 0.0, False   

    # -------------------------- 4. 主循环 --------------------------
    while shared_data.running.value:
        try:
            # 仅在算法控制模式下运行（human_or_algo=1：算法控制；joystick_or_nomad=1：nomad/lane模式）
            # if shared_data.human_or_algo.value == 1 and shared_data.joystick_or_nomad.value == 1:
            if 1:
                # 从队列获取相机图像
                if not frame_queue.empty():
                    color_frame, _ = frame_queue.get(timeout=0.1)

                    # 1. 图像预处理
                    pil_img = preprocess_image(color_frame)
                    img_transforms = transforms.Compose([
                        transforms.ToTensor(),
                        transforms.Normalize((0.485, 0.456, 0.406), (0.229, 0.224, 0.225))  # ImageNet归一化
                    ])
                    img_tensor = img_transforms(pil_img).unsqueeze(0)  # 增加批次维度
                    img_tensor = img_tensor.to(device)

                    # 2. 车道线检测（无梯度计算）
                    with torch.no_grad():
                        out = net(img_tensor)  # 模型输出：(1, griding_num+1, cls_num_per_lane, 4)

                    # 3. 解析输出并计算偏差
                    cv_img = cv2.cvtColor(np.array(pil_img), cv2.COLOR_RGB2BGR)
                    cv_img_copy = cv_img.copy()
                    bias, valid = parse_lane_output(out, cv_img_copy)    # bias_max≈160
                    if not valid:
                        # print("未检测到有效车道线")
                        # steer_cmd = 0
                        # 若未检测到有效车道线，转向指令维持上一帧值
                        pass
                    else:
                        # 4. 计算转向指令
                        # steer_cmd = -np.clip(bias / 70 * 0.5, -0.5, 0.5)
                        # pid control
                        pid_bias = pid(bias)
                        steer_cmd = -np.clip(pid_bias / 200 * 0.5, -0.5, 0.5)


                    # 5. 更新共享数据中的转向指令（线程安全）
                    with shared_data.steering_lock:
                        shared_data.steering_cmd_angle.value = steer_cmd

                    cv2.namedWindow('Lane Detection', cv2.WINDOW_NORMAL)
                    cv2.resizeWindow('Lane Detection', net_W, net_H)
                    cv2.imshow('Lane Detection', cv_img_copy)
                    cv2.imwrite(f"./lanedetection/real_run/{time.time()}.jpg", cv_img_copy)
                    cv2.imwrite(f"./lanedetection/real_run_origin/{time.time()}.jpg", cv_img)
                    # print(f'img {time.time()} saved')
                    cv2.waitKey(1)

            time.sleep(0.05)

        except Exception as e:
            print(f"导航进程运行错误: {e}")
            import traceback
            traceback.print_exc()
            time.sleep(0.1)

    # 进程退出清理
    print("车道线导航进程退出")
    torch.cuda.empty_cache()  # 释放GPU缓存

# region main_pass
if __name__ == "__main__":
    pass
