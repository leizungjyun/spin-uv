import time
import sys
import numpy as np
import math
import device_imu
import device_wheel_queue
from evdev import InputDevice, ecodes  
import threading  
import evdev
from old_versions.balance_control_pid import BicyclePIDController
import pexpect  
import glob
import pyrealsense2 as rs  
import cv2 
from threading import Thread
import queue
from collections import deque  
from test_network import *
# from nomad import context_push_Thread, nomad_Thread
from nomad import *
from sim2real_utils import *
from multiprocessing import Value
# import logging

# 摇杆状态存储  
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
}  

# region global variables
current_q = 0.0
previous_q = 0.0
delta_q = 0.0
# q_to_send = 0.0
left_trigger = 0
# lean_angle = 0.0
sync_wheel_ratio = 33.0/24.0
accelerator = 0
last_accelerator = 0
accelerator_threshold_max = 250
brake = True
already_set_brake = False
shared_human_or_algo = Value('i', 0)    # 0 for human, 1 for algo
steering_angle = Value('f', 0.0)
current_steer_obs = Value('f', 0.0)
MOTOR_CALIB = 53.0    # left is positive, right is negetive
accelerator_unit = 25
frame_lin_vel = Value('f', -0.75)
lean_angle = Value('f', 0.0)
last_lean_angle = Value('f', 0.0)
lean_angle_vel = Value('f', 0.0)
duty_cycle_or_rpm = 0    # 0 for duty cycle, 1 for rpm
last_time_imu_read = time.time()
# endregion

sys.path.append('../../lib')
from unitree_actuator_sdk import *  # type: ignore

# Data update event, callbak function
def updateData(DeviceModel, lean_angle, last_lean_angle, lean_angle_vel):
    global current_q
    global previous_q
    global delta_q
    global last_time_imu_read
    # global lean_angle

    # 获取IMU在Z轴的转动角度
    current_q = DeviceModel.deviceData[80]["AngZ"]  # degree
    delta_q = current_q - previous_q
    delta_q = handleWrapping(delta_q)
    previous_q = current_q

    # 获取IMU在Y轴的转动角度, 作为lean_angle
    lean_angle.value = DeviceModel.deviceData[80]["AngY"] # / 180 * math.pi # degree
    # 角速度
    # lean_angle_vel.value = (lean_angle.value - last_lean_angle.value) / 0.02 # (time.time() - last_time)  / 180 * math.pi
    
    # safety
    if np.abs(lean_angle.value) > 20.0:
        import os
        import signal
        pid = os.getpid()
        for _ in range(5):
            os.kill(pid, signal.SIGINT)
            time.sleep(0.1)

    ct = time.time()
    lean_angle_vel.value = (lean_angle.value - last_lean_angle.value) / (ct - last_time_imu_read)
    last_lean_angle.value = lean_angle.value
    last_time_imu_read = ct
    # print('lean: ', lean_angle.value, 'lean_vel: ', lean_angle_vel.value)

    # print( # "AccX:", DeviceModel.deviceData[80]["AccX"], "\t", 
    #     #   "AccY:", DeviceModel.deviceData[80]["AccY"], "\t", 
    #     #   "AccZ:", DeviceModel.deviceData[80]["AccZ"], "\t", 
    #     #   "AngX:", DeviceModel.deviceData[80]["AngX"], "\t", 
    #       "AngY:", DeviceModel.deviceData[80]["AngY"], "\t", 
    #     #   "AngZ:", DeviceModel.deviceData[80]["AngZ"], end="\r"
    #       )

def handleWrapping(q):
    if q > 180:
        q -= 360
    elif q < -180:
        q += 360
    return q

# region Read Gamepad
def read_gamepad(device, shared_human_or_algo, steering_angle):  
    # global q_to_send  
    global accelerator  
    global last_accelerator
    global accelerator_threshold_max
    global brake
    global duty_cycle_or_rpm
    """持续读取手柄事件的线程函数"""  
    last_update = 0  # 上次更新时间戳  
    interval = 0.05  # 50ms间隔  
    ev_cnt = 0
    
    try:  
        for event in device.read_loop():  
            # print(event)
            if event.type == ecodes.EV_KEY and event.code in axis_states:  
                axis_states[event.code] = event.value
                # 切换人/机
                if axis_states[ecodes.BTN_A] == 1:  # A键：人控
                    shared_human_or_algo.value = 0
                    print('\nHuman control')
                elif axis_states[ecodes.BTN_B] == 1:  # B键：机控
                    shared_human_or_algo.value = 1
                    print('\nAlgorithm control')
                elif axis_states[ecodes.BTN_Y] == 1:  # Y键：切换占空比/转速
                    duty_cycle_or_rpm = 1 - duty_cycle_or_rpm
                    print('\nDuty cycle or RPM:', duty_cycle_or_rpm, end='\n')
                elif axis_states[ecodes.BTN_X] == 1:
                    import os
                    import signal
                    pid = os.getpid()
                    for _ in range(5):
                        os.kill(pid, signal.SIGINT)
                        time.sleep(0.1)

            if event.type == ecodes.EV_ABS and event.code in axis_states:  
                axis_states[event.code] = event.value  

                if shared_human_or_algo.value == 0:
                    steering_angle.value = -axis_states[ecodes.ABS_X]/32768.0*45.0  
                    # print('steering_angle.value:', steering_angle.value)
                    
                    # left reigger 控制油门  
                    # current_time = time.monotonic()  
                    # if current_time - last_update >= interval:  
                    #     accelerator = axis_states[ecodes.ABS_Z]  
                    #     # print('accelerator:', accelerator)  
                    #     last_update = current_time  # 更新最后记录时间  
                    
                    # 十字上下键控制油门
                    if axis_states[ecodes.ABS_HAT0Y] == -1:
                        # last_accelerator = accelerator
                        accelerator += accelerator_unit
                    elif axis_states[ecodes.ABS_HAT0Y] == 1:
                        # last_accelerator = accelerator
                        accelerator -= accelerator_unit * 2
                    
                    # 十字左右键控制刹车
                    if axis_states[ecodes.ABS_HAT0X] == -1:
                        accelerator = 0  # -1000
                        brake = True
                        print('\nBrake')
                    elif axis_states[ecodes.ABS_HAT0X] == 1:
                        accelerator = 0
                        brake = False
                        print("\nGo")

                    # 油门clip
                    if accelerator > accelerator_threshold_max:
                        accelerator = accelerator_threshold_max
                    elif accelerator < 0 and accelerator != -1000:
                        accelerator = 0

                    # print('转向:', steering_angle.value)
                    # print('油门:', accelerator)
    except:  
        pass

def find_joystick_path():
    devices = [InputDevice(path) for path in evdev.list_devices()]  
    for device in devices:
        if device.name == "Microsoft X-Box 360 pad":
            return device.path
    return None

def joystick_call():
    # region JoyStick
    # 初始化设备  
    dev = InputDevice(find_joystick_path())  # 替换为实际设备路径  
    # dev.grab()  # 独占模式避免其他程序干扰  
    
    # 启动读取线程  
    read_thread = threading.Thread(target=read_gamepad, args=(dev, shared_human_or_algo, steering_angle))  
    read_thread.start()
    # endregion

def motor_Thread(dev_path, steering_angle, current_steer_obs):
    global MOTOR_CALIB
    # global q_to_send
    # serial configs of motor
    serial_motor = SerialPort(dev_path)   # type: ignore
    cmd_motor = MotorCmd()                      # type: ignore
    data_motor = MotorData()                    # type: ignore

    # region Motor Ctrl
    while True:
        # q_to_send += delta_q
        steering_angle_to_send = steering_angle.value / sync_wheel_ratio + MOTOR_CALIB      # deg
        # print("转向 in motor:", steering_angle_to_send)

        data_motor.motorType = MotorType.GO_M8010_6     # type: ignore
        cmd_motor.motorType = MotorType.GO_M8010_6      # type: ignore
        cmd_motor.mode = queryMotorMode(MotorType.GO_M8010_6,MotorMode.FOC)  # type: ignore
        cmd_motor.id   = 0
        cmd_motor.q    = steering_angle_to_send / 180 * math.pi * 6.33      # rad
        cmd_motor.dq   = 0 #6.28*queryGearRatio(MotorType.GO_M8010_6)
        cmd_motor.kp   = 3.0   #0.8
        cmd_motor.kd   = 0.15  #0.003
        cmd_motor.tau  = 0.0
        serial_motor.sendRecv(cmd_motor, data_motor)
        # print(f"current steer raw: {data_motor.q / 6.33 * 180 / math.pi:.3f}")
        current_steer_obs.value = (data_motor.q / 6.33 * 180 / math.pi - MOTOR_CALIB) * sync_wheel_ratio    # deg

        time.sleep(0.02) # 0.01s
    # endregion


def motor_call(dev_path):
    motor_thread = threading.Thread(target=motor_Thread, args=(dev_path, steering_angle, current_steer_obs))
    motor_thread.start()


def d435i_call_bike():    
    stop_flag = threading.Event()
    streamer = RealsenseStreamer()
    streamer.start()

    context_thread = threading.Thread(target=context_push_Thread, args=(stop_flag, streamer,))
    context_thread.start()

    nomad_thread = threading.Thread(target=nomad_Thread, args=(stop_flag, shared_human_or_algo, steering_angle))
    nomad_thread.start()
    # nomad_thread.join()

def imu_Thread(dev_path, lean_angle, lean_angle_vel):
    # region IMU
    # serial configs of imu
    name_imu = 'imu'
    serial_imu = dev_path
    baud_rate_imu = 115200
    addrLis_imu = [0x50]    # List of Modbus addresses read

    # 拿到设备模型 Get the device model
    device_imu0 = device_imu.DeviceModel(name_imu, serial_imu, baud_rate_imu, addrLis_imu, lean_angle, last_lean_angle, lean_angle_vel, updateData)
    # 开启设备 Turn on the device
    device_imu0.openDevice()
    # 开启轮询 Enable loop reading
    device_imu0.startLoopRead()
    # endregion


def imu_call(dev_path):
    imu_thread = threading.Thread(target=imu_Thread, args=(dev_path, lean_angle, lean_angle_vel))
    imu_thread.start()

# region Wheel Ctrl
def wheel_control_Thread(device_wheel):
    global accelerator
    global last_accelerator
    global brake
    global already_set_brake
    global duty_cycle_or_rpm
    while True:
        if brake:
            if not already_set_brake:
                if duty_cycle_or_rpm == 0:
                    # duty_cycle mode
                    device_wheel.writeReg(0x01, 0x1775, accelerator, write_reg_type='duty_cycle')
                    device_wheel.set_control_mode('duty_cycle')
                    last_accelerator = accelerator
                elif duty_cycle_or_rpm == 1:
                    # rpm mode
                    device_wheel.writeReg(0x01, 0x1773, 0, write_reg_type='rpm')
                    device_wheel.set_control_mode('rpm')
                # current mode
                # device_wheel.writeReg(0x01, 0x1772, 0, write_reg_type='current')
                # device_wheel.set_control_mode('current')
                already_set_brake = True
        else:
            if last_accelerator != accelerator:
                # device_wheel.writeReg(0x01, 0x177E, 0, write_reg_type='brake')
                if last_accelerator < 0:
                    accelerator = 0
                if accelerator - last_accelerator > 2*accelerator_unit and last_accelerator != -1000:
                    accelerator = 2*accelerator_unit
                print("\n油门:", accelerator)
                if duty_cycle_or_rpm == 0:
                    # duty_cycle mode
                    device_wheel.writeReg(0x01, 0x1775, accelerator, write_reg_type='duty_cycle')
                    device_wheel.set_control_mode('duty_cycle')
                elif duty_cycle_or_rpm == 1:
                    # rpm mode
                    device_wheel.writeReg(0x01, 0x1773, accelerator*20, write_reg_type='rpm')
                    device_wheel.writeReg(0x01, 0x1780, 2000, write_reg_type='rpm')
                    device_wheel.set_control_mode('rpm')
                # current mode
                # device_wheel.writeReg(0x01, 0x1772, accelerator, write_reg_type='current')
                # device_wheel.set_control_mode('current')
                last_accelerator = accelerator
                already_set_brake = False
                # start_time = time.time()
            # print("油门:", accelerator, '@', time.time())
        time.sleep(0.5)
# endregion

def wheel_send_read_run(device_wheel):
    global accelerator
    device_wheel.openDevice()
    device_wheel.startDataSend()
    device_wheel.startLoopRead()
    # device_wheel.set_control_mode('rpm')
    # device_wheel.writeReg(0x01, 0x1773, 0, write_reg_type='rpm')  # 刹车模式
    print('\n油门:', accelerator)

def wheel_call(dev_path):
    # global accelerator
    # serial configs of wheel
    name_wheel = 'wheel'
    serial_wheel = dev_path
    baud_rate_wheel = 115200
    addrLis_wheel = [0x01]    # List of Modbus addresses read
    time.sleep(1)

    device_wheel = device_wheel_queue.DeviceWheel(name_wheel, serial_wheel, baud_rate_wheel, addrLis_wheel, frame_lin_vel, None)
    wheel_send_read_thread = Thread(target=wheel_send_read_run, args=(device_wheel,))
    wheel_send_read_thread.start()

    wheel_control_thread = Thread(target=wheel_control_Thread, args=(device_wheel,))
    wheel_control_thread.start()


def balance_call():
    # region Balance Control
    # 初始化PID控制器
    pid = BicyclePIDController(kp=-0.8, ki=-0.001, kd=-0.2)
    # 根据倾角计算控制量
    steer_angle = pid.compute_steering(lean_angle)
    # 之前的q_to_send是角度，这里也为角度
    # q_to_send = np.degrees(steer_angle)
    # endregion

def chmod():
    password = "nvidia"  # 实际使用时建议从安全存储获取  
    devices = glob.glob('/dev/ttyUSB*')  

    for dev in devices:  
        child = pexpect.spawn(f'sudo chmod 777 {dev}')  
        child.expect('password')  
        child.sendline(password)  
        child.expect(pexpect.EOF)  
    print(f"已设置权限")  

# region Realsense Streamer
class RealsenseStreamer:  
    def __init__(self, max_stack_size=10):  
        self.max_stack_size = max_stack_size  
        self.frame_stack = deque(maxlen=max_stack_size)  
        self.lock = threading.Lock()  
        self.stop_event = threading.Event()  
        self.thread = None  

    def _capture_frames(self):  
        """Background thread capture loop"""  
        pipeline = rs.pipeline()  
        config = rs.config()  
        
        try:  
            # Device initialization (same as original)  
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

            while not self.stop_event.is_set():  
                frames = pipeline.wait_for_frames()  
                
                # Frame processing (same as original)  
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

                # Thread-safe stack update  
                with self.lock:  
                    self.frame_stack.append((color_image, depth_colormap))  

        finally:  
            pipeline.stop()  

    def start(self):  
        """Start capture thread"""  
        self.thread = Thread(target=self._capture_frames)  
        self.thread.start()  

    def get_frame(self):  
        """Get latest frame from stack"""  
        with self.lock:  
            return self.frame_stack[-1] if self.frame_stack else None  

    def stop(self):  
        """Safely stop capture"""  
        self.stop_event.set()  
        # self.thread.join()  
# endregion

def d435i_disp_Thread(stop_event, streamer):  
    disp_frame_rate = 15
    try:  
        while not stop_event.is_set():  
            frame = streamer.get_frame()  
            if frame:  
                color, depth = frame  
                cv2.imshow('Color', color)  
                cv2.imshow('Depth', depth)  
            
            # Add 0.1s delay and handle exit  
            key = cv2.waitKey(1)  
            if key & 0xFF == ord('q') or stop_event.wait(1/disp_frame_rate):  
                break  
    finally:  
        streamer.stop()  
        cv2.destroyAllWindows()  

def d435i_call():  
    stop_flag = threading.Event()  
    streamer = RealsenseStreamer()  
    streamer.start()  

    disp_thread = threading.Thread(target=test_net_Thread, args=(stop_flag, streamer))  
    disp_thread.start()  

def test_net_Thread(stop_event, streamer):
    frame_rate = 15
    test_net = SimpleNet()
    try:
        while not stop_event.is_set():
            frame = streamer.get_frame()
            if frame:
                color, depth = frame
                action = test_net(color)
                print('Action Distribution:', ' '.join([' '.join(['{:0.2f}'.format(item) for item in row]) for row in action.cpu().detach().numpy()]), end='\r') 
            key = cv2.waitKey(1)
            if key & 0xFF == ord('q') or stop_event.wait(1/frame_rate):
                break
    finally:
        streamer.stop()

# region Sim2Real
def sim2real_Thread(lean_angle, lean_angle_vel, frame_lin_vel, steering_angle, current_steer_obs, shared_human_or_algo):
    global accelerator      # 25 per step

    ckpt_path = '/home/nvidia/code/bike_deploy/python/standalized/model_weights/model_latest.pt'
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    loaded_dict = torch.load(ckpt_path)

    # logging.basicConfig(filename='data_logs/sim2real.log',
    #                     filemode='a',
    #                     level=logging.INFO)
    def log_to_file(message, filename='data_logs/sim2real.log'):
        with open(filename, 'a', encoding='utf-8') as f:
            timestamp = time.strftime('%Y-%m-%d %H:%M:%S', time.localtime())
            f.write(f'{timestamp} - INFO - {message}\n')
            f.flush()

    # 记录输入输出数据
    max_frames = 2000
    data_to_log = np.zeros((max_frames, 8))
    log_count = 0
    
    # input: 倾角、倾角角速度、车身线速度、车把转角、上一时刻动作（车把+油门）
    # output: 车把转角、油门
    actor_critic = ActorCritic(
        num_actor_obs=8,
        num_critic_obs=8,
        num_actions=2,
        actor_hidden_dims=[256, 128, 64],
        critic_hidden_dims=[256, 128, 64],
        activation="elu",
        init_noise_std=1.0,
        noise_std_type="scalar",
    )

    actor_critic.load_state_dict(loaded_dict["model_state_dict"])

    # get_inference_policy
    actor_critic.eval()
    actor_critic.to(device)
    policy = actor_critic.act_inference

    input = torch.randn(1, 8).to(device)
    last_output = torch.randn(1, 2).to(device)
    while True:
        if shared_human_or_algo.value == 1:
            # steering_angle.value = last_output[0, 0].clip(-0.78, 0.78)
            input[0, 0] = lean_angle.value
            input[0, 1] = lean_angle_vel.value
            input[0, 2] = current_steer_obs.value
            input[0, 3] = frame_lin_vel.value
            # input[0, 3] = 1.0
            input[0, 4] = last_output[0, 0]
            input[0, 5] = last_output[0, 1]
            input[0, 6] = 0.0
            input[0, 7] = accelerator*20/1445
            # print('lean_angle:', f'{lean_angle.value:.3f}', 
            #     'lean_angle_vel:', f'{lean_angle_vel.value:.3f}', 
            #     'steering_angle:', f'{current_steer_obs.value:.3f}', 
            #     'frame_lin_vel:', f'{frame_lin_vel.value:.3f}', 
            #     'last_output:', last_output.detach().cpu().numpy()[0],
            #     'cmd_x:', f'{input[0, 6].item():.3f}',
            #     'cmd_y:', f'{input[0, 7].item():.3f}',
            #     'erpm:', f'{accelerator*20}',
            # )
            log_message = f'lean_angle: {lean_angle.value:.3f}, ' \
                          f'lean_angle_vel: {lean_angle_vel.value:.3f}, ' \
                          f'steering_angle: {current_steer_obs.value:.3f}, ' \
                          f'frame_lin_vel: {frame_lin_vel.value:.3f}, ' \
                          f'last_out_steer: {last_output[0, 0].item():.3f}, ' \
                          f'last_out_wheel: {last_output[0, 1].item():.3f},'\
                          f'cmd_x: {input[0, 6].item():.3f}, ' \
                          f'cmd_y: {input[0, 7].item():.3f}, ' \
                          f'erpm: {accelerator*20}'
            log_to_file(log_message)
            # print(log_message)

            # infer_start_time = time.time()
            output = policy(input)
            # infer_end_time = time.time()
            # print(f"infer time: {(infer_end_time - infer_start_time) * 1000:.3f} ms")
            steering_angle.value = 0
            # steering_angle.value = -torch.clip(last_output[0, 0] / torch.pi *180, 
            #                                   -45.0, 45.0).detach().cpu().numpy()
            last_output = output
            # print('output steer:', output.clip(-0.78,0.78).detach().cpu().numpy()[0, 0]/math.pi*180)

            # log data
            # if log_count < max_frames:
            #     data_to_log[log_count, :] = input.detach().cpu().numpy()[0]
            #     log_count += 1
            #     print('log_count:', log_count)
            # else:
            #     np.save('data_to_log.npy', data_to_log)
            #     log_count += 1
            #     print('Data logged to data_to_log.npy')
        time.sleep(0.02)

def sim2real_call():
    sim2real_thread = threading.Thread(target=sim2real_Thread, args=(lean_angle, 
                                                                     lean_angle_vel, 
                                                                     frame_lin_vel, 
                                                                     steering_angle, 
                                                                     current_steer_obs, 
                                                                     shared_human_or_algo))
    sim2real_thread.start()
# endregion

'''
以下暂时无用
'''
# def get_realsense_stream_Thread():
#     stream = get_realsense_stream()
#     try:  
#         for color, depth in stream:  
#             # 在此处添加处理逻辑  
#             cv2.imshow('Color', color)  
#             cv2.imshow('Depth', depth)  
#             if cv2.waitKey(1) & 0xFF == ord('q'):  
#                 break  
#     finally:  
#         cv2.destroyAllWindows() 

# def get_realsense_stream():  
#     """持续生成RGB和深度图像的生成器函数  
    
#     Yields:  
#         tuple: (color_image, depth_colormap) 元组，包含：  
#             - color_image (numpy.ndarray): BGR格式的彩色图像 [H, W, 3]  
#             - depth_colormap (numpy.ndarray): 伪彩色化的深度图像 [H, W, 3]  
#     """  
#     pipeline = rs.pipeline()  
#     config = rs.config()  

#     try:  
#         # 设备检测配置  
#         pipeline_wrapper = rs.pipeline_wrapper(pipeline)  
#         pipeline_profile = config.resolve(pipeline_wrapper)  
#         device = pipeline_profile.get_device()  
        
#         # 检查RGB传感器  
#         if not any(s.get_info(rs.camera_info.name) == 'RGB Camera' for s in device.sensors):  
#             raise RuntimeError("需要带有彩色传感器的深度相机")  

#         # 流配置  
#         config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)  
#         product_line = str(device.get_info(rs.camera_info.product_line))  
#         color_res = (960, 540) if product_line == 'L500' else (640, 480)  
#         config.enable_stream(rs.stream.color, *color_res, rs.format.bgr8, 30)  

#         # 启动流  
#         pipeline.start(config)  

#         # 获取深度传感器用于后续缩放  
#         depth_sensor = pipeline_profile.get_device().first_depth_sensor()  
#         depth_scale = depth_sensor.get_depth_scale()  

#         while True:  
#             frames = pipeline.wait_for_frames()  
            
#             # 对齐帧（解决不同分辨率问题）  
#             align = rs.align(rs.stream.color)  
#             aligned_frames = align.process(frames)  

#             depth_frame = aligned_frames.get_depth_frame()  
#             color_frame = aligned_frames.get_color_frame()  
            
#             if not depth_frame or not color_frame:  
#                 continue  

#             # 转换图像数据  
#             color_image = np.asanyarray(color_frame.get_data())  
#             depth_image = np.asanyarray(depth_frame.get_data())  
            
#             # 深度图像伪彩色化  
#             depth_colormap = cv2.applyColorMap(  
#                 cv2.convertScaleAbs(depth_image, alpha=0.03),   
#                 cv2.COLORMAP_JET  
#             )  

#             yield color_image, depth_colormap  

#     finally:  
#         pipeline.stop() 