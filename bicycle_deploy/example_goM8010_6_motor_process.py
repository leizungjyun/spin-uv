'''
Recommended plug-in order:
1. JoyStick
2. Motor
3. Wheel
4. IMU
'''

from utils_process import *

# =============== 主进程 ===============
def main(): 
    print("启动自平衡自行车控制系统...")
    
    # 设置设备权限
    chmod()
    
    # 创建共享数据结构
    shared_data = SharedData()
    
    # 创建帧队列用于进程间图像传输
    frame_queue = mp.Queue(maxsize=3)  # 限制大小避免内存问题
    
    # 查找设备路径
    devices = glob.glob('/dev/ttyUSB*')
    if len(devices) < 3:
        print("错误：未找到足够的串口设备")
        return
    print(f"找到的串口设备: {devices}")
    
    # 这里简化为按顺序分配，实际应用中可能需要更精确的识别
    motor_dev = devices[2]
    wheel_dev = devices[1]
    imu_dev = devices[0]
    
    print(f"IMU设备: {imu_dev}")
    print(f"电机设备: {motor_dev}")
    print(f"轮毂设备: {wheel_dev}")
    
    # 创建进程
    processes = [
        Process(target=joystick_process, args=(shared_data,)),
        Process(target=motor_process, args=(shared_data, motor_dev)),
        Process(target=imu_wt_process, args=(shared_data, imu_dev)),
        Process(target=wheel_process, args=(shared_data, wheel_dev)),
        Process(target=network_process, args=(shared_data,)),
        Process(target=camera_process, args=(shared_data, frame_queue)),
        # Process(target=nomad_process, args=(shared_data, frame_queue)),
        Process(target=lane_process, args=(shared_data, frame_queue)),
        # Process(target=imu_process, args=(shared_data, imu_dev)),
    ]
    
    # 启动所有进程
    for p in processes:
        p.daemon = True
        p.start()
    
    # 等待所有进程结束或用户中断
    try:
        while shared_data.running.value:
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n接收到中断信号, 正在关闭...")
        shared_data.running.value = 0
    
    # 等待所有进程结束
    for p in processes:
        p.join(timeout=2.0)
        if p.is_alive():
            p.terminate()
    
    print("所有进程已终止，程序退出")

if __name__ == "__main__":
    main()

    '''
    传感器种类和执行器种类并不多
    所以一个硬件对应一个进程
    其中涉及IO操作的进程内再嵌套多个线程
    进程间的简单数据通信使用: Value
    线程之间的通信也尽量都使用: Value
    涉及图像较大数据的通信使用: shared_memory

    所以, 创建6个进程:
    1. 手柄进程: 读取手柄数据并发送给其他进程
    2. 转向电机进程: 获取全局的电机控制量, 发送给转向电机, 而后获取转向电机的状态量
    3. IMU进程: 读取IMU数据并发送给其他进程
    4. 轮毂电机进程: 包含2个线程, 分别发送轮毂电机控制指令和读取轮毂电机状态量
    5. 平衡控制进程: 读取IMU数据和轮毂电机状态量, 计算出电机控制量并发送
    6. 相机进程: 读取相机数据并发送给其他进程
    '''
