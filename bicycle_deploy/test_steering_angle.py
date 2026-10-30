#!/usr/bin/env python3
"""
转向电机角度实时测试工具

与数据采集代码 (motor_process) 使用完全相同的角度计算逻辑：
  current_steer = (motor_q / 6.33 * 180 / pi - calib) * sync_wheel_ratio

用法:
  python bicycle_deploy/test_steering_angle.py              # 默认 /dev/ttyUSB1
  python bicycle_deploy/test_steering_angle.py /dev/ttyUSB0 # 指定串口
"""

import math
import sys
import time

# ── 复用数据采集中的 SDK 导入逻辑 ──
from utils_process import import_unitree_actuator_sdk

# ── 与 motor_process 完全一致的常量 ──
GEAR_RATIO = 6.33               # 电机减速比
SYNC_WHEEL_RATIO = 24.0 / 33.0  # 同步轮齿轮比
CONTROL_HZ = 50                  # 通信频率


def main():
    dev_path = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB1"

    # ── 初始化 SDK ──
    unitree_sdk = import_unitree_actuator_sdk()
    SerialPort = unitree_sdk.SerialPort
    MotorCmd = unitree_sdk.MotorCmd
    MotorData = unitree_sdk.MotorData
    MotorType = unitree_sdk.MotorType
    MotorMode = unitree_sdk.MotorMode
    queryMotorMode = unitree_sdk.queryMotorMode

    # ── 打开串口 ──
    serial_motor = SerialPort(dev_path)
    print(f"已打开串口: {dev_path}")

    cmd = MotorCmd()
    data = MotorData()

    # 电机配置 —— 被动观测模式 (kp=0, kd=0, tau=0)，只读不控
    data.motorType = MotorType.GO_M8010_6
    cmd.motorType = MotorType.GO_M8010_6
    cmd.mode = queryMotorMode(MotorType.GO_M8010_6, MotorMode.FOC)
    cmd.id = 0
    cmd.kp = 0.0
    cmd.kd = 0.0
    cmd.tau = 0.0
    cmd.dq = 0.0

    # ── 零位标定（与 motor_process 第 411-431 行一致）──
    cmd.q = 0.0
    serial_motor.sendRecv(cmd, data)
    calib_deg = data.q / GEAR_RATIO * 180.0 / math.pi
    print(f"零位标定完成: 编码器上电角度 = {calib_deg:.2f}°")
    print(f"请确保上电时车把已摆正，否则零点偏移。\n")

    # 后续循环中 cmd.q 跟随反馈（与 motor_process 被动模式一致）
    cmd.q = data.q

    print("=" * 60)
    print(f"{'时间(s)':>8}  {'车把角度(°)':>11}  {'角速度(°/s)':>12}  {'电机原始q':>10}")
    print("=" * 60)

    start_time = time.monotonic()

    try:
        while True:
            # ── 与 motor_process 第 449-478 行完全一致的逻辑 ──
            cmd.q = data.q  # 被动模式：跟随当前位置
            serial_motor.sendRecv(cmd, data)

            # 计算车把角度（与第 477 行一致）
            output_shaft_deg = data.q / GEAR_RATIO * 180.0 / math.pi
            steer_angle = (output_shaft_deg - calib_deg) * SYNC_WHEEL_RATIO

            # 计算角速度（与第 479 行一致）
            steer_rate = data.dq / GEAR_RATIO * 180.0 / math.pi * SYNC_WHEEL_RATIO

            elapsed = time.monotonic() - start_time

            print(f"\r{elapsed:8.2f}  {steer_angle:+11.3f}  {steer_rate:+12.3f}  {data.q:10.4f}", end="")

            time.sleep(1.0 / CONTROL_HZ)

    except KeyboardInterrupt:
        print("\n\n已退出。")


if __name__ == "__main__":
    main()
