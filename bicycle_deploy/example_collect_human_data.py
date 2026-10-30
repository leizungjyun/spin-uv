import glob
import os
import time
from multiprocessing import Process, Queue

import yaml

from collect_processes import (
    camera_collect_process,
    prepare_collection_session,
    recorder_process,
    state_sampler_process,
)
from utils_process import SharedData, chmod, imu_wt_process, joystick_process, motor_process, wheel_process


def load_config(config_path):
    with open(config_path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def resolve_device_paths(config):
    device_cfg = config.get("devices", {})
    resolved = {
        "imu": str(device_cfg.get("imu", "")).strip(),
        "wheel": str(device_cfg.get("wheel", "")).strip(),
        "motor": str(device_cfg.get("motor", "")).strip(),
    }
    auto_assigned = {}

    auto_devices = sorted(glob.glob("/dev/ttyUSB*"))
    if auto_devices:
        if not resolved["imu"] and len(auto_devices) >= 1:
            resolved["imu"] = auto_devices[0]
            auto_assigned["imu"] = auto_devices[0]
        if not resolved["wheel"] and len(auto_devices) >= 2:
            resolved["wheel"] = auto_devices[1]
            auto_assigned["wheel"] = auto_devices[1]
        if not resolved["motor"] and len(auto_devices) >= 3:
            resolved["motor"] = auto_devices[2]
            auto_assigned["motor"] = auto_devices[2]

    return resolved, auto_assigned, auto_devices


def configure_shared_data(shared_data, config):
    shared_data.run_mode.value = 1
    shared_data.recording_enabled.value = 1
    shared_data.session_start_ns.value = time.monotonic_ns()
    shared_data.human_or_algo.value = 0

    steering_cfg = config.get("steering", {})
    shared_data.steering_motor_mode.value = 1 if steering_cfg.get("mode", "passive_observe") == "passive_observe" else 0

    wheel_cfg = config.get("wheel", {})
    wheel_mode = wheel_cfg.get("mode", "disabled")
    if wheel_mode == "fixed_rpm":
        shared_data.duty_cycle_or_rpm.value = 1
        shared_data.brake.value = 0
        shared_data.accelerator.value = int(float(wheel_cfg.get("fixed_rpm_erpm", 0)) / 20.0)
    elif wheel_mode == "joystick_rpm":
        shared_data.duty_cycle_or_rpm.value = 1
        shared_data.brake.value = 1
        shared_data.accelerator.value = 0
    elif wheel_mode == "joystick_duty":
        shared_data.duty_cycle_or_rpm.value = 0
        shared_data.brake.value = 1
        shared_data.accelerator.value = 0
    else:
        # -1 表示采集模式下的“只观测轮速，不向轮毂发送控制指令”。
        shared_data.duty_cycle_or_rpm.value = -1
        shared_data.brake.value = 0
        shared_data.accelerator.value = 0


def _check_sensor_ready(shared_data, config):
    checks = [("imu", lambda: shared_data.imu_host_timestamp_ns.value > 0)]
    if config.get("steering", {}).get("enabled", True):
        checks.append(("steering", lambda: shared_data.steer_timestamp_ns.value > 0))
    if config.get("wheel", {}).get("enabled", True):
        checks.append(("wheel", lambda: shared_data.wheel_timestamp_ns.value > 0))
    return {name: probe() for name, probe in checks}


def wait_for_sensor_health(shared_data, config):
    timeout_s = max(float(config.get("system", {}).get("startup_health_timeout_s", 3.0)), 0.5)
    deadline = time.time() + timeout_s
    last_status = {}

    while time.time() < deadline and shared_data.running.value:
        status = _check_sensor_ready(shared_data, config)
        last_status = status
        if all(status.values()):
            print(f"采集链路自检通过: {status}")
            return True
        time.sleep(0.1)

    status = last_status or _check_sensor_ready(shared_data, config)
    failed = [name for name, ok in status.items() if not ok]
    if failed:
        print(f"采集链路自检失败，以下传感器在 {timeout_s:.1f}s 内没有更新数据: {failed}")
        if "steering" in failed:
            print("转向排查: 检查 Unitree SDK 导入、转向电机上电、motor 串口映射和串口权限。")
        if "wheel" in failed:
            print("轮毂排查: 检查 wheel 串口映射、轮毂控制器上电，以及串口是否实际打开成功。")
        if "imu" in failed:
            print("IMU排查: 检查 WT IMU 串口权限、供电和设备路径。")
    return False


def main():
    config_path = os.path.join(os.path.dirname(__file__), "config", "collect_human.yaml")
    config = load_config(config_path)

    if config.get("system", {}).get("apply_chmod", True):
        chmod()

    device_paths, auto_assigned, auto_devices = resolve_device_paths(config)
    session_dir, sequence_id = prepare_collection_session(config, device_paths)

    print("启动人类骑行数据采集模式...")
    print(f"sequence_id: {sequence_id}")
    print(f"session_dir: {session_dir}")
    print(f"device_paths: {device_paths}")
    if auto_assigned:
        print(f"警告: 以下设备路径来自 /dev/ttyUSB* 顺序自动推断: {auto_assigned}")
        print(f"当前检测到的 ttyUSB 设备顺序: {auto_devices}")
        print("如果 IMU 正常但轮毂/转向无数据，优先在 config/collect_human.yaml 里显式填写 devices.imu/wheel/motor。")

    shared_data = SharedData()
    configure_shared_data(shared_data, config)
    record_queue = Queue(maxsize=int(config.get("recording", {}).get("queue_size", 2048)))

    processes = [
        Process(target=recorder_process, args=(shared_data, record_queue, session_dir, config)),
        Process(target=state_sampler_process, args=(shared_data, record_queue, config)),
    ]

    if config.get("controls", {}).get("start_joystick_process", True):
        processes.append(Process(target=joystick_process, args=(shared_data,)))

    if config.get("steering", {}).get("enabled", True):
        if not device_paths.get("motor"):
            raise RuntimeError("未解析到转向电机串口，无法进入被动转向观测模式。")
        processes.append(Process(target=motor_process, args=(shared_data, device_paths["motor"])))

    if not device_paths.get("imu"):
        raise RuntimeError("未解析到IMU串口。")
    processes.append(Process(target=imu_wt_process, args=(shared_data, device_paths["imu"])))

    if config.get("wheel", {}).get("enabled", True):
        if not device_paths.get("wheel"):
            raise RuntimeError("未解析到轮毂串口。")
        processes.append(Process(target=wheel_process, args=(shared_data, device_paths["wheel"])))

    if config.get("camera", {}).get("enabled", True):
        processes.append(Process(target=camera_collect_process, args=(shared_data, record_queue, session_dir, config)))

    for process in processes:
        process.daemon = True
        process.start()

    try:
        wait_for_sensor_health(shared_data, config)
        # 重置 session 起始时间，使 relative_time_s 从此刻开始计时
        shared_data.session_start_ns.value = time.monotonic_ns()
        while shared_data.running.value:
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n接收到中断信号，正在关闭采集...")
        shared_data.running.value = 0

    for process in processes:
        process.join(timeout=3.0)
        if process.is_alive():
            process.terminate()

    print("采集模式已退出。")


if __name__ == "__main__":
    main()
