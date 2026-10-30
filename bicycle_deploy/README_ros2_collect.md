# ROS2 标准采集方案

这份文档对应 Jetson Orin NX 上的正式运行方案。

目标不是继续沿用“Python 多进程自行写图片再导出”的临时路线，而是切到标准 ROS2 采集架构：

1. D435i 使用官方 `realsense2_camera` wrapper
2. 自行车外部 WT IMU、转向电机反馈、轮速由自定义 ROS2 bridge 节点发布
3. 最终直接使用 `ros2 bag record` 录制为 `rosbag2`


## 0. 一次完整使用流程

正式上板时，建议固定按下面顺序操作：

1. 在 Jetson 上安装 ROS2、`realsense2_camera` 和 `rosbag2 mcap` 插件
2. 编译 [ros2_ws](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/ros2_ws)
3. 修改 [bike_state_bridge.yaml](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/ros2_ws/src/cuv_bicycle_data/config/bike_state_bridge.yaml) 的串口路径
4. 修改 [realsense_d435i.yaml](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/ros2_ws/src/cuv_bicycle_data/config/realsense_d435i.yaml) 的相机参数
5. 先启动 `ros2 launch cuv_bicycle_data collect_human.launch.py`
6. 确认 topic 正常、频率正常、车把角和轮速在回传
7. 再执行 `ros2 bag record`
8. 结束后用 `ros2 bag info` 检查录包结果


## 1. 推荐架构

### 1.1 相机链路

使用官方 RealSense ROS2 wrapper：

- `realsense2_camera`

推荐打开：

1. `enable_color:=true`
2. `enable_depth:=true`
3. `enable_infra1:=true`
4. `enable_gyro:=true`
5. `enable_accel:=true`
6. `enable_sync:=true`
7. `align_depth.enable:=true`

这样可以直接获得标准 ROS 话题，例如：

1. `/camera/d435i/color/image_raw`
2. `/camera/d435i/color/camera_info`
3. `/camera/d435i/aligned_depth_to_color/image_raw`
4. `/camera/d435i/aligned_depth_to_color/camera_info`
5. `/camera/d435i/depth/image_rect_raw`
6. `/camera/d435i/infra1/image_rect_raw`
7. D435i 自带 IMU 相关话题


### 1.2 自行车底盘链路

新增 ROS2 包：

[`ros2_ws/src/cuv_bicycle_data`](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/ros2_ws/src/cuv_bicycle_data)

其中：

1. [bike_state_bridge.py](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/ros2_ws/src/cuv_bicycle_data/cuv_bicycle_data/bike_state_bridge.py)
   把现有 WT IMU、转向电机、轮速链路桥接成标准 ROS2 topic
2. [collect_human.launch.py](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/ros2_ws/src/cuv_bicycle_data/launch/collect_human.launch.py)
   同时启动 `realsense2_camera` 和 `bike_state_bridge`
3. [bike_state_bridge.yaml](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/ros2_ws/src/cuv_bicycle_data/config/bike_state_bridge.yaml)
   配置串口、转向模式、轮毂模式
4. [realsense_d435i.yaml](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/ros2_ws/src/cuv_bicycle_data/config/realsense_d435i.yaml)
   配置 D435i 分辨率、对齐和 IMU 开关


## 2. Jetson 依赖

在 Jetson 上安装：

```bash
sudo apt update
sudo apt install -y \
  ros-$ROS_DISTRO-ros-base \
  ros-$ROS_DISTRO-rosbag2-storage-mcap \
  ros-$ROS_DISTRO-librealsense2* \
  ros-$ROS_DISTRO-realsense2-*
```

如果 `realsense2_camera` 的 deb 包版本不合适，再考虑按官方 README 从源码编译。

如果要启用转向电机反馈，还需要保证 `unitree_actuator_sdk` 能被当前 Python 环境导入。

推荐做法：

```bash
export UNITREE_ACTUATOR_SDK_ROOT=/path/to/unitree_actuator_sdk
```

如果你已经知道 Python 模块所在目录，也可以直接写：

```bash
export UNITREE_ACTUATOR_SDK_PYTHONPATH=/path/to/unitree_actuator_sdk/lib
```

建议把它写进 `~/.bashrc`：

```bash
echo 'export UNITREE_ACTUATOR_SDK_ROOT=/path/to/unitree_actuator_sdk' >> ~/.bashrc
source ~/.bashrc
```

验证方式：

```bash
python -c "import unitree_actuator_sdk; print(unitree_actuator_sdk.__file__)"
```


## 3. 编译

在 Jetson 上执行：

```bash
cd /path/to/CUVscapes/bicycle_deploy/ros2_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install
source install/setup.bash
```


## 4. 配置

先改这两个文件：

1. [bike_state_bridge.yaml](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/ros2_ws/src/cuv_bicycle_data/config/bike_state_bridge.yaml)
2. [realsense_d435i.yaml](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/ros2_ws/src/cuv_bicycle_data/config/realsense_d435i.yaml)

重点改：

1. `imu_device`
2. `wheel_device`
3. `motor_device`
4. `wheel_mode`
5. `depth_module.profile`
6. `rgb_camera.profile`

推荐优先使用固定串口名，例如 `/dev/serial/by-id/...`，不要长期依赖 `/dev/ttyUSB0/1/2` 顺序。

### 4.0 串口权限

当前代码默认已经关闭自动 `sudo chmod`。
正式做法不要依赖程序里用 `pexpect` 自动输密码，而是直接在系统层处理串口权限。

推荐做法：

```bash
sudo usermod -aG dialout $USER
newgrp dialout
```

执行后再确认：

```bash
groups
ls -l /dev/ttyUSB*
```

如果只是临时测试，也可以手动执行：

```bash
sudo chmod 666 /dev/ttyUSB0 /dev/ttyUSB1 /dev/ttyUSB2
```

但这只是临时方案，重启后通常还要重新执行。

### 4.1 推荐底盘配置

如果当前目标是“人骑行为主，系统只记录”，建议先用这组配置起步：

1. `steering_mode: passive_observe`
2. `wheel_mode: disabled`
3. `start_joystick: false`

含义是：

1. 转向电机保留反馈链路，只观测车把角
2. 轮毂进程保留速度读取，且不会再向轮毂发送 `rpm=0` 或刹车闭环指令
3. ROS2 采集不依赖手柄输入


## 5. 启动

```bash
cd /path/to/CUVscapes/bicycle_deploy/ros2_ws
source /opt/ros/$ROS_DISTRO/setup.bash
source install/setup.bash
ros2 launch cuv_bicycle_data collect_human.launch.py
```

启动后建议先检查：

```bash
ros2 node list
ros2 topic list
ros2 topic hz /camera/d435i/color/image_raw
ros2 topic hz /camera/d435i/aligned_depth_to_color/image_raw
ros2 topic echo /vehicle/imu/external --once
ros2 topic echo /vehicle/steering/joint_states --once
ros2 topic echo /vehicle/wheel/twist --once
```


## 6. 录 rosbag2

推荐直接在线录包，而不是先写自定义目录再导出。

示例：

```bash
mkdir -p ~/bags
cd ~/bags
ros2 bag record -s mcap -o bike_human_session_001 \
  /camera/d435i/color/image_raw \
  /camera/d435i/color/camera_info \
  /camera/d435i/aligned_depth_to_color/image_raw \
  /camera/d435i/aligned_depth_to_color/camera_info \
  /camera/d435i/depth/image_rect_raw \
  /camera/d435i/infra1/image_rect_raw \
  /vehicle/imu/external \
  /vehicle/wheel/twist \
  /vehicle/steering/joint_states \
  /vehicle/state_json
```

如果你们希望把 D435i 自带 IMU 也一起录进去，再额外加上 wrapper 实际发布出的 IMU topic。

### 6.1 录包后检查

录完后立刻执行：

```bash
ros2 bag info ~/bags/bike_human_session_001
```

重点看：

1. topic 数量是否齐全
2. `color`、`aligned_depth_to_color`、`imu/external`、`steering/joint_states` 是否都在
3. 总消息数是否明显异常
4. 时长是否符合预期

如果需要快速回放检查：

```bash
ros2 bag play ~/bags/bike_human_session_001
```


## 7. 当前这版 ROS2 bridge 发布的 topic

1. `/vehicle/imu/external`
   `sensor_msgs/Imu`
2. `/vehicle/wheel/twist`
   `geometry_msgs/TwistStamped`
3. `/vehicle/steering/joint_states`
   `sensor_msgs/JointState`
4. `/vehicle/state_json`
   `std_msgs/String`


## 8. 时间同步策略

正式 ROS2 方案按老师要求使用系统时间戳软同步。

做法是：

1. 每路底盘传感器在采样时保存系统时间戳 `*_system_timestamp_ns`
2. bridge 节点直接用这些系统时间戳填 ROS 消息 `header.stamp`
3. D435i 图像时间戳由官方 wrapper 处理
4. 最终用 `ros2 bag record` 按 topic 原样录制

当前代码中仍保留单调时钟字段，用于离线调试采样时延，但标准 ROS 录包流程优先看系统时间。


## 9. 当前限制

1. bridge 节点目前复用了旧的底层硬件进程，还不是完全 ROS-native 驱动。
2. D435i 内置 IMU 由 `realsense2_camera` wrapper 负责，当前自定义 bridge 不参与它的发布。
3. `state_json` 目前还是 `std_msgs/String`，如果后面字段稳定，建议再定义自有 msg。
4. 串口设备长期还是建议配 udev 规则，避免热插拔后设备号漂移。


## 10. 常见排查

### 10.1 启动后没有相机 topic

检查：

```bash
ros2 node list
ros2 topic list | grep camera
lsusb
```

优先确认：

1. D435i 是否被 Jetson 正常识别
2. `realsense2_camera` 是否安装成功
3. `realsense_d435i.yaml` 的参数名是否和当前 wrapper 版本兼容

### 10.2 有相机 topic 但深度没有对齐

先看：

```bash
ros2 param get /camera/d435i/camera align_depth.enable
```

应当返回启用状态。若没有生效，优先检查 wrapper 版本和参数文件是否正确加载。

### 10.3 有桥接节点但没有底盘数据

先看：

```bash
ros2 topic echo /vehicle/state_json --once
```

如果没有数据，重点检查：

1. [bike_state_bridge.yaml](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/ros2_ws/src/cuv_bicycle_data/config/bike_state_bridge.yaml) 中串口路径
2. 串口权限
3. 转向电机、WT IMU、轮毂控制器是否已上电
4. `unitree_actuator_sdk` 是否能被当前 Python 环境导入
5. 如果 IMU 正常但转向和轮毂为 0，优先怀疑 `wheel_device` / `motor_device` 串口映射错误，而不是时间同步或 bag 录制逻辑

### 10.4 bag 很大或掉帧明显

优先尝试：

1. 先保持 `1280x720@30`
2. 暂时关闭 `infra1`
3. 暂时不要录 D435i 自带 IMU
4. 优先使用 `mcap`
