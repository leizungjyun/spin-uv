# 人类骑行数据采集模式说明

## 0. 文档选择

当前仓库现在有两套采集说明：

1. [README_collect.md](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/README_collect.md)
   说明现有非 ROS 目录化采集方案和离线导出方案
2. [README_ros2_collect.md](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/README_ros2_collect.md)
   说明 Jetson Orin NX 上推荐使用的标准 ROS2 采集方案

如果你们的正式目标是：

1. Jetson Orin NX 上运行
2. D435i 用官方 ROS wrapper
3. 最终直接录 `rosbag2`

那后续部署、启动、录包和排错，优先看：

[README_ros2_collect.md](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/README_ros2_collect.md)

## 1. 目标

本说明对应第一版人类骑行数据采集模式。

目标不是替换现有自动平衡控制入口，而是在不破坏原有功能的前提下，新增一个独立入口，用现有硬件系统完成：

1. 人类骑上自行车进行控制。
2. 转向电机尽量不主动控把，但继续提供车把角观测。
3. WT IMU、轮毂速度、D435i 图像与相机元数据统一落盘。
4. 保证 RGB 与深度图严格像素对齐，便于后续融合和标注。
5. 形成后续整理成正式数据集并导出为 rosbag2 的原始序列。


## 1.1 部署形态

当前代码可以先在笔记本上开发和联调，但最终推荐部署在 Jetson Orin NX 上使用。

原因：

1. D435i 的高分辨率采集和多路图像写盘更适合放在边缘设备上跑。
2. `rosbag2` 导出或直接使用 ROS2 录包，也更适合在 Jetson 上完成。
3. 你当前这台笔记本没有 ROS2 运行环境，因此文档中的 `rosbag2` 导出脚本只能在安装 ROS2 后运行。


## 1.2 Jetson Orin NX 上安装 ROS2

先在板卡上确认系统版本：

```bash
uname -m
lsb_release -a
dpkg-query --show nvidia-l4t-core
```

推荐按 JetPack 和 Ubuntu 版本选择：

1. `JetPack 6.0 / 6.1`，通常是 `Ubuntu 22.04`
   推荐安装 `ROS 2 Humble`
2. `JetPack 5.1.x`，通常是 `Ubuntu 20.04`
   只能直接走 `ROS 2 Foxy`

注意：

1. `ROS 2 Humble` 官方二进制包支持 `Ubuntu 22.04 arm64`。
2. `ROS 2 Foxy` 官方二进制包支持 `Ubuntu 20.04 arm64`，但已经 EOL，只建议在必须保留 JetPack 5.1.x 时使用。
3. 如果你们的 Orin NX 还没定系统版本，我建议优先用 `JetPack 6.1 + Ubuntu 22.04 + ROS 2 Humble`。

### 1.2.1 JetPack 6.x / Ubuntu 22.04 安装 ROS 2 Humble

执行：

```bash
sudo apt update
sudo apt install -y locales curl software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo add-apt-repository universe
sudo apt update

export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update
sudo apt upgrade -y
sudo apt install -y ros-humble-ros-base ros-dev-tools

echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source /opt/ros/humble/setup.bash
```

推荐验证：

```bash
ros2 --help
python3 -c "import rosbag2_py; print('rosbag2_py ok')"
```

### 1.2.2 JetPack 5.1.x / Ubuntu 20.04 安装 ROS 2 Foxy

这条路线仅用于兼容旧系统。

执行：

```bash
sudo apt update
sudo apt install -y locales curl software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo add-apt-repository universe
sudo apt update

sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt upgrade -y
sudo apt install -y ros-foxy-ros-base python3-argcomplete ros-dev-tools

echo "source /opt/ros/foxy/setup.bash" >> ~/.bashrc
source /opt/ros/foxy/setup.bash
```

推荐验证：

```bash
ros2 --help
python3 -c "import rosbag2_py; print('rosbag2_py ok')"
```

### 1.2.3 板卡部署建议

1. 采集主流程、相机驱动、`rosbag2` 导出都建议在同一块 Orin NX 上完成。
2. 笔记本继续用于代码开发、文档编写、离线检查即可。
3. 真正上板前，先确认 `pyrealsense2`、`cv2`、串口权限、D435i 识别和 WT IMU 串口都正常。


## 2. 新增入口

启动脚本：

```bash
python bicycle_deploy/example_collect_human_data.py
```

原有自动平衡入口仍然保留：

```bash
python bicycle_deploy/example_goM8010_6_motor_process.py
```

两者用途不同，不要混用。

说明：

1. 当前配置里 `system.apply_chmod` 默认已经关闭。
2. 不再推荐程序启动时自动用 `sudo chmod` 改串口权限。
3. 更稳的做法是提前把用户加入 `dialout` 组，或使用固定的 udev 规则。


## 3. 第一版实现内容

### 3.1 采集进程组成

第一版采集模式会启动以下进程：

1. `recorder_process`
2. `state_sampler_process`
3. `joystick_process`（可在配置里关闭）
4. `motor_process`
5. `imu_wt_process`
6. `wheel_process`
7. `camera_collect_process`

不会启动：

1. `network_process`
2. `lane_process`
3. `nomad_process`


### 3.2 转向电机模式

第一版默认配置为：

```yaml
steering:
  enabled: true
  mode: passive_observe
```

其含义是：

1. 仍保留 Unitree 电机通信链路。
2. 继续通过 `sendRecv` 读回电机反馈角度。
3. 不再按原自动平衡逻辑给车把发位置控制目标。
4. 当前实现采用“零增益、零扭矩、保留反馈”的低干预方式。

注意：

1. 这一步的目标是“尽量低干预地观测车把角”，不是严格证明电机物理上完全无力矩。
2. 上车前必须先空载验证，确认车把没有明显回正力或对抗感。
3. 如果实测仍有干预，需要再根据电机 SDK 的实机表现继续细调。


### 3.3 轮毂模式

在 `config/collect_human.yaml` 中可配置：

```yaml
wheel:
  enabled: true
  mode: disabled
  fixed_rpm_erpm: 0
```

支持的第一版模式：

1. `disabled`
   启动轮毂进程并读取速度，且不会再向轮毂下发 `rpm=0`、刹车或占空比命令。这个模式现在是真正的“只观测轮速”。
2. `joystick_rpm`
   用手柄控制轮毂转速。
3. `joystick_duty`
   用手柄控制占空比。
4. `fixed_rpm`
   用配置里固定的 `fixed_rpm_erpm` 给恒定轮速指令。


## 4. 配置文件

路径：

[`collect_human.yaml`](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/config/collect_human.yaml)

核心字段：

### 4.1 数据集级元数据

```yaml
dataset:
  base_dir: ./dataset_sequences
  urban_village_id: uv_demo
  route_id: route_demo
  sequence_id: ""
  operator: ""
  notes: "human riding data collection v1"
```

如果 `sequence_id` 留空，会自动生成形如 `sequence_YYYYMMDD_HHMMSS` 的序列号。


### 4.2 环境标签

```yaml
environment:
  time_of_day: day
  weather: sunny
  road_width_level: medium
  lane_marking_level: weak
  road_condition_level: good
  scene_shrubbery_level: static
```

这些字段会写入 `meta/session.json`，用于后续整理正式数据集。


### 4.3 相机参数

```yaml
camera:
  enabled: true
  camera_model: D435i
  color_width: 1280
  color_height: 720
  depth_width: 1280
  depth_height: 720
  fps: 30
  enable_ir: true
  align_depth_to_color: true
```

说明：

1. 默认按 D435i 的成对 RGB-depth 采集推荐分辨率设置为 `1280x720@30`。
2. 当前 `depth` 保存的是“对齐到 RGB 坐标系”的深度图。
3. 同时会额外保存一份 `depth_native`，保留深度相机原始坐标系下的深度图。


### 4.4 底盘与启动检查配置

```yaml
steering:
  enabled: true
  mode: passive_observe

wheel:
  enabled: true
  mode: disabled
  fixed_rpm_erpm: 0

system:
  apply_chmod: false
  startup_health_timeout_s: 3.0

devices:
  imu: ""
  wheel: ""
  motor: ""
```

说明：

1. `steering.mode: passive_observe` 表示保留 Unitree 通信链路，只读取编码器反馈，不按旧平衡逻辑给位置控制目标。
2. `wheel.mode: disabled` 现在是纯观测模式，不会主动刹车，也不会发送 `rpm=0` 闭环命令。
3. `startup_health_timeout_s` 是采集启动后的自检超时；如果 IMU、车把角或轮速在这个时间内没有任何时间戳更新，程序会直接判定启动失败，避免继续写假 `0`。
4. `devices.*` 如果留空，程序仍会按 `/dev/ttyUSB*` 顺序自动猜测；这只是兼容旧流程，不是稳定方案。
5. 只要出现“IMU 正常，但轮毂和转向全 0”，优先不要怀疑 CSV 或时间同步，先检查 `devices.imu/wheel/motor` 的串口映射是否写对。


## 5. 产物目录结构

每次采集会在 `dataset.base_dir/sequence_id/` 下生成目录：

```text
dataset_sequences/
  sequence_20260329_210000/
    meta/
      session.json
      config_snapshot.json
      camera.json
    state/
      state.csv
    events/
      events.csv
    frames/
      frame_index.csv
      synced_frame_state.csv
      rgb/
      depth/
      depth_native/
      depth_preview/
      ir/
```

树状图里每个目录和文件的作用如下。

### 5.1 根目录

`dataset_sequences/`

作用：

1. 所有采集序列的根目录。
2. 每一次采集会生成一个独立序列文件夹。
3. 序列之间互相独立，便于后续筛选、清洗、导出和打包。

`sequence_YYYYMMDD_HHMMSS/`

作用：

1. 一次完整采集任务对应一个序列目录。
2. 这个目录就是后续做数据清洗、导出 `rosbag2`、统计质量和人工复核的基本单位。
3. 序列名默认由启动时间自动生成，也可以通过配置手工指定。

### 5.2 `meta/`

`meta/`

作用：

1. 存放这次采集的元数据和启动配置快照。
2. 这些文件不是逐帧传感器流，而是“这次序列整体是什么、怎么采的、用什么设备采的”。

`meta/session.json`

作用：

1. 记录这次序列的身份信息，例如 `sequence_id`、`route_id`、`operator`、`notes`。
2. 记录环境标签，例如 `time_of_day`、`weather`、道路条件等。
3. 记录启动时解析到的 `device_paths`，也就是这次实际把哪个串口当成 `imu/wheel/motor`。
4. 用途是后续做数据集索引、按场景筛选、排查设备映射问题。

`meta/config_snapshot.json`

作用：

1. 保存启动时整个 `collect_human.yaml` 的快照。
2. 用途是复现这次采集配置，例如分辨率、是否启用 IR、轮毂模式、转向模式。
3. 当后面你们改过配置再回头看老数据时，这个文件能告诉你“当时到底是怎么跑的”。

`meta/camera.json`

作用：

1. 保存这次相机真实读取到的参数，而不是仅仅保存配置文件里的目标值。
2. 包括 RGB/depth/IR 分辨率、内参、畸变、外参、曝光、增益、时间戳域等。
3. 是后续做图像标定、深度-RGB 对齐检查、导出 `CameraInfo`、排查相机异常的核心文件。

### 5.3 `state/`

`state/`

作用：

1. 存放车身状态和底盘状态流。
2. 这是非图像模态的主数据目录。

`state/state.csv`

作用：

1. 按固定频率采样共享状态，记录车身状态时间序列。
2. 主要包含：
   `speed_mps`、`wheel_rpm`、`steering_angle_actual_deg`、`steering_rate_deg_s`、`roll/pitch/yaw`、`gyro_x/y/z`、`acc_x/y/z`、控制模式、各类时间戳。
3. 这是后续做多模态学习、时序对齐、动力学分析的主要状态文件。
4. 注意：
   这个文件会按采样频率持续写入。
   如果底盘硬件进程根本没起来，它也可能持续写出一整段全 0 行。
   所以它既是数据文件，也是排查底盘状态链路是否真正工作的证据。

### 5.4 `events/`

`events/`

作用：

1. 存放采集过程中的事件流，而不是连续状态流。
2. 事件频率低，但对排查问题很重要。

`events/events.csv`

作用：

1. 记录如 `session_start`、`session_stop`、异常、人工标记等事件。
2. 第一版目前事件还不多，但这个文件是后面补异常日志、人工备注、开始结束标记的标准入口。
3. 用途是帮助后续判断“一段数据什么时候开始、什么时候中断、有没有异常退出”。

### 5.5 `frames/`

`frames/`

作用：

1. 存放图像帧及其索引文件。
2. 图像本体和图像索引分开放，方便批量访问和后续导出。

`frames/frame_index.csv`

作用：

1. 每一帧图像对应一行索引。
2. 这一行会告诉你该帧的 `frame_id`、时间戳、RGB 路径、depth 路径、depth native 路径、IR 路径、以及相机侧 frame number / sensor timestamp。
3. 用途是把磁盘上的 PNG/JPG 文件和时序信息关联起来。
4. 后续做离线导出 `rosbag2`、构建训练样本、检查丢帧时，优先看这个文件。

`frames/synced_frame_state.csv`

作用：

1. 这是“以图像帧为锚点”的同步表。
2. 每一行对应一帧图像，并附上该时刻最近的 IMU、车把角、轮速等状态值和时间差。
3. 它不是原始传感器流，而是给多模态对齐和样本构建用的“对齐结果表”。
4. 后续做图像-状态配对时，这个文件比直接硬对 `state.csv` 更方便。

`frames/rgb/`

作用：

1. 存放 RGB 原始图像帧。
2. 这些图像是视觉主模态，是后续检测、分割、导航、表征学习的核心输入之一。

`frames/depth/`

作用：

1. 存放已经对齐到 RGB 坐标系的深度图。
2. 这里的每个像素，设计目标就是和同名 RGB 图像像素一一对应。
3. 这是后续做 RGB-depth 融合时最重要的深度目录。

`frames/depth_native/`

作用：

1. 存放深度相机原始坐标系下的深度图。
2. 它没有对齐到 RGB，保留的是深度传感器原生输出。
3. 用途是：
   检查对齐前后的差异、做底层相机排查、保留最原始深度信息。
4. 如果你们只做上层融合，主用的是 `frames/depth/`；如果做底层相机分析，才会重点用 `depth_native/`。

`frames/depth_preview/`

作用：

1. 存放深度伪彩图预览图。
2. 这是给人眼快速检查用的，不是主训练数据。
3. 原始深度图是 `16UC1`，人眼直接看不直观，所以这里会保存一份伪彩色版本，方便快速检查深度有没有正常出图。
4. 如果后面要节省磁盘空间，这个目录可以考虑关闭或不纳入正式数据集主资产。

`frames/ir/`

作用：

1. 存放 D435i 红外图像。
2. 这是辅助模态，不是主视觉模态。
3. 用途包括：
   弱光条件分析、深度质量排查、额外多模态研究。
4. 如果你们最终数据集不需要红外，可以关闭保存。

### 5.6 哪些是主数据，哪些是辅助数据

主数据：

1. `meta/session.json`
2. `meta/camera.json`
3. `state/state.csv`
4. `frames/frame_index.csv`
5. `frames/synced_frame_state.csv`
6. `frames/rgb/`
7. `frames/depth/`

辅助或调试数据：

1. `meta/config_snapshot.json`
2. `events/events.csv`
3. `frames/depth_native/`
4. `frames/depth_preview/`
5. `frames/ir/`

### 5.7 为什么有时某些文件会缺失

如果某些文件或目录没有出现，常见原因有三类：

1. 对应保存开关被关闭了。
   例如禁用 `save_ir` 后，`frames/ir/` 可能为空或不再新增内容。
2. 采集过程异常中断了。
   例如图像写了一部分，但索引文件没有完整刷盘。
3. 板卡上实际运行的代码版本比当前仓库旧。
   例如旧版程序可能还没有生成 `frame_index.csv` 或 `synced_frame_state.csv`。


## 6. 时间同步设计

这一版已经把时间同步分成两类时钟，不再混用。

### 6.1 两种时间戳

1. `timestamp_ns`
   这是主机墙上时钟，来自 `time.time_ns()`。
   用途是给数据集提供绝对时间、人类可读时间，以及后续 rosbag2 导出时的主时间戳。
2. `sync_timestamp_ns`
   这是主机单调时钟，来自 `time.monotonic_ns()`。
   用途是跨进程、跨传感器做内部诊断和时延分析。

当前项目老师认可“系统时间戳软同步”，所以正式数据集和 rosbag2 导出优先使用 `timestamp_ns`。
`sync_timestamp_ns` 仍然保留，主要用于调试和排查对齐误差。


### 6.2 为什么要用 `monotonic_ns`

`time.time_ns()` 可能被系统校时、NTP、手动改时钟影响。

而 `time.monotonic_ns()` 不会倒退，更适合：

1. 相机帧与 IMU 对齐
2. 相机帧与车把角反馈对齐
3. 相机帧与轮速对齐
4. 计算各传感器相对时延


### 6.3 当前同步策略

当前实现使用“相机帧为锚点”的软同步方案：

1. 相机拿到一帧时，立即生成该帧的 `sync_timestamp_ns`。
2. 同时读取共享内存中最近一次的 IMU、转向、轮速状态。
3. 记录这些状态各自最近一次更新的 `*_sync_timestamp_ns`。
4. 计算每个传感器相对该帧的时间差 `*_age_us`。

输出文件：

`frames/synced_frame_state.csv`

它是后续多模态对齐的主表。


### 6.4 当前能保证什么

当前版本可以保证：

1. 所有正式导出数据都带统一主机系统时间戳。
2. 每个相机帧都有对应的最近 IMU/转向/轮速观测。
3. 每个对齐结果都带有显式时间差，而不是隐式假设“完全同时”。


### 6.5 当前不能假装保证什么

当前版本不能宣称实现了“硬件级绝对同步”。

原因是：

1. WT IMU、轮毂控制器、Unitree 转向电机、RealSense 并没有共享同一个物理时钟。
2. 串口和 USB 设备的上报链路本身存在传输和调度延迟。
3. 轮毂与转向电机代码里没有设备原生硬件时间戳，只能记录主机接收时刻。

所以这一版是“系统时间戳软同步 + 单调时钟调试辅助”，不是“外部触发线级硬同步”。


### 6.6 如果后续要更严格

如果后续对齐误差要求继续提高，需要走硬件方案，而不只是软件方案：

1. RealSense 使用官方支持的硬件同步方案。
2. 给 IMU/电机/轮毂接入统一时钟源或统一 MCU 网关。
3. 让串口设备上报原生设备计时戳，而不是只靠主机接收时刻。
4. 最终以统一硬件时基做数据融合。


## 7. 各文件含义

### 6.1 `meta/session.json`

记录：

1. `urban_village_id`
2. `route_id`
3. `sequence_id`
4. 采集人
5. 环境标签
6. 设备路径
7. 当前采集配置快照的摘要


### 6.2 `meta/camera.json`

记录第一版可拿到的相机元数据：

1. `rgb_width`
2. `rgb_height`
3. `rgb_intrinsics`
4. `rgb_distortion`
5. `rgb_exposure`
6. `rgb_gain`
7. `rgb_white_balance`
8. `depth_intrinsics`
9. `rgb_to_depth_extrinsics`
10. `depth_scale_m`
11. `depth_range_min_m`
12. `depth_range_max_m`
13. `ir_intrinsics`
14. 设备序列号和产品线


### 6.3 `state/state.csv`

第一版状态流字段包括：

1. `timestamp_ns`
2. `sync_timestamp_ns`
3. `relative_time_s`
4. `speed_mps`
5. `wheel_rpm`
6. `steering_angle_actual_deg`
7. `steering_rate_deg_s`
8. `roll_deg`
9. `roll_rate_deg_s`
10. `pitch_deg`
11. `yaw_deg`
12. `gyro_x`
13. `gyro_y`
14. `gyro_z`
15. `acc_x`
16. `acc_y`
17. `acc_z`
18. `ambient_temperature`
19. `accelerator_cmd`
20. `brake_cmd`
21. `control_mode`
22. `human_or_algo`
23. `imu_device_timestamp`
24. `imu_host_timestamp_ns`
25. `steer_timestamp_ns`
26. `wheel_timestamp_ns`


### 6.4 `frames/frame_index.csv`

每一帧会记录：

1. `frame_id`
2. `timestamp_ns`
3. `relative_time_s`
4. `rgb_path`
5. `depth_path`
6. `depth_preview_path`
7. `ir_path`
8. `rgb_frame_number`
9. `depth_frame_number`
10. `ir_frame_number`
11. `rgb_sensor_timestamp_ms`
12. `depth_sensor_timestamp_ms`
13. `ir_sensor_timestamp_ms`
14. `rgb_timestamp_domain`
15. `depth_timestamp_domain`
16. `ir_timestamp_domain`
17. `depth_native_path`
18. `depth_native_frame_number`
19. `depth_native_sensor_timestamp_ms`
20. `depth_native_timestamp_domain`


### 6.5 `frames/synced_frame_state.csv`

这是最重要的同步表。

每一行表示：

1. 以一帧图像为锚点
2. 关联最近的 IMU、车把、轮速状态
3. 同时记录这些状态距离该帧的时间差

关键字段包括：

1. `frame_id`
2. `timestamp_ns`
3. `sync_timestamp_ns`
4. `steer_sync_timestamp_ns`
5. `steer_age_us`
6. `wheel_sync_timestamp_ns`
7. `wheel_age_us`
8. `imu_sync_timestamp_ns`
9. `imu_age_us`

后续做严格对齐时，优先用这个表。


### 6.6 `frames/depth/` 与 `frames/depth_native/`

这两个目录语义不同：

1. `frames/depth/`
   保存对齐到 RGB 坐标系后的深度图。
   这份数据适合直接与 `frames/rgb/` 做逐像素对应。
2. `frames/depth_native/`
   保存深度相机原始坐标系下的原生深度图。
   这份数据用于保留最原始的深度观测。


## 8. 与 `feature.md` 的对应关系

第一版已覆盖或部分覆盖：

1. `urban_village_id`
2. `route_id`
3. `sequence_id`
4. `frame_id`
5. `timestamp_ns`
6. `rgb_raw`
7. `rgb_source_format`
8. `rgb_exposure`
9. `rgb_gain`
10. `rgb_white_balance`
11. `rgb_width`
12. `rgb_height`
13. `rgb_intrinsics`
14. `rgb_distortion`
15. `depth_raw`
16. `depth_unit`
17. `depth_preview_colormap`
18. `depth_intrinsics`
19. `rgb_to_depth_extrinsics`
20. `depth_range_min_m`
21. `depth_range_max_m`
22. `ir`
23. `ambient_temperature`
24. `speed_mps`
25. `wheel_rpm`
26. `steering_angle_actual_deg`
27. `steering_rate_deg_s`
28. `roll_deg`
29. `roll_rate_deg_s`
30. `pitch_deg`
31. `yaw_deg`
32. `gyro_x/y/z`
33. `acc_x/y/z`

第一版已经提供离线 `rosbag2` 导出脚本，但还没有做自动标注部分。


## 9. 当前限制

### 9.1 保存格式

`feature.md` 里写的是 `rodbag`。当前第一版已经支持“先采集成原始目录，再离线导出为 `rosbag2`”。

这一节只针对当前非 ROS 的目录化采集版本。
如果你们正式部署走 Jetson + ROS2，请优先按：

[README_ros2_collect.md](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/README_ros2_collect.md)

里的在线录包流程执行。

当前不把 `rosbag2` 作为在线主写入格式，原因是：

1. 实时采集时先保证稳定写盘和调试可见性。
2. 目录化格式更容易检查丢帧、时间戳和字段完整性。
3. 采集完成后再导出成 `rosbag2`，更适合当前笔记本开发、Jetson 实机部署的工作流。


### 9.2 转向电机低干预模式

当前实现是工程上的第一版，不是最终硬件定型方案。

上车前必须做：

1. 悬空测试
2. 手动转把测试
3. 低速推行测试

确认：

1. 电机不会强制回把
2. 角度反馈连续稳定
3. 断开采集后硬件能正常回到旧流程


### 8.3 轮速读取频率

当前轮毂底层协议代码仍沿用原项目实现，只是在共享状态里增加了 `wheel_rpm` 和时间戳。

如果后续发现轮速采样率仍不足以满足正式数据集要求，需要继续改轮毂寄存器读取频率和缓存机制。

### 8.4 同步边界

当前版本已经做到“统一主机单调时钟同步”，但还没有做到：

1. 设备间外部触发同步
2. 统一硬件时钟同步
3. 亚毫秒级物理硬同步

如果后续数据集训练或评测对这一点有硬约束，硬件链路还要继续改。

### 8.5 rosbag2 不是在线主写入格式

当前推荐流程是：

1. 在线采集先写目录化原始序列。
2. 采集完成后再导出为 `rosbag2`。

原因：

1. 这样更容易在开发阶段排查丢帧、错位和时间戳问题。
2. 当前你的笔记本没有 ROS2 环境。
3. 之后部署到 Jetson Orin NX 时，可以直接在目标环境完成导出，甚至再进一步改成在线 bag 写入。


## 10. 建议的实机验证顺序

1. 只启动 IMU + 电机被动观测，不上车，检查 `state.csv` 是否持续增长。
2. 再启动 RealSense，检查 `rgb/depth/ir` 是否正常保存，`frame_index.csv` 和 `synced_frame_state.csv` 是否同步增长。
   重点确认 `frames/depth/` 与 `frames/rgb/` 是对齐关系，而 `frames/depth_native/` 保留原生深度。
3. 如果程序启动后立刻打印“采集链路自检失败”，不要继续采。先按提示检查串口映射、供电和 `unitree_actuator_sdk`。
4. 手动转把，确认 `steering_angle_actual_deg` 与 `steering_rate_deg_s` 有变化，同时 `steer_age_us` 保持在合理范围。
5. 推车前进，确认 `speed_mps` 与 `wheel_rpm` 有变化，同时 `wheel_age_us` 不异常飙升。
6. 如果 IMU 正常、转向和轮毂仍全 0，优先检查：
   `config/collect_human.yaml` 里的 `devices.wheel` / `devices.motor` 是否仍留空并依赖 `/dev/ttyUSB*` 顺序。
7. 摇动 IMU，确认 `roll_deg`、`gyro_x/y/z` 更新，且 `imu_age_us` 保持稳定。
8. 最后再做人骑短时采集。


## 11. 下一阶段建议

第一版稳定后，下一阶段建议做：

1. 更稳的串口设备识别，不再依赖 `/dev/ttyUSB*` 顺序。
2. 轮速和车把状态采样频率校准。
3. 增加事件标记机制，例如开始、结束、异常、人工备注。
4. 如果 Jetson 上 ROS2 环境稳定，再考虑改成在线 rosbag2 录制。
5. 增加采集完成后的完整性检查脚本。


## 12. rosbag2 导出

新增脚本：

[`export_to_rosbag2.py`](C:/Users/zirui/Desktop/2026大创/非结构化道路/CUVscapes/bicycle_deploy/export_to_rosbag2.py)

用途：

1. 把一个目录化采集序列导出为 `rosbag2`
2. 使用系统时间戳 `timestamp_ns` 作为 ROS 消息时间戳
3. 输出标准图像 topic 和一个外部 IMU topic
4. 同时把整车状态作为 JSON 字符串 topic 一起放进 bag

### 12.1 使用方式

在已安装 ROS2 和 `rosbag2_py` 的环境中执行：

```bash
python bicycle_deploy/export_to_rosbag2.py <sequence_dir> --storage-id mcap
```

例如：

```bash
python bicycle_deploy/export_to_rosbag2.py bicycle_deploy/dataset_sequences/sequence_20260330_220000 --storage-id mcap
```

### 12.2 当前导出的 topic

1. `/camera/color/image_raw`
2. `/camera/color/camera_info`
3. `/camera/aligned_depth_to_color/image_raw`
4. `/camera/aligned_depth_to_color/camera_info`
5. `/camera/depth/image_native`
6. `/camera/infra1/image_rect_raw`
7. `/vehicle/imu/external`
8. `/vehicle/state_json`
9. `/metadata/session_json`
10. `/metadata/camera_json`

### 12.3 当前导出限制

1. 需要 ROS2 运行环境，当前你的笔记本没有。
2. 当前整车状态 topic 用的是 JSON 字符串，而不是自定义 ROS 消息。
3. D435i 内置 IMU 还没有加入当前采集链路。
