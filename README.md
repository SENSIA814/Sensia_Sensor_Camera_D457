<p align="center">
  <img src="assets/readme/hero.svg" width="100%" alt="D457 Sensor Studio：D457 经 USB 3 接入 S600，板端 RGB 默认 640×480、60 FPS，PC 通过 SSH 远程调试">
</p>

# D457 · Sensor Studio

**把 D457 接到 S600，在 PC 上查看 RGB、深度、双红外、彩色点云和 IMU；让板端 Python 与 ROS 2 算法共享同一套采集数据。**

S600 使用官方 RealSense SDK 和 ROS 2 驱动独立采集，PC 提供原生 PyQt5 暗色工作台。相机服务默认配置 RGB **640×480 / 60 FPS**，关闭 PC 界面后仍继续运行。

[快速开始](#快速开始) · [首帧教程](#首帧教程) · [操作与排错](#操作与排错) · [接口参考](#接口参考) · [设计说明](#设计说明) · [验证记录](#验证记录)

<p align="center">
  <img src="assets/readme/workstation-imu.png" width="100%" alt="真实 D457 暗色工作台的 IMU 页面：三轴角速度、三轴加速度、各流订阅频率及默认标定提示；现场地址和设备标识已隐藏">
</p>

*实机界面，现场地址与设备标识已隐藏。截图选用 IMU 页以避免公开现场人物画面。频率卡片显示板端订阅计数，会随负载和调度抖动；截图中的预览设置为 2 FPS。*

## 能做什么

| 能力 | 已实现的行为 |
| --- | --- |
| 图像与距离 | RGB、16 位深度、左右红外、对齐到 RGB 的深度；悬停读取距离 |
| 彩色点云 | XYZ / RGB，旋转、平移、缩放、复位及 PLY 快照 |
| 运动传感器 | 三轴角速度、加速度、插值合并 IMU 和消息时间戳 |
| 设备信息 | 内外参、支持的档位、元数据、可用温度、TF 和诊断 |
| 参数调试 | 读取可用参数和范围，修改可写参数，可保存为板端启动配置 |
| 板端集成 | Python 共享订阅接口、ROS 2 Topic、systemd 开机自启动 |

**采集频率与预览频率分开设置。** 默认板端 RGB 为 60 FPS，深度、双红外和彩色点云约 30 FPS；PC 图像预览默认 10 FPS，点云预览上限约 5 FPS、最多 18,000 点。完整数据由 S600 的 ROS Topic 提供。

> 本次实测相机未读到有效 IMU 标定，驱动使用默认 IMU 内外参。角速度和加速度能正常输出，精密应用前仍需标定。项目没有将合并 IMU 当作融合姿态或定位结果。

## 快速开始

适用场景是 **Linux PC + S600 + USB 模式 D457**。已验证 PC 为 Ubuntu 22.04 / Python 3.10，S600 为 RDK OS 5.1 / Ubuntu 24.04 ARM64 / Python 3.12 / ROS 2 Jazzy。Windows、GMSL 接入和其他板卡尚未验证。

在 PC 下载工程并安装桌面依赖：

```bash
git clone https://github.com/SENSIA814/Sensia_Sensor_Camera_D457.git
cd Sensia_Sensor_Camera_D457
sudo apt-get update
sudo apt-get install python3-numpy python3-pyqt5 python3-opencv python3-venv openssh-client
```

如果 S600 已完成下面的[首帧教程](#首帧教程)，建立 SSH 连接后即可启动：

```bash
# 示例地址，替换为自己的 S600 地址和用户名。
export D457_HOST=192.168.10.20
export D457_USER=sunrise
export D457_SSH_CONTROL="/tmp/d457-s600-$UID"

# 首次连接在终端核对主机指纹并完成认证。
ssh -M -S "$D457_SSH_CONTROL" -o ControlPersist=4h \
  -fN "$D457_USER@$D457_HOST"

bash 启动D457相机工作台.sh
```

使用已配置的 SSH 密钥时，也可直接运行 `python3 -m d457_camera.app --host 192.168.10.20 --user sunrise --connect`。程序使用 OpenSSH，不保存密码；PC 不需要安装 ROS 2。

## 首帧教程

本节从一台**已有 ROS 2 Jazzy、已配置 ROS 软件源**的 S600 开始，目标是在 PC 看到实时数据。

### 1. 接入相机

使用支持 USB 3 的线，将 D457 接到 S600 的 USB-A 接口，在 S600 执行：

```bash
lsusb -t
```

相机所在行应为 `5000M`，而不是 `480M`。本项目验证的 D457 在 USB 模式下报告为 D455，USB 产品 ID 为 `8086:0b5c`；配置中的 `device_type: D455` 用于匹配这种识别结果。

### 2. 从 PC 部署源码

在已建立上述 SSH 会话的 PC 项目目录执行：

```bash
python3 -m tools.deploy_d457
ssh "$D457_USER@$D457_HOST"
```

部署目标固定为 S600 当前用户的 `~/d457_driver`，包含 `d457_camera/` 和 `tools/`。后续再次部署会保留已有 `camera.yaml`；只有显式加上 `--replace-config` 才会覆盖启动参数。

### 3. 安装板端依赖和 Python SDK

以下命令在 **S600** 执行：

```bash
sudo apt-get update
sudo apt-get install --no-install-recommends \
  ros-jazzy-librealsense2 ros-jazzy-realsense2-camera \
  ros-jazzy-realsense2-camera-msgs ros-jazzy-realsense2-description \
  ros-jazzy-cv-bridge ros-jazzy-image-transport \
  ros-jazzy-nav-msgs ros-jazzy-std-srvs \
  python3-numpy python3-opencv python3-yaml

cd ~/d457_driver
bash tools/build_python_sdk.sh
```

验证组合为 **librealsense 2.59.1 + realsense2_camera 4.59.1**。构建脚本会检查已安装 SDK 的版本、校验源码压缩包，并编译对应的 Python 扩展；若软件源提供的 SDK 已变更，脚本会停止，需先选定一致的 SDK / ROS 驱动版本。

脚本需要访问 GitHub 下载源码和构建依赖，编译并非即时完成。产物留在 `sdk/python/`、`build-sdk/`、`vendor/`，这些目录不提交到仓库。运行时由 `env.sh` 优先加载 ROS 软件包提供的原生 V4L2/HID 库。

### 4. 设置相机并启动服务

检查 [camera.yaml](d457_camera/camera.yaml)。单台 D455/D457 可保留 `serial_no: ''`；连接多台时，填写目标设备序列号的字符串。默认档位如下：

```yaml
rgb_camera.color_profile: '640,480,60'
depth_module.depth_profile: '640,480,30'
depth_module.infra_profile: '640,480,30'
gyro_fps: 200
accel_fps: 100
```

以 S600 普通相机用户执行，**不要给整条 Python 命令加 sudo**：

```bash
cd ~/d457_driver
python3 -m tools.install_board_service
sudo systemctl status d457-camera --no-pager
sudo journalctl -u d457-camera -n 50 --no-pager
```

安装器会按需调用 sudo，加载系统自带的三个 HID 传感器模块，保存模块启动配置，并安装、启用和启动 `d457-camera.service`。服务检查 USB 3 链路后再启动 ROS 相机节点；日志中出现 `RealSense Node Is Up!` 表示节点已启动。服务运行用户和路径由安装器生成。

### 5. 在 PC 验证首帧

回到 PC 项目目录，保持 SSH 环境变量有效：

```bash
bash 启动D457相机工作台.sh
```

在「画面总览」确认 RGB、深度和双红外为 `LIVE`，再查看「3D 彩色点云」与「IMU 传感器」。需要生成机器可读的验收报告时运行：

```bash
OPENBLAS_NUM_THREADS=1 python3 -m d457_camera.verify --duration 30
```

报告默认保存到 `diagnostics/d457/remote_validation.json`，包含实际计数、频率、消息信息和错误原因。它用于判断数据是否可用，不代替长时间稳定性测试或标定验证。

## 操作与排错

### 管理采集、更新源码

在 S600 管理服务：

```bash
sudo systemctl start d457-camera
sudo systemctl restart d457-camera
sudo systemctl stop d457-camera
sudo journalctl -u d457-camera -f
```

PC 界面也提供启动、重启、停止按钮，要求登录用户具有相应的 `sudo -n systemctl` 权限。如果 SSH 用户没有免交互 sudo 权限，预览仍可使用；在 S600 终端管理服务即可。

在 PC 更新板端源码：

```bash
python3 -m tools.deploy_d457 --host 192.168.10.20 --user sunrise
```

更新后重连预览以加载新的桥接代码；更新采集启动逻辑或配置后重启服务。部署脚本保留已有启动配置，也不删除 SDK 和运行数据。

### 调参和保存

在「参数调试」搜索参数，编辑值、选中所在行并应用。布尔值使用 `true` / `false`，分辨率档位使用字符串，例如 `"640,480,60"`。勾选「保存为启动参数」会把成功应用的值写回板端 `camera.yaml`；修改流档位后重启采集。

本套 ARM64 SDK 的点云滤波器名为 `Pointcloud (NEON)`，对应 **`pointcloud__neon_.enable`**、`pointcloud__neon_.stream_filter` 等参数。常见示例中的 `pointcloud.enable` 在此验证组合中不会启用点云。换 SDK 后应先查询实际参数名。

「保存当前快照 / PLY」输出到 PC 项目的 `diagnostics/d457/snapshots/`：RGB / 红外 PNG、保留原始位深的深度 PNG、抽样彩色 PLY、状态与设备信息 JSON。快照是最近收到的各路预览，不保证所有文件来自同一时刻；JPEG 预览另存 PNG 不会恢复被压缩的信息，PLY 也不是完整 ROS 点云。

### 常见问题

| 现象 | 检查与处理 |
| --- | --- |
| 等待 USB 3，RGB 无法启动 | 用 `lsusb -t` 检查实际链路；`480M` 时更换 USB 3 线或接口，不能只凭接口颜色判断 |
| SSH 认证失败或会话到期 | 在 PC 终端重新建立 SSH 会话；确认地址、用户和 `D457_SSH_CONTROL`，不要将密码写入代码 |
| 有图像但没有 IMU | 在 S600 检查并加载 `hid-sensor-accel-3d`、`hid-sensor-gyro-3d`、`hid-sensor-custom`，再重启相机服务 |
| 没有点云 Topic | 查询 `ros2 param list /camera/d457`，确认实际点云滤波器参数名及 enable 值 |
| Topic 存在但内部节点收不到 | 先 source `env.sh`，确认 `ROS_DOMAIN_ID=99`、本机发现范围和订阅 QoS |
| 帧率低于设置值 | 对比工作台订阅计数与 `/diagnostics` 中的驱动频率，检查 USB 链路、负载和曝光；预览 FPS 不等于采集 FPS |
| 出现 `IMU Calibration is not available` | 当前读到的是默认 IMU 标定；保留提示，精密使用前完成标定 |
| 内核出现 IOMMU / xHCI 错误并掉线 | 停止采集，检查 S600 内核日志并换到另一组 USB 控制器；不要对连接其他设备的控制器执行未经核对的重置 |

启动前读取 SDK 能力时，先停止相机服务，避免与正在采集的进程争用设备：

```bash
sudo systemctl stop d457-camera
source ~/d457_driver/d457_camera/env.sh
python3 -m d457_camera.probe --output ~/d457_driver/device_inventory.json
# 多台相机时追加 --serial YOUR_CAMERA_SERIAL
sudo systemctl start d457-camera
```

## 接口参考

### ROS 2 Topic

节点和话题前缀固定为 `/camera/d457`。S600 内部调用先设置环境：

```bash
source ~/d457_driver/d457_camera/env.sh
ros2 topic list
ros2 topic hz /camera/d457/color/image_raw
ros2 param list /camera/d457
```

下表中的路径均相对于 `/camera/d457/`：

| 相对路径 | 消息类型 | 默认数据与单位 |
| --- | --- | --- |
| `color/image_raw` | `sensor_msgs/msg/Image` | 640×480，`rgb8`，60 FPS |
| `depth/image_rect_raw` | `sensor_msgs/msg/Image` | 640×480，`16UC1`，毫米，30 FPS |
| `infra1/image_rect_raw`、`infra2/image_rect_raw` | `sensor_msgs/msg/Image` | `mono8`，30 FPS |
| `aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image` | 对齐到 RGB 的 16 位深度，毫米 |
| `depth/color/points` | `sensor_msgs/msg/PointCloud2` | XYZ 为米，打包 RGB，约 30 FPS |
| `gyro/sample` | `sensor_msgs/msg/Imu` | 角速度 rad/s，配置 200 Hz |
| `accel/sample` | `sensor_msgs/msg/Imu` | 加速度 m/s²，配置 100 Hz |
| `imu` | `sensor_msgs/msg/Imu` | 插值合并角速度与加速度，未融合姿态 |
| 各图像流的 `camera_info` | `sensor_msgs/msg/CameraInfo` | 内参、畸变、投影矩阵 |
| 各流的 `metadata` | `realsense2_camera_msgs/msg/Metadata` | 设备实际提供的帧元数据 |
| `gyro/imu_info`、`accel/imu_info` | `realsense2_camera_msgs/msg/IMUInfo` | IMU 内参和噪声信息，可为默认值 |
| `extrinsics/*` | `realsense2_camera_msgs/msg/Extrinsics` | 各流之间的外参 |

全局 `/tf_static` 提供静态坐标变换，`/diagnostics` 提供诊断与可用温度，`/rosout` 提供 ROS 日志。完整 SDK 日志查看 systemd journal。光学坐标为 **X 向右、Y 向下、Z 向前**；深度值 `0` 表示无有效深度。

本项目数据订阅使用 **Best Effort**；外参、IMU 标定和静态 TF 使用 **Reliable + Transient Local** 接收保留消息。具体发布端 QoS 可用 `ros2 topic info -v TOPIC` 查询。

### Python 共享订阅

已有相机服务运行时，通过 ROS 订阅共享数据，不再打开第二个 USB 采集管线。先 source 板端 `env.sh`，再运行：

```python
import rclpy
from d457_camera.client import D457Client

rclpy.init()
camera = D457Client()
try:
    while rclpy.ok():
        latest = camera.poll(0.1)
        if "color/image_raw" in latest:
            rgb = camera.image()  # uint8，H×W×3，RGB 顺序
        if "depth/image_rect_raw" in latest:
            depth_mm = camera.image("depth/image_rect_raw")  # uint16
        if "depth/color/points" in latest:
            xyz_rgb = camera.points()  # N×6：XYZ 米、RGB 0–255
        if "gyro/sample" in latest:
            angular_velocity = latest["gyro/sample"].angular_velocity
finally:
    camera.destroy_node()
    rclpy.shutdown()
```

`poll()` 处理回调并返回各路最新 ROS 消息；未更新的流仍保留上次消息，使用时应检查消息时间戳。`image()` 返回数组副本；`points(max_points=400000)` 最多返回指定数量的有效点。原始消息保留在 `latest` 中。快速查看接收计数可运行 `python3 -m d457_camera.client`。

需要直接使用官方 SDK 时，停止相机服务，在同一环境 `import pyrealsense2 as rs`，独占 SDK 程序结束后再启动服务。

### 命令与配置

| 入口 | 用途 |
| --- | --- |
| `python3 -m d457_camera.app --host HOST --user USER --connect` | PC 图形工作台 |
| `python3 -m d457_camera.verify --host HOST --duration 30` | PC 实机验收，`--output` 指定报告路径 |
| `python3 -m tools.deploy_d457 --host HOST --user USER` | PC 部署源码，默认保留板端配置 |
| `bash tools/build_python_sdk.sh` | S600 构建匹配版本的 Python SDK |
| `python3 -m tools.install_board_service` | S600 安装并启动采集服务；`--dry-run` 只输出服务定义 |
| `python3 -m d457_camera.probe --serial SERIAL --output FILE` | S600 读取指定设备能力，建议先停止采集 |

`D457_HOST`、`D457_USER` 设置 PC 默认连接目标，默认分别为 `s600.local`、`sunrise`。`D457_SSH_CONTROL` 可指向已有 OpenSSH 控制套接字；未设置时使用普通 SSH。示例主机名不是自动发现功能。`D457_BUILD_JOBS` 控制 SDK 构建并行数，默认 `4`。

`env.sh` 设置 SDK 库路径、Python 模块路径、默认 `ROS_DOMAIN_ID=99` 和本机 ROS 发现范围。工作台的 Topic 路径与域号显示针对默认部署；更改命名空间时需同步调整桥接和客户端。

## 设计说明

<p align="center">
  <img src="assets/readme/data-flow.svg" width="100%" alt="D457 由 S600 官方 RealSense 节点独占采集；板端算法直接订阅 ROS，SSH 桥接向 PC 提供限频预览。PC 断开后采集继续运行">
</p>

一个相机节点持有 USB 设备，Python 和远程桥接都是 ROS 订阅者。桥接使用有界队列保存最近的预览，网络拥塞时丢弃旧预览；RGB / 红外以 JPEG 传输，深度以无损 PNG 传输，点云抽样后传输 XYZ / RGB。图像和点云使用二进制分帧及长度上限，接收端检查压缩数据大小。

S600 运行时使用官方 V4L2/HID 后端。SDK 构建脚本保留了已验证的 Python 扩展构建方式，但仅安装 Python 扩展；运行库由 `env.sh` 固定优先选择 ROS SDK，避免误加载构建目录中的 RSUSB 库。发布工程不替换 S600 内核，也不刷写相机固件。

工程不提供 GPS、磁力计、绝对位置、SLAM 或机器人安装外参。单帧点云不是累积地图；RGB 60 FPS 也不意味着所有分辨率都能达到 60 FPS。深度质量取决于场景、距离、光照及表面材质。

### 源码地图

```text
d457_camera/
  app.py              PC 原生 Qt 界面
  transport.py        OpenSSH 连接与传输
  bridge.py           S600 ROS 订阅、预览编码与参数调试
  wire.py             二进制协议、图像与 PointCloud2 布局处理
  client.py           板端 Python 共享订阅接口
  probe.py / ready.py SDK 能力读取与 USB 3 启动检查
  camera.yaml         相机启动参数
  env.sh              板端运行环境
  run_camera.sh       官方 ROS 相机节点启动入口
tools/                源码部署、SDK 构建和服务安装
tests/                不依赖相机的协议与数据布局测试
assets/readme/        静态 SVG 与脱敏实机截图
docs/validation/      不含设备标识的验收摘要
```

## 验证记录

**2026-11-27，D457 USB 模式 + S600**：USB 链路 5 Gb/s，SDK 2.59.1、ROS 驱动 4.59.1、相机固件 5.17.3.10。重启相机服务后进行了 30 秒 SSH 全数据流验收。

| 项目 | 结果 |
| --- | --- |
| RGB | 最后两秒订阅窗口约 60 FPS；驱动十秒诊断窗口约 59.8 FPS |
| 深度 / 双红外 / 彩色点云 | 约 30 FPS |
| 陀螺仪 | 订阅约 197 Hz；驱动诊断约 200 Hz |
| 加速度计 | 约 102 Hz |
| 数据与参数 | 五路图像、彩色点云、原始 / 合并 IMU、182 个参数可读取 |
| 板端 Python | 共享订阅、RGB 数组、16 位深度与点云读取通过 |
| PC 工作台 | 点云旋转、IMU 曲线、参数保存、ROS 日志与快照导出通过 |
| 公开版连接配置 | 地址通用化后的 15 秒实机传输复测通过 |

订阅计数受调度、负载和多订阅者影响，与驱动诊断窗口可能不同。这些是指定设备与配置的短时验收，未验证长期耐久运行。已验证相机服务重启和自启动配置，未为测试重启整台 S600；公开安装脚本整理自已执行的步骤，尚未另做全新系统从零重装测试。[结构化验收摘要](docs/validation/acceptance-summary.json)

无相机环境可运行协议测试：

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-dev.txt
python -m pytest -q tests
```

当前 **5 项测试通过**，覆盖任意分包边界、截断和尺寸限制、压缩数据边界、大小端深度、点云字段偏移、行填充、无效点及颜色解码。仅需运行 PC 工作台时，也可在虚拟环境安装 `d457_camera/requirements-pc.txt`。

## 来源与维护

相机采集依赖 [RealSense SDK](https://github.com/realsenseai/librealsense/tree/v2.59.1) 和 [官方 ROS 2 驱动](https://github.com/realsenseai/realsense-ros/tree/4.59.1)，本仓库提供部署、共享订阅、远程调试和验证代码。

仓库尚未指定项目代码许可证，第三方依赖按各自许可证提供。发布文件不含现场完整日志、设备序列号、个人路径、SDK 二进制或 SSH 凭据。反馈问题时可提供软件版本、USB 链路速度与脱敏错误信息；运行快照和完整验收报告默认留在被 Git 忽略的 `diagnostics/` 目录。
