# Fixed ToF Human Tracker and Servo Follower

这是一个独立、可复现的 ROS 2 项目。固定安装的 **VL53L5CX-SATEL** 提供 8×8 多区域距离；程序学习空房间背景、寻找新出现的人体三维簇、计算人体相对舵机的水平角度，并控制 **FEETECH STS3215 12 V** 舵机转向人体。

本仓库不使用 D455、RGB 相机、DA3、V6、PyTorch 或 GPU，也不包含 RGB-ToF 深度融合代码。

## 1. 已验证环境

- Ubuntu 24.04 LTS（64 位桌面版）
- ROS 2 Jazzy
- Python 3.12
- ST NUCLEO-L476RG + VL53L5CX-SATEL
- QinHeng/沁恒 FE-URT-2 USB 串口控制板
- FEETECH STS3215 12 V，默认 ID 3，1,000,000 baud
- 舵机独立 12 V 电源

## 2. 新电脑第一次安装

安装 ROS 2 Jazzy 后，安装项目需要的系统包：

```bash
sudo apt update
sudo apt install -y git python3-venv python3-colcon-common-extensions \
  ros-jazzy-desktop ros-jazzy-sensor-msgs-py
sudo usermod -aG dialout "$USER"
```

执行 `usermod` 后必须注销并重新登录。

下载项目。`Document_name` 是给新手看的统一示例文件夹名：

```bash
cd ~/Documents
git clone https://github.com/goddyzac24-cyber/tof-human-servo-tracker.git Document_name
cd Document_name
```

建立 Python 环境并编译 ROS 2：

```bash
chmod +x scripts/*.sh scripts/*.py
./scripts/setup_env.sh
./scripts/build_ros2.sh
```

## 3. 连接设备

1. VL53L5CX-SATEL 通过 I²C 连接 NUCLEO-L476RG。
2. NUCLEO 用可传输数据的 USB Mini-B 线连接电脑。
3. FE-URT-2 用 USB 连接电脑，并通过兼容的三线串行舵机线连接 STS3215。
4. STS3215 使用独立、极性正确的 12 V 电源；不要使用电脑 USB 给舵机供电。

确认两个串口：

```bash
lsusb
ls -l /dev/serial/by-id/
```

通常应看到：

- `STMicroelectronics STM32 STLink ...-if02`：ToF 数据串口；
- `1a86 USB Single Serial ...-if00`：FE-URT-2 舵机串口。

程序会优先自动寻找稳定的 `/dev/serial/by-id/` 路径。不要长期依赖可能变化的 `/dev/ttyACM0` 或 `/dev/ttyUSB0` 编号。

## 4. 安全启动

房间先保持空置约 1.5 秒，让程序学习 15 帧静态背景。第一次只能以 `dry_run` 模式启动：

```bash
cd ~/Documents/Document_name
./scripts/run_tracker.sh
```

`dry_run:=true` 是默认值：画面、人体检测和角度计算会运行，但程序不会打开舵机串口，也不会让舵机转动。

画面验证以下内容后，才允许启用真实运动：

- 人在 ToF 左边时，界面显示左边；人在右边时显示右边；
- 青色人体线位置正确；黄色线是固定的零度方向；
- 地面、椅子和大于 2 m 的点没有持续被识别成人；
- 舵机支架周围至少留出 ±45° 的安全空间。

启用真实舵机：

```bash
./scripts/run_tracker.sh dry_run:=false
```

指定串口或参数的例子：

```bash
./scripts/run_tracker.sh \
  tof_port:=/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_YOUR_ID-if02 \
  servo_port:=/dev/serial/by-id/usb-1a86_USB_Single_Serial_YOUR_ID-if00 \
  dry_run:=false
```

按 `R` 重新学习空房间背景，按 `S` 保存当前画面，按 `Q` 或 `Esc` 退出。

## 5. 舵机中点与单独测试

停止 ROS 2 跟踪程序后才能运行以下命令。先释放舵机，用手把支架摆到永久正前方：

```bash
source .venv312/bin/activate
python scripts/servo_origin.py loosen --port /dev/serial/by-id/usb-1a86_USB_Single_Serial_YOUR_ID-if00
```

摆正后保存当前姿态为位置 2048：

```bash
python scripts/servo_origin.py calibrate --port /dev/serial/by-id/usb-1a86_USB_Single_Serial_YOUR_ID-if00
```

小角度测试：

```bash
python scripts/servo_move.py 10 --port /dev/serial/by-id/usb-1a86_USB_Single_Serial_YOUR_ID-if00
python scripts/servo_move.py -10 --port /dev/serial/by-id/usb-1a86_USB_Single_Serial_YOUR_ID-if00
```

## 6. 重要启动参数

| 参数 | 默认值 | 作用 |
|---|---:|---|
| `dry_run` | `true` | 只计算不驱动真实舵机；首次启动必须保持为 `true` |
| `rotation_deg_ccw` | `270` | 修正当前倒置安装的 ToF 方向 |
| `maximum_depth_m` | `2.0` | 忽略 2 m 以外的点 |
| `person_cluster_distance_m` | `0.30` | 三维点相距不超过 30 cm 时可连接为同一簇 |
| `background_frames` | `15` | 启动时学习空房间背景的帧数 |
| `background_threshold_m` | `0.20` | 新物体需要比背景近至少 20 cm |
| `ignored_bottom_rows` | `1` | 忽略底部一行，减少地面误检 |
| `minimum_detection_frames` | `3` | 连续 3 帧出现后才确认人体 |
| `maximum_yaw_deg` | `45.0` | 相对固定中点最多左右转 45° |
| `servo_speed` | `160` | STS3215 运动速度参数 |
| `left_yaw_scale` | `1.15` | 左侧角度补偿 |
| `right_yaw_scale` | `1.25` | 右侧角度补偿，包含 ToF 与舵机约 1 cm 偏置的实机调整 |

例如只改变聚类距离：

```bash
./scripts/run_tracker.sh person_cluster_distance_m:=0.20
```

## 7. ROS 2 数据流

```text
VL53L5CX-SATEL
      │ I²C
NUCLEO-L476RG (10 Hz firmware)
      │ USB serial / 1,000,000 baud
tof_serial_node ── /tof/frame ──> tof_servo_tracker_node
                                         ├─> tracking topics ──> viewer (2D + 3D)
                                         └─> FE-URT-2 ──> STS3215 yaw servo
```

ROS 2 launch 文件同时启动三个节点：

- `tof_serial_node`：读取和解析 STM32 串口帧；
- `tof_servo_tracker_node`：背景过滤、三维聚类、人体选择、角度计算和舵机控制；
- `tof_servo_tracker_viewer_node`：显示 8×8 追踪图和三维点视图。

## 8. 固件

- 可直接烧录的固件：`firmware/prebuilt/stm32_tof_10hz_4target_20260930.bin`
- STM32CubeIDE 工程：`firmware/stm32_tof_10hz/`
- 输出：8×8、每区最多 4 个目标、约 10 Hz、1,000,000 baud、CRC32 二进制帧。

烧录前请确认目标板确实是 NUCLEO-L476RG。错误选择芯片或擦除范围可能破坏原有固件；新手应优先使用 STM32CubeProgrammer 图形界面，并先备份 MCU Flash。

## 9. 测试

```bash
source .venv312/bin/activate
PYTHONPATH=ros2_ws/src/tof_human_tracker pytest -q ros2_ws/src/tof_human_tracker/test
```

## 10. 第三方代码

`tof_human_tracker/scservo_sdk/` 来自 Feetech SCServoSDK，并保留其 MIT 许可证。STM32 HAL、CMSIS 和 VL53L5CX 驱动保留原始 ST 许可证；这些第三方文件不因本仓库的 MIT 许可证而改变授权条款。

## Safety

真实舵机启动前必须确认电源、极性、舵机 ID、机械中点、旋转方向和周围空间。维护者不对错误接线、错误电压、夹伤、碰撞或设备损坏负责。
