# DM-IMU-L1 ROS2 Driver

达妙科技 DM-IMU-L1 六轴 IMU 模块的纯 Python ROS2 驱动，适配 **Point-LIO** / FAST-LIO 等 LiDAR-惯性里程计框架。

## 硬件信息

| 项目 | 参数 |
| ---- | ---- |
| 型号 | DM-IMU-L1 |
| USB VID/PID | `0x6877:0x4D55` |
| 设备节点 | `/dev/ttyACM0` |
| 传感器 | 3轴加速度 + 3轴角速度 (6轴) |
| 姿态输出 | 欧拉角 + 四元数 |
| 通信接口 | USB 虚拟串口 (CDC ACM) |
| 数据协议 | 主动上报，变长帧 |
| 数据率 | 最高约 500Hz（可配置反馈间隔） |
| 详细说明 | 见 `达妙科技DM-IMU-L1六轴IMU模块使用说明书V1.2.pdf` |

## 文件结构

```
dm_imu_source/
├── dm_imu/
│   ├── __init__.py       # 模块导出
│   ├── dm_imu.py         # 核心驱动（帧解析 + 指令构造 + 串口通信）
│   └── dm_imu_ros.py     # ROS2 节点（sensor_msgs/Imu）
├── configure_imu.py      # 配置工具（校准/角度置零/频率设置）
├── launch/
│   └── dm_imu.launch.py  # ROS2 Launch 文件
├── setup.py              # ament_python 构建
├── package.xml           # ROS2 包描述
└── README.md
```

## 快速开始

### 1. 安装依赖

```bash
pip install pyserial
```

### 2. 编译

```bash
# 将包放入你的 ROS2 工作空间
cd ~/ros2_ws/src
ln -s /path/to/dm_imu_source dm_imu
cd ~/ros2_ws
colcon build --packages-select dm_imu
source install/setup.bash
```

### 3. 首次使用 — 配置 IMU

接入设备后先完成校准和初始化（只需做一次）：

```bash
# 1. 陀螺静态校准（保持 IMU 静止）
python3 configure_imu.py --cal-gyro

# 2. 配置数据输出和频率
python3 configure_imu.py          # 全输出, 100Hz (默认)
```

> 修改反馈间隔（频率）需编辑 `configure_imu.py` 中 `configure()` 的 `interval_ms` 参数，或直接调用 SDK 函数。

### 4. 直接读取（无需 ROS）

```bash
python3 dm_imu/dm_imu.py
```

输出实时加速度、角速度、姿态角、四元数。

### 5. ROS2 节点

```bash
# 使用 launch 文件（推荐）
ros2 launch dm_imu dm_imu.launch.py

# 直接运行
ros2 run dm_imu dm_imu_node

# 自定义参数
ros2 run dm_imu dm_imu_node --ros-args \
  -p port:=/dev/ttyACM0 \
  -p imu_topic:=/livox/imu \
  -p frame_id:=body \
  -p hz:=0
```

| 参数 | 默认值 | 说明 |
| ---- | ------ | ---- |
| `port` | `""` | 串口路径（留空自动检测 VID） |
| `imu_topic` | `/livox/imu` | IMU 数据发布话题 |
| `frame_id` | `body` | IMU 坐标系名 |
| `hz` | `0` | 发布频率（0=原始数据率，约500Hz） |

## Point-LIO 对接

节点以 `/livox/imu` 话题发布 `sensor_msgs/Imu`，可直接作为 Point-LIO 的 IMU 输入。

Point-LIO 配置文件 `config/avia.yaml` 中的关键设置：

```yaml
common:
  imu_topic: "/livox/imu"
  imu_frame_id: "body"

preprocess:
  imu_frequence: 500    # 与 IMU 数据率匹配（默认500Hz）
```

### 完整启动流程

```bash
# 终端1: DM-IMU
ros2 launch dm_imu dm_imu.launch.py

# 终端2: Livox LiDAR + Point-LIO + RViz
ros2 launch point_lio mapping_avia.launch.py rviz:=true
```

## 配置工具

```bash
python3 configure_imu.py              # 自动检测设备，全输出开启, 100Hz
python3 configure_imu.py --zero       # 角度置零
python3 configure_imu.py --cal-gyro   # 陀螺静态校准（保持静止）
python3 configure_imu.py --cal-accel  # 加计六面校准
python3 configure_imu.py --reset      # 恢复出厂设置
```

## 数据协议

### 帧格式

```
55 AA ID TYPE DATA[float LE] CRC16 0A
```

| TYPE | 数据内容 | 字节数 | 帧长 |
| ---- | -------- | ------ | ---- |
| 0x01 | 加速度 X/Y/Z (m/s²) | 12 (3×float) | 19 |
| 0x02 | 角速度 X/Y/Z (rad/s) | 12 (3×float) | 19 |
| 0x03 | 姿态角 Roll/Pitch/Yaw (deg) | 12 (3×float) | 19 |
| 0x04 | 四元数 W/X/Y/Z | 16 (4×float) | 23 |

四种数据同时输出时总帧长 80 字节。

### 快捷指令

指令格式: `AA [指令码] [参数] 0D`

| 指令 | 作用 |
| ---- | ---- |
| `AA 00 00 0D` | 重启 IMU |
| `AA 06 01 0D` | 进入设置模式 |
| `AA 06 00 0D` | 返回正常模式 |
| `AA 03 01 0D` | 保存参数 |
| `AA 01 14 0D` | 开启加速度输出 |
| `AA 01 15 0D` | 开启角速度输出 |
| `AA 01 16 0D` | 开启欧拉角输出 |
| `AA 01 17 0D` | 开启四元数输出 |
| `AA 01 04~07 0D` | 对应关闭各数据输出 |
| `AA 02 XX XX 0D` | 设置反馈间隔 (2字节 LE, ms) |
| `AA 0C 01 0D` | 角度置零 |
| `AA 03 02 0D` | 启动陀螺静态校准 |
| `AA 03 03 0D` | 启动加计六面校准 |
| `AA 0B 01 0D` | 恢复出厂设置 |

指令需在**设置模式**下发送，修改后务必**保存参数**防止掉电丢失。

## SDK 使用示例

```python
from dm_imu import DMIMU, find_imu_port

# 自动检测设备
port = find_imu_port()

with DMIMU(port) as imu:
    imu.send_cmd(build_cmd(bytes([0x06, 0x01])))  # 进入设置模式
    imu.send_cmd(cmd_enable_output(accel=True, gyro=True, euler=True, quat=True)[0])
    imu.send_cmd(cmd_save_params())
    imu.send_cmd(cmd_normal_mode())

    # 读取数据
    while True:
        imu.read_data()
        d = imu.latest
        print(f"gyro: {d.gyro}, accel: {d.accel}")
```

## 注意事项

1. **坐标系**: IMU 水平放置时 Z 轴向上 (重力 +9.8 m/s²)，与 ROS 标准一致 (X前 Y左 Z上)
2. **配置持久化**: 修改参数后执行 `cmd_save_params()`，否则掉电恢复旧值
3. **设备重枚举**: 重启/恢复出厂设置后设备会断开重连，VID 自动检测可处理设备名变化
4. **CRC**: 手册 CRC16 与实际不匹配，驱动以帧头帧尾 + 数据合理性校验替代（USB CDC 传输可靠）
5. **校准**: 首次使用或长途运输后建议执行陀螺静态校准
6. **纯 Python**: 无需 C++ 编译环境，只需 `pyserial`
