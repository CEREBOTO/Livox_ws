# CAN 底盘 ROS 2 包说明

本文档概述工作空间中 **`src/can_interfaces`** 与 **`src/can_control`** 两个包：前者提供底盘相关的自定义消息类型，后者通过 **SocketCAN** 与实车 CAN 总线交互，并在 ROS 2 图中发布/订阅这些消息。

---

## 包关系

```text
can_interfaces   ← 仅消息定义（ament_cmake + rosidl）
       ↑
can_control      ← C++ 节点 + Launch + 参数 + 可选键盘调试脚本
```

编译顺序上需先成功生成 `can_interfaces`，再编译 `can_control`。

---

## `can_interfaces`

**作用：** 定义底盘控制与反馈所用的 `.msg` 接口，供 `can_control` 及其他节点使用。

**依赖：** `ament_cmake`、`std_msgs`、`rosidl_default_generators`。

**消息列表（`msg/`）：**

| 消息名 | 典型用途 |
|--------|----------|
| `CtrlCmd` | 档位、线速度、角速度等运动控制指令 |
| `SteeringCtrlCmd` | 转向控制指令 |
| `IoCmd` / `MotorCmd` | IO、电机使能等指令 |
| `ChassisInfoFb` | 聚合型底盘反馈（内含下列多种子消息） |
| `CtrlFb` / `SteeringCtrlFb` | 控制相关反馈 |
| `IoFb` / `MotorFb` | IO、电机状态反馈 |
| `LfWheelFb` / `RfWheelFb` / `LrWheelFb` / `RrWheelFb` | 四轮相关反馈 |
| `FrontAngleFb` / `RearAngleFb` | 前后转角反馈 |
| `BmsFb` / `BmsFlagFb` | 电池/BMS 反馈 |
| `DriveMotorCurrentFb` / `SteeringMotorCurrentFb` | 驱动/转向电机电流 |
| `ErrorFb` | 故障/错误反馈 |
| `Ultrasonic` | 超声波测距 |

查看某一消息定义：

```bash
ros2 interface show can_interfaces/msg/ChassisInfoFb
```

---

## `can_control`

**作用：** 在 Linux 上使用 **SocketCAN**（如 `can0`）收发底盘协议帧，将 ROS 话题上的 `can_interfaces` 指令下发到底盘，并把解析后的状态发布为 `ChassisInfoFb` 及简易里程计等。

**主要组件：**

| 路径 | 说明 |
|------|------|
| `src/can_control_node.cpp` | 节点实现 |
| `include/can_control/can_control_node.hpp` | 节点类声明 |
| `launch/can_control.launch.py` | 启动节点并加载参数文件 |
| `params/cfg.yaml` | 默认参数（CAN 接口名、超声波序号映射等） |
| `scripts/ctrl_cmd_key_pub.py` | 终端键盘向 `ctrl_cmd` 发布 `CtrlCmd`（调试用） |
| `USAGE.md` | 更完整的使用说明、故障排查与话题表 |

**依赖（节选）：** `rclcpp`、`can_interfaces`、`geometry_msgs`、`sensor_msgs`、`nav2_msgs`、`tf2_ros`、`tf2_msgs` 等（详见 `package.xml`）。

### 话题概览

**订阅（指令 → 底盘）：**

- `io_cmd` → `can_interfaces/msg/IoCmd`
- `motor_cmd` → `can_interfaces/msg/MotorCmd`
- `ctrl_cmd` → `can_interfaces/msg/CtrlCmd`
- `steering_ctrl_cmd` → `can_interfaces/msg/SteeringCtrlCmd`

**发布（底盘 → ROS）：**

- `chassis_info_fb` → `can_interfaces/msg/ChassisInfoFb`
- `odom` → `nav_msgs/msg/Odometry`

具体字段含义以各 `.msg` 文件为准。

---

## 编译与环境

在**工作空间根目录**（将 `<ws>` 换成你的路径，如 `/home/cereboto/ros2_ws`）：

```bash
cd <ws>
source /opt/ros/<发行版>/setup.bash   # 例如 humble
colcon build --packages-select can_interfaces can_control
source install/setup.bash
```

之后每个新终端运行节点前需执行：

```bash
source <ws>/install/setup.bash
```

---

## 快速启动

1. 按底盘文档配置 SocketCAN（接口名、波特率等），并保证用户对 CAN 设备有访问权限。
2. 按需修改 `can_control/params/cfg.yaml` 中的 `can_name`、`ultrasonic_number` 等。
3. 启动：

```bash
ros2 launch can_control can_control.launch.py
```

可选：指定自定义参数文件：

```bash
ros2 launch can_control can_control.launch.py params_file:=/绝对路径/你的参数.yaml
```

键盘调试（需已运行 `can_control_node`）：

```bash
ros2 run can_control ctrl_cmd_key_pub
```

---

## 更多文档

- 详细参数说明、CAN 初始化示例、常见问题：**[`src/can_control/USAGE.md`](src/can_control/USAGE.md)**

---

## 说明

底盘 CAN ID 与协议与具体车型绑定；若与供应商文档不一致，需在 `can_control` 源码中对照修改。许可证与维护者信息以各包 `package.xml` 为准。
