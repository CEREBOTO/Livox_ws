# can_control 使用说明

本文档说明在 **编译完成** 之后，如何在 ROS 2 环境中启动 `can_control` 节点、修改参数，以及如何配合键盘调试脚本使用。

---

## 1. 前置条件

### 1.1 软件环境

- ROS 2（文档以 **Humble** 为例；若使用其他发行版，请将 `humble` 换成对应名称）。
- 工作空间已编译通过，且已安装本包依赖 **`can_interfaces`**（同一工作空间内通常会一并编译）。

### 1.2 硬件与系统

- 底盘（或 CAN 设备）已通过 **SocketCAN** 接入 Linux，常见接口名为 **`can0`**（也可用 `ip link` / `ip -details link show can0` 确认）。
- 运行节点的用户对 CAN 设备需要有读写权限；常见做法：
  - 将用户加入 `dialout` 组：`sudo usermod -aG dialout $USER`，重新登录后生效；或
  - 使用 `sudo` 启动节点（不推荐长期使用）。

### 1.3 CAN 接口初始化（示例）

若接口未启动，可参考（具体波特率以底盘文档为准，示例为 500 kbps）：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
```

确认：

```bash
ip link show can0
```

---

## 2. 编译与环境加载

在工作空间根目录（下文记为 `<ws>`，例如 `/home/<用户>/ros2_ws`）：

```bash
cd <ws>
source /opt/ros/humble/setup.bash
colcon build --packages-select can_interfaces can_control
source install/setup.bash
```

**每个新终端**在运行节点前都需要执行：

```bash
source <ws>/install/setup.bash
```

若已将 `source .../install/setup.bash` 写入 `~/.bashrc`，新开终端会自动加载（注意与系统 ROS 版本一致）。

---

## 3. 启动方式概览

| 方式 | 适用场景 |
|------|-----------|
| **Launch 文件**（推荐） | 自动加载默认参数文件 `params/cfg.yaml` |
| **直接运行可执行文件** | 调试、自定义参数或不使用默认 yaml |

---

## 4. 使用 Launch 启动（推荐）

安装后，launch 文件位于：

`install/can_control/share/can_control/launch/can_control.launch.py`

源码树中对应：

`src/can_control/launch/can_control.launch.py`

### 4.1 默认参数文件启动

```bash
ros2 launch can_control can_control.launch.py
```

等价于使用包内共享目录下的 `params/cfg.yaml`，并为节点 **`can_control_node`** 加载参数。

### 4.2 指定自定义参数文件

```bash
ros2 launch can_control can_control.launch.py params_file:=/绝对路径/你的参数.yaml
```

参数文件顶层命名空间须与节点名一致，例如：

```yaml
can_control_node:
  ros__parameters:
    can_name: "can0"
    ultrasonic_number: [0, 1, 2, 3, 4, 5, 6, 7]
```

---

## 5. 不使用 Launch，直接运行节点

### 5.1 仅运行节点（依赖默认参数或代码内默认值）

```bash
ros2 run can_control can_control_node
```

此时若未通过 yaml 传入参数，节点仍会从代码内读取默认 CAN 名 **`can0`**；超声波序号数组默认可能为空向量，详见下文参数说明。

### 5.2 运行时加载参数文件

可先启动节点再在另一个终端用 `ros2 param` 设置，或使用 Launch/yaml 一次性加载（推荐 Launch）。

---

## 6. 参数说明（`params/cfg.yaml`）

默认文件路径（源码）：`src/can_control/params/cfg.yaml`。

| 参数名 | 类型 | 含义 |
|--------|------|------|
| **`can_name`** | string | SocketCAN 接口名，默认 **`can0`**。若系统上为 `can1` 等，请修改为对应名称。 |
| **`ultrasonic_number`** | 整数数组 | 超声波数据在底盘反馈中的**索引映射**（长度 8）。用于将原始 8 路超声数据映射到 `Ultrasonic` 消息中的 front/rear 等字段；若安装位置与默认不一致，需根据实车调整。注释说明默认顺序为前右→右前逆时针等，单位为毫米相关逻辑见源码。 |

修改 yaml 后，重新 Launch 或确保节点重新读取该文件即可生效。

---

## 7. ROS 2 话题接口

节点默认 ROS 图名称：**`can_control_node`**。

### 7.1 订阅（向底盘发送指令）

| 话题名 | 消息类型（包 `can_interfaces`） | 说明 |
|--------|----------------------------------|------|
| `/io_cmd` | `IoCmd` | IO / 灯光等 |
| `/motor_cmd` | `MotorCmd` | 电机使能等 |
| `/ctrl_cmd` | `CtrlCmd` | 档位与速度等控制 |
| `/steering_ctrl_cmd` | `SteeringCtrlCmd` | 转向控制 |

具体字段含义见 `can_interfaces/msg` 下对应 `.msg` 文件。

### 7.2 发布（底盘反馈）

| 话题名 | 消息类型 | 说明 |
|--------|----------|------|
| `/chassis_info_fb` | `ChassisInfoFb` | 底盘综合反馈（内含多种子消息） |
| `/odom` | `nav_msgs/msg/Odometry` | 简易里程计估计 |

查看话题与类型：

```bash
ros2 topic list
ros2 topic info /chassis_info_fb
ros2 interface show can_interfaces/msg/ChassisInfoFb
```

---

## 8. 键盘调试脚本（可选）

包内提供 **`ctrl_cmd_key_pub`**，用于在终端向 **`/ctrl_cmd`** 发布简单键盘控制（需交互式终端）。

```bash
ros2 run can_control ctrl_cmd_key_pub
```

脚本内默认参数（发布频率、gear、线速度步长等）可通过 ROS 2 参数覆盖，详见脚本头部说明。使用前请确认 **`can_control_node` 已运行** 且 CAN 正常，否则仅有键盘发布也无底盘响应。

---

## 9. 常见问题

### 9.1 节点启动报错：无法打开 CAN / bind 失败

- 检查 **`can_name`** 是否与 `ip link` 中接口名一致。
- 检查接口是否 `UP`，波特率是否与底盘一致。
- 检查用户权限（`dialout` 或 root）。

### 9.2 收不到 `/chassis_info_fb` 或超时日志

- 检查 CAN 线束、底盘上电。
- 确认与供应商文档中的 CAN ID / 协议一致（本节点内写死了若干帧 ID，仅适用于配套底盘）。

### 9.3 `ros2 launch can_control ...` 找不到包

- 确认已 **`source install/setup.bash`**。
- 确认 **`colcon build` 成功** 且包名为 **`can_control`**。

### 9.4 与工作空间内旧包名冲突

若曾使用旧包名编译，建议清理旧安装产物后重新编译：

```bash
rm -rf build/can_control build/can_interfaces install/can_control install/can_interfaces
colcon build --packages-select can_interfaces can_control
source install/setup.bash
```

---

## 10. 快速检查清单

1. `source /opt/ros/humble/setup.bash` 与 `source <ws>/install/setup.bash`
2. `can0`（或配置的接口）已 `up` 且波特率正确
3. `ros2 launch can_control can_control.launch.py`
4. 另开终端：`ros2 topic echo /chassis_info_fb --once`（或持续 echo）查看是否有数据

---

## 11. 相关包

- **`can_interfaces`**：消息定义（`CtrlCmd`、`ChassisInfoFb` 等），与本包在同一工作空间时需一并编译。

如有底盘厂商提供的专用上位机协议文档，请以厂商文档为准，本文仅描述本 ROS 包层面的用法。
