# Livox_ws

基于 **Ubuntu 22.04 + ROS 2 Humble** 的 Livox 激光雷达、FAST-LIO2、导航定位和底盘控制工作区。

## 1. 功能包和目录

| 目录/功能包 | 说明 |
| --- | --- |
| `src/livox_ros_driver2` | Livox ROS 2 驱动和自定义点云消息 |
| `src/FASTLIO2_ROS2/fastlio2` | FAST-LIO2 激光惯性里程计、点云处理、建图和 Nav2 启动文件 |
| `src/FASTLIO2_ROS2/interface` | PGO、重定位和地图处理使用的 service 接口 |
| `src/FASTLIO2_ROS2/pgo` | 回环检测和位姿图优化 |
| `src/FASTLIO2_ROS2/localizer` | 基于 ICP 的地图重定位 |
| `src/FASTLIO2_ROS2/hba` | 一致性地图优化 |
| `src/openarm_chassis/can_interfaces` | 底盘 CAN 消息接口 |
| `src/openarm_chassis/can_control` | 底盘 CAN 控制节点 |

## 2. 编译

### 2.1 安装系统依赖

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git pkg-config \
  python3-colcon-common-extensions python3-rosdep \
  libpcl-dev libeigen3-dev libyaml-cpp-dev \
  libboost-all-dev libfmt-dev libomp-dev \
  can-utils
```

```bash
source /opt/ros/humble/setup.bash
sudo rosdep init
rosdep update
cd ~/Livox_ws
rosdep install --from-paths src --ignore-src -r -y
```

### 2.2 安装 Livox SDK2

```bash
mkdir -p ~/third_party && cd ~/third_party
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
sudo cmake --install build
sudo ldconfig
```

### 2.3 安装 Sophus

```bash
cd ~/third_party
git clone --branch 1.22.10 --depth 1 https://github.com/strasdat/Sophus.git
cmake -S Sophus -B Sophus/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DSOPHUS_USE_BASIC_LOGGING=ON
cmake --build Sophus/build -j$(nproc)
sudo cmake --install Sophus/build
sudo ldconfig
```

### 2.4 安装 GTSAM

```bash
sudo apt install -y libgtsam-dev
```

如果 Ubuntu 软件源没有 `libgtsam-dev`，可从源码安装：

```bash
cd ~/third_party
git clone --branch 4.2a9 --depth 1 https://github.com/borglab/gtsam.git
cmake -S gtsam -B gtsam/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DGTSAM_BUILD_TESTS=OFF \
  -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF
cmake --build gtsam/build -j$(nproc)
sudo cmake --install gtsam/build
sudo ldconfig
```

### 2.5 编译工作区

首次编译使用 Livox 驱动自带脚本：

```bash
cd ~/Livox_ws
source /opt/ros/humble/setup.bash
bash src/livox_ros_driver2/build.sh humble
source install/setup.bash
```

后续增量编译：

```bash
cd ~/Livox_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
               -DROS_EDITION=ROS2 \
               -DDISTRO_ROS=humble
source install/setup.bash
```

## 3. 启动前准备

每次使用雷达和底盘前，需要先执行 `startup.sh` 配置网卡和 CAN 接口：

```bash
cd ~/Livox_ws
bash startup.sh
```

该脚本会依次完成：配置有线网卡 IP → 检查雷达网络连通 → 初始化 CAN 接口。**首次使用前请根据实际硬件修改脚本中的参数**：

| 变量 | 默认值 | 说明 |
| --- | --- | --- |
| `NET_IF` | `enp2s0` | 连接雷达的有线网卡名称（通过 `ip link` 查看） |
| `LOCAL_IP` | `192.168.1.100/24` | 主机 IP |
| `LIDAR_IP` | `192.168.1.176` | 雷达 IP（需与 JSON 配置中的地址一致） |
| `CAN_IF` | `can0` | CAN 接口名称 |
| `CAN_BITRATE` | `500000` | CAN 波特率 |

## 4. 运行命令

每个新终端都需要先 source 环境：

```bash
source /opt/ros/humble/setup.bash
source ~/Livox_ws/install/setup.bash
```

### 4.1 启动 Livox 驱动 + RViz

```bash
ros2 launch livox_ros_driver2 rviz_MID360s_launch.py
```

### 4.2 建图

终端 1 — 启动雷达驱动：

```bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```

终端 2 — 启动建图：

```bash
ros2 launch fastlio2 mapping_launch.py use_rviz:=true
```

保存 2D 地图：

```bash
ros2 run nav2_map_server map_saver_cli -f ~/Livox_ws/my_map
```

### 4.3 导航定位

```bash
ros2 launch fastlio2 localization_launch.py \
  map:=$HOME/Livox_ws/9th_map.yaml \
  use_rviz:=true
```

使用其他地图时，替换 `map:=` 为地图 YAML 的绝对路径。