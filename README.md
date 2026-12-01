# rm_mujoco

RoboMaster 机器人在 MuJoCo 下的 ROS Noetic 仿真接口包，基于 `mujoco_ros` 与 `mujoco_ros_control` 对接工作区现有的 `rm_controllers`、`rm_config` 与 `rm_manual`。

运行链路：

```text
mujoco_ros / mujoco_server
  → mujoco_ros_control / MujocoRosControlPlugin
  → rm_mujoco / RmMujocoRobotHWSim
  → controller_manager
  → rm_chassis_controllers / rm_gimbal_controllers
```

---

## 环境准备

工作区使用本地安装的 **MuJoCo 4.0.1**（`.local/mujoco-4.0.1`）、**GLFW 3.3.10**（`.local/glfw-3.3.10`）以及 `src/mujoco_ros_pkgs`（`noetic-devel`）。

在每个仿真终端中先加载环境脚本：

```bash
cd /home/abscissa/rm_ws
source ./mujoco_env.sh
```

`mujoco_env.sh` 会自动完成以下设置：
- 加载 `/opt/ros/noetic/setup.bash` 与工作区 `devel/setup.bash`；
- 导出 `MUJOCO_DIR` 以及 MuJoCo / GLFW 的动态库、头文件与 `PKG_CONFIG_PATH`；
- 设置 `ROBOT_TYPE=series_legged2`；
- 设置隔离的本地 ROS Master：`ROS_MASTER_URI=http://127.0.0.1:11321`（可通过环境变量 `RM_MUJOCO_PORT` 修改端口）和 `ROS_IP=127.0.0.1`；
- 将 `ROS_LOG_DIR` 与 `ROS_TEST_RESULTS_DIR` 指向工作区对应目录。

---

## 快速启动

先在第一个终端启动隔离 `roscore`：

```bash
roscore -p 11321
```

随后按场景选择启动方式：

### 1. 平地仿真（默认带 `rm_manual`）

```bash
roslaunch rm_mujoco series_legged.launch
# 无界面模式
roslaunch rm_mujoco series_legged.launch headless:=true
```

默认加载 `series_legged2` 完整 CAD 适配模型，参数来自 [series_legged2.yaml](../rm_config/config/rm_controllers/series_legged2.yaml)。由于 `series_legged.launch` 默认以 `manual:=true` 内置启动 `rm_manual` 并托管控制器，**不要**同时再启动 `rm_config manual.launch`，否则会替换同名 `rm_manual` 节点并覆盖仿真控制器列表。

### 2. 台阶与坡面地形仿真

```bash
# 终端 2：启动带地形的仿真后端
mon launch rm_mujoco series_legged_world.launch

# 终端 3：启动 Manual 加载并管理控制器
mon launch rm_config manual.launch
```

`series_legged_world.launch` 将基座初始高度抬高至 `0.4602 m` 以适配原点处 `0.20 m` 平台，默认 `manual:=false controllers:=false`，配合外部 `manual.launch` 使用；如需单终端启动，可传 `manual:=true`。

### 3. 直接话题调试（不启动 Manual）

```bash
roslaunch rm_mujoco series_legged.launch manual:=false
```

由 `controller_manager/spawner` 直接启动 `joint_state_controller`、`robot_state_controller`、`chassis_controller` 和 `gimbal_controller`。

### 4. 模型预览与其它场景

```bash
# 仅加载仿真器与模型（不加载控制器，仍提供 controller_manager 与 mujoco_server 服务）
roslaunch rm_mujoco series_legged.launch manual:=false controllers:=false

# 查看固定底座、零重力的原始 CAD 模型（默认暂停，位于 /serial_leg_complete 命名空间）
roslaunch rm_mujoco serial_leg_complete.launch

# RMUL2027 场地与哨兵仿真（按环境变量 ROBOT_TYPE 选择模型与插件配置）
roslaunch rm_mujoco rmul2027_mujoco.launch
```

### `series_legged.launch` 常用参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `robot_type` | `series_legged2` | 选择 `rm_config` 下的控制器与 Manual YAML |
| `modelfile` | `models/series_legged2/scene.xml` | MJCF 场景文件 |
| `initial_joint_states` | `config/series_legged2_initial.yaml` | 初始关节位置与速度 |
| `robot_description_file` | `models/series_legged2/robot.urdf` | 上传至 `/robot_description` 的 URDF |
| `imu_config` | `config/imus.yaml` | IMU 传感器与协方差配置 |
| `mujoco_plugin_config` | `config/series_legged2_mujoco.yaml` | `MujocoPlugins` 列表 |
| `headless` | `false` | 设为 `true` 关闭渲染窗口 |
| `unpause` | `true` | 是否启动后立即步进物理（可通过 `/mujoco_server/set_pause` 切换） |
| `realtime` | `1.0` | 目标实时倍率 |
| `controllers` | `true` | `manual:=false` 时是否自动 spawn 控制器 |
| `manual` | `true` | 是否由本 launch 启动 `rm_manual` |

---

## 控制与调试

### 通过 `rqt` 虚拟遥控器控制（`manual:=true`）

在已加载 `mujoco_env.sh` 的终端中启动 `rqt`（或 `rqt --standalone rqt_virtual_dbus/MyPlugin`）：

- Virtual Joystick 的 Topic 设为 `/rm_ecat_hw/dbus`，开启底部发送开关；
- 右拨杆中位（`s_r=3`）为摇杆模式，上位（`s_r=1`）为键鼠模式（需勾选 `Use keyboard` 并聚焦窗口）。

如果遇到控制器均处于 `running` 但底盘不响应运动指令，可检查以下参数与话题：

```bash
rostopic hz /rm_ecat_hw/dbus
rostopic echo -n 1 /cmd_chassis
rostopic echo -n 1 /controllers/chassis_controller/legged_chassis_mode
rosparam get /rm_manual/debug_gimbal_flag
rosparam get /rm_manual/controllers_list
```

其中 `debug_gimbal_flag` 定义在 [rm_config/config/rm_manual/series_legged2.yaml](../rm_config/config/rm_manual/series_legged2.yaml)，开启后 `rm_manual` 会持续发送 `FALLEN` 以便单独调试云台；该参数仅在 `rm_manual` 构造时读取，修改后需重启节点生效。启动时控制台若提示功率阈值或 `chassis_motor` 等缺项告警，属原有配置文件差异，不影响基本控制。

### 通过 ROS 话题直接控制（`manual:=false`）

底盘和云台分别订阅常规控制话题（`cmd_vel` 的接收时间戳驱动超时检测，需持续发布）：

```bash
# 底盘速度与模式（mode: 0 为 RAW，4 为 FALLEN）
rostopic pub -r 50 /cmd_vel geometry_msgs/Twist '{}'
rostopic pub -r 50 /leg_cmd rm_msgs/LegCmd '{jump: false, leg_length: 0.20}'
rostopic pub -r 50 /cmd_chassis rm_msgs/ChassisCmd \
  '{mode: 0, command_source_frame: base_link, follow_source_frame: yaw, accel: {linear: {x: 5.0, y: 5.0}, angular: {z: 10.0}}, power_limit: 100.0}'

# 云台 RATE 模式指令（单位 rad/s，需带有效仿真时间戳）
rostopic pub -r 50 /controllers/gimbal_controller/command rm_msgs/GimbalCmd \
  '{mode: 0, rate_yaw: 0.2, rate_pitch: 0.0}'
```

---

## 插件与接口设计

### `RmMujocoRobotHWSim`

源码位于 [rm_mujoco_robot_hw_sim.cpp](src/rm_mujoco_robot_hw_sim.cpp)（插件导出在 [rm_robot_hw_sim_plugins.xml](rm_robot_hw_sim_plugins.xml)），继承 `mujoco_ros::control::DefaultRobotHWSim`：

- **主动执行器（8 路 `EffortJointInterface`）**：`left/right_{hip,knee,wheel}_joint`、`yaw_joint`、`pitch_joint`。指令经 URDF effort 限值裁剪后写入 `qfrc_applied`。
- **被动连杆状态（8 路 `JointStateInterface`）**：自动为 MJCF 与 URDF 中共有的非驱动 `hinge`/`slide` 关节注册只读 `JointStateHandle`，供 `RobotStateController` 发布完整连杆 TF（`/joint_states` 中的 `effort` 字段同样读自 `qfrc_applied`，不包含弹簧被动力或地面反力）。
- **自定义接口**：注册 `rm_control::RobotStateInterface`、`hardware_interface::ImuSensorInterface` 与 `rm_control::RmImuSensorInterface`。
- **双 IMU 支持**：按 `imus` 参数绑定 `<frame_id>_quat`、`<frame_id>_gyro`、`<frame_id>_acc` 传感器（默认 `base_imu` 与 `gimbal_imu`，配置在 [config/imus.yaml](config/imus.yaml)），自动完成 MuJoCo `wxyz` 到 ROS `xyzw` 的转换，并提供 `switch_imu_status`（`std_srvs/Trigger`）服务开关 IMU 输出。
- **传感器与位姿时序**：`MujocoRosControlPlugin` 在 `mjcb_control` 阶段执行 `readSim`/`writeSim`，此时位置、速度、四元数与陀螺仪已更新，线加速度仍为上一物理步动力学阶段的值。`/mujoco_server/get_body_state` 返回的 `pose.header.stamp` 为 `0`，需要带时间戳的里程计话题可运行 `scripts/mujoco_odom_bridge.py`。

### `LegSpringPlugin`

源码位于 [leg_spring_plugin.cpp](src/leg_spring_plugin.cpp) 与 [leg_spring.cpp](src/leg_spring.cpp)（导出在 [mujoco_plugins.xml](mujoco_plugins.xml)）：

- 读取 MJCF `custom/numeric` 中的 `leg_spring_coefficients` 及两侧 `*_spring_hip`、`*_spring_wheel` site；
- 在 `passiveCallback` 中根据髋轴到轮轴的平面距离 $L$（单位：m）计算等效轴向伸腿力：
  $$F(L)=2094.45L^3-3091.28L^2+1408.375L-80.91\ \mathrm{N}$$
- 通过 `mj_applyFT` 向两侧作用点施加等大反向内力并累加至 `qfrc_passive`，不受电机力矩限制或控制器启停影响。

---

## 目录与资产

| 路径 | 用途 | 详细说明 |
|---|---|---|
| `models/series_legged2/` | 默认模型：连杆几何取自 `series_legged`，云台/双 IMU/限位取自 `series_legged2`，惯量与网格取自 `serial_leg_complete`，含 `0.40 m` 腿长限位与弹簧系数 | [模型说明](models/series_legged2/README.md) |
| `models/series_legged/` | 早期 6-DOF 冻结上装模型（无云台驱动与被动弹簧插件） | [模型说明](models/series_legged/README.md) |
| `models/serial_leg_complete/` | 原始固定底座、零重力完整 CAD 模型副本与 62 个 STL 网格 | [模型说明](models/serial_leg_complete/README.md) |
| `models/jelly_sentry.xml`, `rmul2027_*.xml` | 哨兵模型与 RMUL2027 场地碰撞模型 | — |
| `worlds/series_legged/` | 从 Gazebo `series_legged.world` 拆分生成的 26 块凸碰撞地形 | [世界说明](worlds/series_legged/README.md) |
| `config/` | 插件列表（`*_mujoco.yaml`）、初始构型（`*_initial.yaml`）与 IMU 配置 | — |
| `scripts/` | 模型生成（`prepare_series_legged2.py`、`prepare_series_legged_world.py`、`prepare_series_legged.py`）、里程计桥接（`mujoco_odom_bridge.py`）及 URDF/STL/姿态转换工具（`urdf_to_mjcf.py`、`stl_to_boxes.py`、`stl_to_hfield.py`、`rpy_to_mujoco_qpos.py`） | — |
| `tests/` | 硬件接口测试、完整模型与弹簧保守性测试、地形测试、`ros_smoke.py` 集成检查及 `ContactSamplingPlugin` 采样插件 | — |
| `docs/` | 阶段性联调与诊断记录（`verification_20261113.md`、`rqt_connection_20261113.md` 等） | — |

---

## 构建与测试

编译仿真与控制相关包：

```bash
cd /home/abscissa/rm_ws
source ./mujoco_env.sh
catkin build mujoco_ros_control rm_mujoco rm_chassis_controllers rm_gimbal_controllers robot_state_controller rm_manual --no-status -j2 -p1
```

编译并运行包内单元测试：

```bash
catkin build rm_mujoco --no-deps --no-status -j2 -p1 --make-args hardware_interface_test complete_model_test series_legged_world_test
rostest rm_mujoco hardware_interface.test
rostest rm_mujoco complete_model.test
./devel/lib/rm_mujoco/series_legged_world_test
```

运行快速 ROS 闭环自检（需在另一个终端先以 `manual:=false unpause:=false` 启动仿真并等待控制器加载）：

```bash
python3 src/rm_mujoco/tests/ros_smoke.py logs/mujoco_integration/ros-smoke.json --quick
```

`ros_smoke.py` 通过 `/mujoco_server/step` 步进仿真，依次下发底盘 RAW、云台速率和 FALLEN 指令并验证底盘控制器的 `stop/start` 切换。

---

<a id="mujoco-401-validation"></a>

## 本地引擎依赖与 MuJoCo 4.0.1 适配

本地引擎与图形库独立存放在工作区 `.local/` 下：

- **MuJoCo 4.0.1**：从 [官方 Release](https://github.com/google-deepmind/mujoco/releases/tag/4.0.1) 下载 `mujoco-4.0.1-linux-x86_64.tar.gz` 解压至 `.local/mujoco-4.0.1/`。后端直接使用 C/C++ 库，无需安装 Python `mujoco` 包。
- **GLFW 3.3.10**：若需从 [GLFW 源码](https://github.com/glfw/glfw/tree/3.3.10) 重建，将源码置于 `.local/build/glfw-3.3.10` 后执行：

```bash
cmake -S .local/build/glfw-3.3.10 -B .local/build/glfw-build \
  -DCMAKE_INSTALL_PREFIX=/home/abscissa/rm_ws/.local/glfw-3.3.10 \
  -DBUILD_SHARED_LIBS=ON -DGLFW_BUILD_EXAMPLES=OFF \
  -DGLFW_BUILD_TESTS=OFF -DGLFW_BUILD_DOCS=OFF
cmake --build .local/build/glfw-build -j2
cmake --install .local/build/glfw-build
```

切换本地引擎或 GLFW 目录后重新构建，需先 `source ./mujoco_env.sh` 并清理 `build/` 中残留的 `mujoco_INCLUDE_DIRS`、`mujoco_LIBRARIES` 等 CMake 缓存。

`src/mujoco_ros_pkgs` 已针对 MuJoCo 4.0.1 完成 API 适配（包括 `mj_ray` 法向量参数、禁用标志拆分 `spring_disabled` / `damper_disabled`、`multiccd` / `island` 标志、`discrete` 积分器枚举、`mjData` 线程池及 Viewer 接口），并已通过相关 10 个核心包编译、全部 MJCF 模型加载、36 项后端及硬件单元测试，以及平地起立、保持和 `stop/start` 闭环检查（零速下的既有前向漂移与 3.3.5 一致）。

上游参考文档：[mujoco_ros_pkgs (noetic-devel)](https://github.com/ubi-agni/mujoco_ros_pkgs/blob/noetic-devel/README.md)、[入门教程](https://ubi-agni.github.io/mujoco_ros_pkgs/devel/tutorials/getting_started/getting_started.html)、[自定义模型与插件](https://ubi-agni.github.io/mujoco_ros_pkgs/devel/tutorials/load_custom_model/load_custom_model.html)。
