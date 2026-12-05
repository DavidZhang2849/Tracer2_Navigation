# Tracer 2 定位与导航

## 执行命令

每个 ROS 终端先按[构建与环境](#构建与环境)加载工作区。

### 分步启动定位和导航

终端 1 · CAN 底盘

```bash
sudo ip link set can0 up type can bitrate 500000
ros2 launch tracer_navigation base.launch.py
```

终端 2 · MID360 点云

```bash
ros2 launch tracer_navigation mid360.launch.py
```

终端 3 · 定位与 RViz

```bash
ros2 launch tracer_navigation localization.launch.py
```

终端 4 · 确认定位后启动 Nav2

```bash
ros2 launch tracer_navigation nav2.launch.py
```

### FAST-LIO 建图分步启动

切换到建图前，先停止定位、Nav2 和原 PointCloud2 雷达驱动。需要遥控底盘时，使用上面的终端 1。

终端 2 · 启动 CustomMsg 雷达

```bash
ros2 launch tracer_navigation mid360.launch.py xfer_format:=1
```

终端 3 · 启动 FAST-LIO

```bash
ros2 launch tracer_navigation mapping.launch.py start_lidar:=false
```

建图后另开终端保存，默认写入 `~/maps/fastlio_mapping.pcd`。

```bash
ros2 service call /map_save std_srvs/srv/Trigger '{}'
```

<a id="gpsr-navigation"></a>

### GPSR 规划器接入

底盘、雷达、定位和 Nav2 就绪后，新开终端启动 GPSR 服务与执行器。

```bash
source ~/gpsr_ros2_test/scripts/setup_robot_env.bash
ros2 launch seu_llm navigation_planner.launch.py
```

客户端终端加载同一环境，只解析文本并查看动作链。

```bash
source ~/gpsr_ros2_test/scripts/setup_robot_env.bash
ros2 run seu_llm analyze_command '先去厨房，然后去客厅，最后离开'
```

标定指令用到的航点，并通过[导航依赖检查](#导航依赖检查与错误返回)后，再执行。**此命令会驱动底盘移动。**

```bash
ros2 run seu_llm execute_command '先去厨房，然后去客厅，最后离开'
```

#### 手动标定航点

使用当前导航地图，等定位稳定后，在各航点的实际位置与朝向分别采集。

```bash
source ~/gpsr_ros2_test/scripts/setup_robot_env.bash
ros2 run seu_llm waypoint capture kitchen --aliases 厨房 'cooking area'
# 将车移到出口目标位姿后再采集。
ros2 run seu_llm waypoint capture exit --aliases 出口
ros2 run seu_llm waypoint list
```

已知地图坐标时可直接写入。示例数值需换成实测值，yaw 单位为弧度。

```bash
ros2 run seu_llm waypoint set kitchen --x 1.2 --y -0.4 --yaw 0.0 --aliases 厨房 'cooking area'
```

航点默认保存在 `~/gpsr_ros2_test/config/waypoints.yaml`。文件格式、动作契约及参数见 [GPSR 参考](docs/gpsr/README.md)。

### 构建与环境

在 ROS 2 Humble 下使用已构建的底盘、Livox、FAST-LIO 和定位依赖。使用 STVL 时安装插件。

```bash
sudo apt install ros-humble-spatio-temporal-voxel-layer
```

```bash
cd ~/agilex_tracer_ros2_ws
source src/tracer_navigation/scripts/setup.bash
colcon build --symlink-install --packages-select tuplateurdf tcurdf tracer_navigation
```

构建后，每个新终端执行。

```bash
source ~/agilex_tracer_ros2_ws/src/tracer_navigation/scripts/setup.bash
```

### 文件入口

| 入口 | 用途 |
| --- | --- |
| [base.launch.py](launch/base.launch.py) · [mid360.launch.py](launch/mid360.launch.py) | 底盘和 MID360 |
| [localization.launch.py](launch/localization.launch.py) · [nav2.launch.py](launch/nav2.launch.py) | 分步定位和导航 |
| [navigation.launch.py](launch/navigation.launch.py) | 定位导航组合启动 |
| [mapping.launch.py](launch/mapping.launch.py) | FAST-LIO 建图 |
| [robot_model.launch.py](launch/robot_model.launch.py) | 独立机器人模型预览 |
| [启动说明](launch/README.md) · [参数说明](config/README.md) · [RViz 说明](rviz/README.md) | 启动参数、配置、TF、避障和显示 |
| [GPSR 参考](docs/gpsr/README.md) · [验证记录](docs/validation/README.md) | GPSR 接口、参数、错误返回和软件验证 |

## 错误排查

### 诊断和验证

采样定位、TF 和代价图，并打开诊断 RViz。两个命令可分别运行。

```bash
cd ~/agilex_tracer_ros2_ws/src/tracer_navigation
source scripts/setup.bash
python3 -m tracer_navigation.navigation_check --hardware-config config/hardware.yaml --duration 10
rviz2 -d rviz/navigation_diagnostics.rviz
```

```bash
cd ~/agilex_tracer_ros2_ws/src/tracer_navigation
python3 -m pytest -q test
```

现场检查见[导航诊断手册](docs/navigation_diagnostics.zh-CN.md)，隔离模拟命令见[软件验证记录](docs/validation/README.md)。

### 对原故障目标单独试算全局路径

诊断 RViz 固定帧设为 `map`。先监听，再用 **Publish Point** 点击原目标。

```bash
ros2 topic echo /navigation_check/clicked_point --once
```

等当前导航任务结束，填入实际 X、Y 及目标四元数。以下命令只计算路径和读取诊断。

```bash
x=1.25
y=-0.60
ros2 run tracer_navigation navigation_check --duration 10 --goal "$x" "$y"
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
  "{goal: {header: {frame_id: map}, pose: {position: {x: ${x}, y: ${y}, z: 0.0}, orientation: {w: 1.0}}}, planner_id: GridBased, use_start: false}"
```

### 导航依赖检查与错误返回

```bash
source ~/gpsr_ros2_test/scripts/setup_robot_env.bash
ros2 run seu_llm check_navigation
```

读取返回的 `state`、`errormsg` 和 `problems`。常见失败可按下表定位。

| 返回关键词 | 检查项 |
| --- | --- |
| `not discovered` / `lifecycle inactive` | ROS 域、节点启动日志和生命周期状态 |
| `no fresh data` / `localization unhealthy` | 点云、里程计、定位位姿和 NDT 状态 |
| `TF not working` | 对应的 TF 发布者和时间戳 |
| `unknown waypoint` / `waypoint not calibrated` | 航点名称、别名和标定坐标 |
| `navigation failed` / `navigation timeout` | 规划、控制和末端微调日志 |

完整错误、退出码及取消处理见 [GPSR 错误返回](docs/gpsr/README.md#导航依赖检查与错误返回)。

## 工作日志

按首次提交起的主要功能改动记录，时间为北京时间。 [GitHub 提交历史](https://github.com/DavidZhang2849/Tracer2_Navigation/commits/main/)

| 提交时间 | 主要改动 | 提交 |
| --- | --- | --- |
| 2026-11-12 23:20 | 导入 Tracer 底盘、MID360、FAST-LIO 建图、PCD 定位和 Humble Nav2 的分步与组合启动配置，加入点云障碍过滤和隔离验证脚本。 | [`5001cfb`](https://github.com/DavidZhang2849/Tracer2_Navigation/commit/5001cfb67ea8352eeafa9c0744ff79cff343ab7f) |
| 2026-11-18 16:02–16:03 | 默认地图切换为 `home`，接入 URDF 模型发布、独立预览入口和导航 RViz 显示。 | [`fc4dd8f`](https://github.com/DavidZhang2849/Tracer2_Navigation/commit/fc4dd8f19a466fc8a67e28d5ca3fe30f0e933e79) · [`cda6825`](https://github.com/DavidZhang2849/Tracer2_Navigation/commit/cda6825bde3f1d04914e81435269898fff96823a) |
| 2026-12-02 16:15 | 将 NDT 网格搜索设为默认全局初始化方式，并用 PCD 的 XY 范围约束配准点云。 | [`a5311b6`](https://github.com/DavidZhang2849/Tracer2_Navigation/commit/a5311b6cea1bcd03e41fa3b3e89bce8d4be63a72) |
| 2026-12-05 14:26 | 启用 NDT 扫描运动保护，按底盘速度限制约束帧间配准变化。 | [`69da0db`](https://github.com/DavidZhang2849/Tracer2_Navigation/commit/69da0dbe5655608e2ec6729f5d9673a5f801ccd4) |
| 2026-12-05 15:18 | 切换到 `home_new` 地图，增加规划前等待与清图、STVL 局部体素衰减、导航诊断脚本和 RViz 配置。 | [`62df25c`](https://github.com/DavidZhang2849/Tracer2_Navigation/commit/62df25cd62ab6e108d199b9ee6279235725d6f47) |
| 2026-12-05 16:13 | 在常规导航结束后加入比例微调，先调整位置，再锁定平移进行原地对向。 | [`bd8f98a`](https://github.com/DavidZhang2849/Tracer2_Navigation/commit/bd8f98a8800be3869f22761b3dd4dd677cfc1d0c) |
