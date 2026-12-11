# Tracer 运行参数

启动命令见[根 README](../README.md#执行命令)。修改配置后重启对应节点。

| 配置文件 | 用途 |
| --- | --- |
| [hardware.yaml](hardware.yaml) | CAN、话题、坐标系、雷达外参、车体轮廓、地图路径和高度过滤 |
| [livox_mid360.json](livox_mid360.json) | MID360 IP、主机接收地址和 UDP 端口 |
| [fastlio_mid360.yaml](fastlio_mid360.yaml) | FAST-LIO 建图和 LiDAR–IMU 内部外参 |
| [localization.yaml](localization.yaml) | NDT 配准与里程计 TF 预测 |
| [nav2_humble.yaml](nav2_humble.yaml) | 规划控制、避障、速度平滑和末端微调 |
| [navigate_to_pose.xml](navigate_to_pose.xml) | 默认单目标行为树 |
| [cyclonedds.xml](cyclonedds.xml) | Cyclone DDS 多进程发现配置 |

## 定位地图与自动初始化

定位使用 [hardware.yaml](hardware.yaml) 中的 PCD 和二维地图进行自动初始化。
首次全局搜索在二维地图与 PCD 的 XY 范围交集内以 1 m、30° 枚举种子，
用快速 NDT 评分选出最佳种子，随后以 1.0 m 和 0.3 m 分别粗配准和精配准。
初始位姿须经过多帧确认。自动初始化和持续定位都以 PCD 的 XY 对角线限制扫描点的
水平距离，并在配准时使用投影落在 PCD XY 边界内的扫描点。

自动初始化无法确认位置时，可用 RViz 的 **2D Pose Estimate** 设置初始位姿。三维地图和二维地图应使用同一 XY 坐标系。另行制作的二维地图需要先配准。定位当前的地图路径见 [hardware.yaml](hardware.yaml) 的 `maps` 字段。

## 默认单目标行为树

默认单目标导航（RViz 的 **Nav2 Goal** 或 `/navigate_to_pose`）收到目标后等待 3 秒，
给发令人员留出离开机器人通行区域的时间。随后调用一次
`/local_costmap/clear_entirely_local_costmap`，收到服务响应后才开始区域判断和路径规划。
清图请求超时会终止本次目标。雷达会继续标记仍在感知范围内的障碍。
自定义 `default_nav_to_pose_bt_xml` 或 Action 的 `behavior_tree` 字段仍可指定其他行为树。

在另一终端监听 `ros2 topic echo /behavior_tree_log`，可观察
`WaitBeforePlanning`、`ClearLocalCostmapBeforePlanning` 和 `ComputePathToPose` 的执行顺序。

### 到点后的比例微调

默认单目标行为树在 `FollowPath` 成功后启动 `RefineGoalPose`。等轮式里程计确认底盘停稳，
`pid_pose` 的 XY 取当前 TF 中 Nav2 实际停下的位置，yaw 取导航请求的目标朝向。
微调期间线速度保持为零，角速度按 yaw 的最短角差计算，默认以 0.02 rad 为达标阈值。
常规导航沿用 XY 0.25 m 和 yaw 0.25 rad 的到点容差，微调成功后才返回总任务成功。

参数位于 `nav2_humble.yaml` 的 `goal_refinement.ros__parameters`，重启 Nav2 后读取。
默认角速度上限为 0.35 rad/s，最多执行 60 秒。速度通过 `/cmd_vel_nav` 交给原速度平滑器。
取消、超时、TF 或里程计失效、局部代价图挡住车体扫掠范围时，节点发零速。
可通过 `/behavior_tree_log` 中的 `RefineGoalPose` 和 `goal_refinement` 日志观察阶段及结果。

NDT 监听 `hardware.yaml` 的底盘速度话题，默认是速度平滑器输出的 `/cmd_vel`。
收到零线速度后，定位器锁定 `base_link` 在 `map` 中的位置和倾角，转向期间只更新 yaw。
锁定持续到下一条非零线速度指令。重启定位节点后生效，`/alignment_status` 的
`zero_linear_velocity_hold_active` 可用于录包核对锁定和解锁时刻。

## 区域标注与预设轨迹穿门

用离线的 `map_room_trajectory_annotator` 对当前 Nav2 地图标注区域多边形、
门框和门两侧端点。工具从 `--map-yaml` 读取地图图像，可用 `--map-pgm` 指定图像，
通过 `--out-json` 指定标注文件。门两侧端点必须分别落在
`from` 和 `to` 区域内部，且连线穿过标注门框。走廊也可作为独立区域。
同一对区域若标多扇门，JSON 中每条方向轨迹都要使用独立名称。工具默认按区域名生成轨迹名，
同一区域对重复保存前需为各门保留独立轨迹及引用。

```bash
ros2 launch tracer_navigation nav2.launch.py \
  map_yaml:=/path/to/map.yaml room_annotation:=/path/to/map_annotation.json
```

使用默认地图时，`nav2.launch.py` 和 `navigation.launch.py` 会从
[`hardware.yaml`](hardware.yaml) 的 `maps.room_annotation` 自动加载标注。
切换到其他地图时，可传入该地图对应的 `room_annotation:=/path/to/map_annotation.json`。
显式传入 `room_annotation:=''` 可关闭区域与穿门导航。
标注文件可移到其他目录，地图图像名、分辨率、原点必须匹配。本工具按零旋转的地图原点标注。
修改标注文件后重启。区域之间允许留出门槛空隙，导航任务的起点、终点和门入口/出口
都必须能唯一归属到某个区域。

默认 `NavigateToPose` 行为树的 `PrepareRegionRoute` 节点读取最新 TF 并判区。
同区直接进入常规导航。跨区选择穿门次数最少的有向路线，每次用 NavFn/DWB 到达
当前区域的门入口附近，再通过 `/tracer_navigation/position_door_entry` 到达入口 XY 并停稳。
随后调用 `/tracer_navigation/refine_goal_pose`，以停稳位置为 `pid_pose` 的 XY，只原地转向。
转向完成后重新读取 TF，确认入口的 XY 误差不超过 0.04 m、朝向误差不超过 0.12 rad。
超差时可在当前区域内重走定位、停稳和转向流程，最多重试两次。满足入口容差后以低速 Pure Pursuit
跟踪标注的直线轨迹，速度仍经 `/cmd_vel_nav` 交给速度平滑器。从入口对准后开始前进，
到进入出口的 0.04 m 位置容差为止，这一段跳过局部代价地图的扫掠足迹检查，
因此临时进入该段的障碍物也不会触发这一检查。入口对准、出口需要的原地对向和常规导航
都检查局部代价地图。
每次出口停车后按实测 TF 重新判区。到达目标区域后才进入原 Nav2 子树及终点微调。

入口路径越出起始区域、定位或里程计失效、偏离穿门轨迹、超时、出口区域不符或找不到连接时，
本次任务失败。
取消父目标会取消正在执行的穿门子动作。日志可查 `PrepareRegionRoute`、`region_navigation`
和 `goal_refinement`。通过 Action 自行替换行为树时，需要在常规导航之前调用
`/tracer_navigation/prepare_region_route`；此接入点用于单目标 `NavigateToPose`。
最后一段由原 Nav2 全局规划器规划，区域多边形不会被写入代价地图。

隔离仿真可用 `python3 test/smoke_navigation.py --rooms`。

## GPSR 精确航点标注

在有图形桌面的机器上启动标注器。它使用 Matplotlib、NumPy 和 PyYAML。
在工作空间根目录执行下列命令可读取 `hardware.yaml` 中的地图和 Nav2 代价地图配置。
房间、门和轨迹保存到 `src/tools/map_annotation/<地图名>_annotation.json`，
航点保存到同目录下的 `<地图名>_waypoints.yaml`。

```bash
python3 src/tools/map_annotation/run_annotator.py
```

也可通过 ROS 2 入口显式指定文件。

```bash
ros2 run tracer_navigation map_room_trajectory_annotator \
  --map-yaml /path/to/map.yaml \
  --out-json /path/to/map_annotation.json \
  --waypoints-yaml /path/to/waypoints.yaml
```

选择 `3) set_waypoint`，输入新航点名或选已有航点，填写可选的自然语言别名。
在地图上先点机器人最终停靠位置，再点车头朝向方向。工具随即保存米制的
`pose: {x, y, yaw}`，航向用弧度，地图上显示一个位置和一个方向箭头。
编辑已有航点时，别名输入留空会保留原值。`4) set_seat_pid` 可用一次点击更新已有
`Seat-*` 或 `Sofa-*` 航点的最终位置，航向固定为 `0`，写入同一个 `pose` 字段。

旧版双位姿文件保存时转成 GPSR 格式，只迁移已标定的 `pid_pose`。
缺少有效 `pid_pose` 的旧航点保存为 `pose: null`，有需要时可通过 `3) set_waypoint` 重新标注。

让 GPSR 规划器和执行器通过 `waypoints_file` 读取这份 YAML。执行器将唯一位姿
作为 `NavigateToPose` 目标，默认行为树先常规导航，再比例微调位置并原地转到
指定航向。启用区域导航时，先把航点标在恰好一个区域的内部。
航点名、别名及默认出口约定见 [GPSR 航点格式](../docs/gpsr/README.md#航点文件格式与地点名称)。

## 局部体素衰减

安装 Humble 的 Spatio-Temporal Voxel Layer 后，默认局部体素保留 1.5 秒。
每次观测重新计时，过期后对应的局部占据与膨胀随地图刷新移除。
当前障碍继续由新点云维持，点云超过 0.5 秒未更新时该层报告数据过期。
RViz 继续显示 `/local_costmap/voxel_marked_cloud`，局部和全局地图各自接收对应的过滤点云。
启动参数 `local_voxel_decay:=1.5` 可显式选择衰减秒数，`local_voxel_decay:=0` 选择原 VoxelLayer。
默认 `auto` 在插件缺失时会在启动日志提示并使用原 VoxelLayer 的射线清除。

RViz 显示方式见 [RViz README](../rviz/README.md#局部体素显示)。

## 导航障碍物高度过滤

已确认地面在 `base_link` 中的 Z 为 0，机器人顶部为 Z=1.50 m。
`nav2.launch.py` 自动启动 `obstacle_height_filter`，按每帧点云时间戳查询
雷达到 `base_link` 的 TF，仅保留 `0.2 <= Z(base_link) <= 1.50 m` 的点。
配置位于 `hardware.yaml` 的 `obstacle_filter.min_height/max_height`；
0.2 m 是地面排除余量，低于该高度的矮障碍也会被排除，可按实际需求调小。
这属于已知地面高度下的裁剪，不是自动地面平面分割。

定位使用原始 `/livox/lidar`。过滤后的 `/navigation/obstacle_cloud` 供全局 ObstacleLayer 和原 VoxelLayer 使用。STVL 模式下，局部层读取另一路 `/navigation/local_obstacle_cloud`。
保留原始点云的坐标系、时间戳和字段，确保 Nav2 仍从雷达位置进行射线清除。
物理高度阈值以 `base_link` 为基准。代价图还有各自坐标系下的高度约束。

## TF 与速度链路

```text
map --[lidar_localization]--> odom --[tracer_base]--> base_link
                                                        |
                    [安装标定 x=.252 y=0 z=.236, r=p=y=0]  |
                                                        v
                                                   livox_frame

controller_server / behavior_server / goal_refinement -> /cmd_vel_nav
velocity_smoother                                     -> /cmd_vel -> tracer_base -> CAN
```

`odom -> base_link` 来自底盘反馈速度的积分。定位根据三维点云匹配结果计算
`map -> odom`，并用已有轮式 TF 预测运动。没有发布静态/命令积分的假里程计。
`/livox/lidar` 是 PointCloud2，`/livox/imu` 是 Imu，二者的 header 都是
`livox_frame`，因此只发布一条安装 TF。IMU 预积分延续先前默认关闭设置。

安装外参采用用户提供的标定结果，未把 FAST-LIO 的 LiDAR–IMU 内部外参重复用于
车体安装 TF。`global_sensor_height_m` 是全局搜索所用的离地高度；若 base_link
不在地面，应在硬件配置中加上相应高度。

机器人尺寸采用用户提供的长 610 mm（X）、宽 702 mm（Y）。假设 base_link 位于
车体矩形的 XY 中心，footprint 为 `x=±0.305 m、y=±0.351 m`，不再采用旧的
0.7 m 圆形半径。若 base_link 原点偏离中心，应相应平移这四个顶点。
Nav2 YAML 的初始速度上限为 0.3 m/s、0.6 rad/s。
未知栅格保持未知，默认不在未知区域规划。
