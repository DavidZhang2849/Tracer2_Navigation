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
`/local_costmap/clear_entirely_local_costmap`，收到服务响应后才开始全局路径规划。
清图请求超时会终止本次目标。雷达会继续标记仍在感知范围内的障碍。
自定义 `default_nav_to_pose_bt_xml` 或 Action 的 `behavior_tree` 字段仍可指定其他行为树。

在另一终端监听 `ros2 topic echo /behavior_tree_log`，可观察
`WaitBeforePlanning`、`ClearLocalCostmapBeforePlanning` 和 `ComputePathToPose` 的执行顺序。

### 到点后的比例微调

默认单目标行为树在 `FollowPath` 成功后启动 `RefineGoalPose`。RViz **Nav2 Goal**
和 `/navigate_to_pose` 请求中的原始 `pose` 会作为 `pid_pose` 传给微调节点，
因此即使 NavFn 选择邻近的可达路径终点，微调也以原始目标为准。
常规导航沿用 XY 0.25 m 和 yaw 0.25 rad 的到点容差，微调成功后才返回总任务成功。

1. **接近位置。** 用车头方向上的位置误差投影乘以线速度比例系数，用指向目标点的
   方位角误差乘以角速度比例系数。
2. **原地对向。** 距离误差首次进入 0.01 m 后锁定此阶段。等平移停稳后，
   线速度保持为零，角速度只依据最终 yaw 的最短角差。默认以 0.02 rad 为达标阈值。

参数位于 `nav2_humble.yaml` 的 `goal_refinement.ros__parameters`，
重启 Nav2 后读取。默认微调限速为 0.08 m/s 和 0.35 rad/s，最多执行 60 秒，
位置误差超过 0.75 m 时终止。速度通过 `/cmd_vel_nav` 交给原速度平滑器。
取消、超时、TF 或里程计失效、局部代价图挡住车体扫掠范围时，节点发零速。
可通过 `/behavior_tree_log` 中的 `RefineGoalPose` 和 `goal_refinement` 日志观察阶段及结果。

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
雷达到 `base_link` 的 TF，仅保留 `0.08 <= Z(base_link) <= 1.50 m` 的点。
配置位于 `hardware.yaml` 的 `obstacle_filter.min_height/max_height`；
0.08 m 是地面排除余量，低于该高度的矮障碍也会被排除，可按实际需求调小。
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
