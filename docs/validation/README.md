# 软件验证记录

## 在隔离 ROS 域复测

```bash
cd ~/agilex_tracer_ros2_ws/src/tracer_navigation
source scripts/setup.bash
python3 -m pytest -q test
python3 test/smoke_navigation.py
python3 test/smoke_navigation.py --voxel-decay 1.5
python3 test/smoke_obstacle_filter.py
python3 test/smoke_localization.py
```

STVL 用例需要安装 `ros-humble-spatio-temporal-voxel-layer`。

导航和定位 smoke 脚本分别使用隔离的 localhost ROS 域 173、174。定位脚本读取现有 PCD，生成与已知位姿对应的模拟扫描，并通过组合入口
验证 NDT 匹配和 `map -> odom` 计算；要求本机地图文件存在，不代表实车精度测试。

2026-10-22 验证结果：配置契约测试 7 项通过；导航测试的 8 个生命周期服务均 active，
ComputePathToPose 与 NavigateToPose 成功，平滑速度驱动模拟底盘到达目标容差。
PCD 模拟扫描测试中 NDT 接受匹配，标定安装 TF 正确，`map -> odom` 与已知
两组位姿的解析关系一致，实际地图下的 8 个 Nav2 服务也全部 active。
检查时真实雷达网口未连接、没有 can0，因此未执行实车运动或定位精度验收。

2026-10-28 复核：配置与启动生命周期测试 11 项通过；定位依赖包相关测试 88 项通过。
修复前新增回归测试复现了延迟参数缺失，修复后分步定位和组合入口均通过。
PCD 模拟扫描获得 55 次健康匹配、8 个 Nav2 服务全部 active，激活后继续运行
4 秒以检查延迟退出；仍不代表实车定位精度验收。

配置来自本机 Livox 和 FAST-LIO 参数、`lidar_localization_ros2` 的 PointCloud2
Nav2 模板，以及 `/opt/ros/humble/share/nav2_bringup` 的行为树库列表和 RViz 模板。

归档结果见[导航 smoke 记录](navigation_smoke.json)和[定位 smoke 记录](localization_smoke.json)。现场诊断见[导航排查手册](../navigation_diagnostics.zh-CN.md)。
