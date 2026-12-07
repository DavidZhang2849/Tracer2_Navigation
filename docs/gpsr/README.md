# GPSR 航点与导航执行器参考

调用与动作调度代码位于独立工作空间 `~/gpsr_ros2_test`，以 ROS 2 Humble 和
`colcon build --symlink-install` 构建。本包继续负责底盘、雷达、定位和 Nav2；
GPSR 新入口复用这些已经运行的节点，不会自动启动或激活它们。
快速启动和标定命令见[根 README](../../README.md#gpsr-navigation)。独立工作空间的说明位于本机 `~/gpsr_ros2_test/README.md`。

```text
自然语言文本
  → /baidu_llm_service（节点 /llm_service_node）
  → 动作列表字符串
  → /gpsr/execute_actions（节点 /gpsr_navigation_executor）
  → 检查整条动作链、航点和导航依赖
  → /navigate_to_pose（nav2_msgs/action/NavigateToPose）
  → controller_server / behavior_server / goal_refinement → /cmd_vel_nav
  → velocity_smoother → /cmd_vel → /tracer → CAN → 底盘
```

原 GPSR 的地点调度与顺序调用逻辑移植到 `seu_llm`，原 ROS 1 `move_base`
调用改为 Nav2 Action。运行时不依赖 ROS 1 的 actionlib 或 SMACH。

### 支持的动作与执行边界

| 动作列表元素 | 当前行为 |
| --- | --- |
| `['move_to', 'kitchen']` | 导航到名称或别名对应的地图位姿 |
| `['lead_to', 'living_room']` | 导航到引导终点；不检测人员、不确认人员跟随、不播报 |
| `['leave', 'exit']` | 导航到指定离开航点 |
| `['leave']` | 导航到 `leave_waypoint` 指定的默认出口 |

仅执行 `move_to`、`lead_to`、`leave`。找人、找物、人员跟随、抓取、递交、
放置、说话、问答等动作，以及所有未知动作，一律拒绝。
动作链必须包含 1～32 项；动作名称区分大小写。`move_to` 和 `lead_to`
必须带一个非空地点字符串，`leave` 可省略地点或带一个地点字符串。

执行器在发送第一个 Nav2 目标前，校验**整条链**的动作、参数、航点、坐标系和依赖。
例如 `[['move_to', 'kitchen'], ['grasp', 'cup']]` 返回
`fail: not supported action: grasp (index 1)`，不会先去厨房。
后续航点未知或未标定，也不会先执行前面的移动。
LLM 保留原始任务中的其他动作，执行器不会静默删除它们。

导航按顺序执行，仅在当前目标返回 `STATUS_SUCCEEDED` 后发送下一项。
运行中发生失败、取消、超时或依赖失效时终止剩余动作；已经完成的移动不会回滚。

### 配置文件位置与修改生效方式

| 配置/源码 | 修改内容 | 生效方式 |
| --- | --- | --- |
| `~/gpsr_ros2_test/config/waypoints.yaml` | 地点、别名、航点坐标、默认出口；链接到 `src/seu_llm/config/waypoints.yaml` | 每次规划和每条动作链执行前重新读取；修改航点无需重新构建或重启 |
| `~/gpsr_ros2_test/src/seu_llm/config/navigation.yaml` | 执行器使用的节点、话题、TF、Action 名称与超时 | symlink 安装下修改源文件后重启执行器；诊断命令下次启动时读取 |
| `~/gpsr_ros2_test/config/qianfan.env` | `QIANFAN_AUTHORIZATION` API 凭据 | 重新加载环境并重启 LLM 服务；不要把密钥写入 README 或提交到版本库 |
| `~/gpsr_ros2_test/src/seu_llm/seu_llm/planner.py` | `MODEL` 模型标识、`API_URL` 接口地址 | 修改后重启 LLM 服务 |
| 本包 `config/hardware.yaml` | 实际 CAN、话题、坐标系、安装外参、地图路径和车体尺寸 | 按本包启动方式重启相关机器人节点 |
| 本包 `config/localization.yaml` | NDT 定位参数 | 重启定位节点 |
| 本包 `config/nav2_humble.yaml` | Nav2 规划控制、避障、速度上限和到达容差 | 重启 Nav2；GPSR 参数不改变这些控制参数 |

当前模型为 `ernie-5.5-flash-preview`，仍通过 requests 调用
`POST https://qianfan.baidubce.com/v2/chat/completions`，保留 Bearer、
`model/messages` 请求方式及原有动作列表字符串输出。替换同平台模型时修改
`planner.py` 中的 `MODEL`。原 40 条任务示例保留，提示词附加当前航点名称、
别名与 `leave` 用法。

LLM 服务还提供 ROS 参数：`plan_set_path`（默认包内
`plan_sets/plan_set_2025.json`）、`request_timeout=30.0`（每次 HTTP 请求超时，秒）、
`max_attempts=5`（最多尝试次数）、`waypoints_file`（航点文件）。这些参数在服务启动时读取，
修改后重启服务。

### 航点文件格式与地点名称

默认文件 `~/gpsr_ros2_test/config/waypoints.yaml` 初始内容如下：

```yaml
frame_id: map
leave_waypoint: exit
waypoints:
  initial_location:
    aliases: [initial location, home, 起点]
    pose: null
  kitchen:
    aliases: [厨房]
    pose: null
  living_room:
    aliases: [living room, 客厅]
    pose: null
  exit:
    aliases: [出口]
    pose: null
```

| 字段 | 含义与要求 |
| --- | --- |
| `frame_id` | 航点坐标系，默认 `map`；必须与执行器 `map_frame` 及当前 Nav2 地图一致 |
| `leave_waypoint` | 无地点参数的 `['leave']` 使用的名称或别名，默认 `exit`；对应航点也必须标定 |
| `waypoints.<name>` | 规划器输出的地点名称，可自由新增，例如 `bedroom` |
| `aliases` | 同一地点的自然语言别名；中文名称需要显式配置 |
| `pose: null` | 尚未标定；引用此航点时拒绝执行 |
| `pose.x`、`pose.y` | 当前地图中的平面坐标，单位米，必须为有限数值 |
| `pose.yaw` | 终点朝向，单位弧度，必须为有限数值；0 朝地图 +X，正方向绕 +Z 逆时针 |

名称匹配忽略英文大小写、把下划线视为空格并合并连续空白，例如
`living_room` 和 `living room` 可匹配同一项；不同航点不能占用相同名称或别名。
`initial_location` 只是一个需要标定的固定地点，不会自动记为本次启动位置。
所有初始坐标均为空，必须按实际地图标定后使用。

### 手动标定航点

也可使用[离线地图标注器](../../config/README.md#gpsr-精确航点标注)，
通过两次点击设置目标位置和最终航向，并导出此处的航点格式。

先启动底盘、PointCloud2 雷达和定位，确认点云与地图重合，且
`map → odom → base_link` 正常。标定时固定使用与导航相同的地图。
默认地图路径由 [hardware.yaml](../../config/hardware.yaml) 指定，启动时传入的地图参数优先。两份地图必须使用同一 XY 坐标系。更换或重新配准地图后应重新标定航点。

每个参与实车导航的终端先加载：

```bash
source ~/gpsr_ros2_test/scripts/setup_robot_env.bash
```

方法一：手动把机器人放到目标地点和朝向，确认定位稳定后采集当前位姿。例如，
机器人已经位于厨房目标点时执行：

```bash
ros2 run seu_llm waypoint capture kitchen --aliases 厨房 'cooking area'
```

随后将机器人移到出口目标点并调整朝向，再采集出口：

```bash
ros2 run seu_llm waypoint capture exit --aliases 出口
ros2 run seu_llm waypoint list
```

`capture` 读取航点 `frame_id → base_link` 的最新 TF，默认等待 5 秒，要求
TF 时间有效且最近 3 秒内更新；可用 `--timeout 10.0` 调整等待时间。
该工具固定采集 `base_link`，修改执行器 `base_frame` 不会自动修改采集工具。

方法二：从地图量取目标位置与朝向，用 `set` 写入。**以下数值仅说明格式，
必须替换为实际标定值**：

```bash
ros2 run seu_llm waypoint set kitchen --x 1.2 --y -0.4 --yaw 0.0 --aliases 厨房 'cooking area'
```

保存后的 `pose` 形式为 `pose: {x: 1.2, y: -0.4, yaw: 0.0}`。
工具会校验数值、名称和别名，校验通过后原子保存文件；省略 `--aliases`
保留该地点原有别名，提供时替换原有别名。`list`、`set`、`capture` 均不会发出移动命令。
RViz 的 **2D Pose Estimate** 用于初始化定位，不是保存航点；**Nav2 Goal** 会发起导航。

指定其他航点文件时，`--file` 是全局选项，必须放在子命令之前：

```bash
ros2 run seu_llm waypoint --file /absolute/path/waypoints.yaml capture exit --aliases 出口
```

通过环境变量 `GPSR_WAYPOINTS_FILE` 可统一改变工具和节点的默认文件；也可以启动时
显式传入，并保证 LLM 与执行器读取同一份文件：

```bash
ros2 launch seu_llm navigation_planner.launch.py waypoints_file:=/absolute/path/waypoints.yaml
```

航点文件在新请求时读取，已经接收的动作链使用接收时解析出的坐标；执行期间修改
文件不会让当前链的目标突然改变。

### 导航执行器参数

执行器从 `~/gpsr_ros2_test/src/seu_llm/config/navigation.yaml` 的
`gpsr_navigation_executor.ros__parameters` 读取默认参数，ROS 命令行参数可覆盖。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `map_frame` / `odom_frame` | `map` / `odom` | 航点地图坐标系与轮式里程计坐标系 |
| `base_frame` / `lidar_frame` | `base_link` / `livox_frame` | 车体与雷达坐标系 |
| `navigate_action` | `/navigate_to_pose` | Nav2 目标导航 Action |
| `execute_action` | `/gpsr/execute_actions` | 本执行器提供的动作链 Action |
| `base_node` | `/tracer` | 当前底盘实际 ROS 节点名；不是可执行文件名 `tracer_base_node` |
| `cloud_node` | `/livox_lidar_publisher` | 点云发布节点 |
| `localization_node` | `/lidar_localization` | 定位节点 |
| `odom_topic` | `/odom` | `nav_msgs/msg/Odometry`，应为 `odom → base_link` |
| `cloud_topic` | `/livox/lidar` | `sensor_msgs/msg/PointCloud2`，应在 `livox_frame` |
| `pose_topic` | `/localization/pose_with_covariance` | `geometry_msgs/msg/PoseWithCovarianceStamped`，应在 `map` |
| `alignment_topic` | `/alignment_status` | `diagnostic_msgs/msg/DiagnosticArray`，用于检查 NDT 匹配健康状态 |
| `map_topic` | `/map` | `nav_msgs/msg/OccupancyGrid`，应在 `map` |
| `cmd_vel_nav_topic` / `cmd_vel_topic` | `/cmd_vel_nav` / `/cmd_vel` | 检查控制器、速度平滑器与底盘的速度发布订阅链 |
| `waypoints_file` | 环境变量 `GPSR_WAYPOINTS_FILE`，未设置时为包内 `config/waypoints.yaml` | 此参数由执行器单独声明；实车环境脚本默认指向工作空间根目录下的配置链接 |
| `dependency_timeout` | `4.0` 秒 | 每次准备执行时等待导航依赖就绪的最长时间 |
| `data_timeout` | `3.0` 秒 | 动态消息、动态 TF、生命周期响应的新鲜度上限 |
| `goal_timeout` | `180.0` 秒 | 单个航点的导航执行超时 |
| `goal_response_timeout` | `5.0` 秒 | 等待 Nav2 接受/拒绝目标的超时 |
| `cancel_timeout` | `5.0` 秒 | 等待当前 Nav2 目标取消并终止的超时 |
| `health_poll_period` | `0.5` 秒 | 导航执行过程中的健康检查间隔 |

`lifecycle_nodes` 默认要求以下节点均为 `active`：

```yaml
lifecycle_nodes:
  - /lidar_localization
  - /map_server
  - /planner_server
  - /controller_server
  - /smoother_server
  - /behavior_server
  - /bt_navigator
  - /velocity_smoother
```

当前目标接口不依赖 `/waypoint_follower`；动作链由 GPSR 执行器逐个发送。
所有超时与检查间隔参数必须大于零。执行器启动后缓存导航参数，不能依靠
`ros2 param set` 热更新这些配置；修改后重启执行器。
例如，需要单独启动执行器并调整单航点超时时：

```bash
ros2 run seu_llm navigation_executor --ros-args -p goal_timeout:=240.0
```

不要与组合 launch 已启动的执行器重复运行。当前健康检查的部分 Nav2 角色仍使用
默认节点名，例如 `/controller_server`、`/velocity_smoother`、`/bt_navigator`、
`/map_server`；更换整组命名空间需要同时适配检查逻辑及 ROS 名称映射，
不能只修改一个参数。客户端默认连接 `/gpsr/execute_actions`，修改执行器接口名时
也必须相应重映射客户端。

### 启动顺序与命令发布

1. 按[根 README](../../README.md#分步启动定位和导航)分步启动底盘、PointCloud2 雷达、定位、Nav2；已经运行的模块直接复用。
   所有终端使用一致的 ROS 域、DDS 与网络设置。确认定位后标定指令会使用的全部航点。
2. 新终端加载实车环境，启动 LLM 服务与执行器：

   ```bash
   source ~/gpsr_ros2_test/scripts/setup_robot_env.bash
   ros2 launch seu_llm navigation_planner.launch.py
   ```

   该 launch 仅启动 `/llm_service_node` 和 `/gpsr_navigation_executor`。
   也可分别运行 `ros2 run seu_llm baidu_llm_service` 与
   `ros2 run seu_llm navigation_executor`，同一节点只启动一次。
3. 客户端终端先加载同样环境，再只读检查现有导航栈：

   ```bash
   source ~/gpsr_ros2_test/scripts/setup_robot_env.bash
   ros2 run seu_llm check_navigation
   ```

   该命令输出 `state/errormsg/problems` JSON，不发目标、不激活节点，也不检查云端
   API 是否可用。LLM 与动作链执行入口的可用性由相应客户端调用检查。
4. 仅解析文本并查看动作链，不发导航目标：

   ```bash
   ros2 run seu_llm analyze_command '先去厨房，然后去客厅，最后离开'
   ```

5. 需要实际执行时运行以下命令。**这会通过 Nav2 驱动底盘移动**：

   ```bash
   ros2 run seu_llm execute_command '先去厨房，然后去客厅，最后离开'
   ```

   等价入口为 `ros2 run seu_llm analyze_command '指令' --execute`。
   输出先给出 `action_chain`，再实时给出导航反馈，最后给出
   `state/errormsg/answer` 与 `execution_results`。

实车环境脚本默认 `ROS_DOMAIN_ID=0`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、
`ROS_LOCALHOST_ONLY=0`，并加载机器人和 GPSR 工作空间、API 凭据。
如果现有机器人使用其他设置，在每个终端 source 前统一设置：

```bash
export GPSR_ROBOT_ROS_DOMAIN_ID=0
export GPSR_ROBOT_RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GPSR_ROBOT_LOCALHOST_ONLY=0
source ~/gpsr_ros2_test/scripts/setup_robot_env.bash
```

`~/gpsr_ros2_test/scripts/setup_env.bash` 默认是域 86、localhost、Fast DDS 的
隔离解析环境；与默认实车域不互通。不要在该环境下依据“节点不可用”直接判断
实车进程没有启动。两种 setup 脚本均只加载环境，不启动机器人节点。

### ROS 接口与输出格式

| 接口 | 类型与关键字段 |
| --- | --- |
| `/baidu_llm_service` | `seu_llm_interfaces/srv/SeuLlm`：请求 `task='analyze'`、`command`；响应 `state`、`errormsg`、`answer` |
| `/gpsr/execute_actions` | `seu_llm_interfaces/action/ExecuteActions`：目标 `actions`；结果 `state`、`errormsg`、`results`；反馈 `action_index/action/destination/status/distance_remaining` |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose`：目标 `pose`；使用 Nav2 状态和剩余距离反馈 |

`answer` 和执行目标 `actions` 都是 **Python 嵌套列表的字符串**，例如
`"[['move_to', 'kitchen'], ['lead_to', 'living_room'], ['leave']]"`。
保留原 LLM 服务的 `state/errormsg/answer` 格式；解析成功通常返回
`state: true`、`errormsg: success`。解析成功只代表得到动作链，
不代表动作受支持、航点已标定或导航执行成功。

执行器把每个航点转为 `PoseStamped`：`header.frame_id=map`（或配置的地图帧）、
时间戳为当前 ROS 时间、`position=(x,y,0)`、
`orientation=(0,0,sin(yaw/2),cos(yaw/2))`，通过 Nav2 Action 发送。
它不依靠发布 `/goal_pose` 话题，也不自行发布速度。
底盘移动仍由本包既有的 Nav2、速度平滑器和 `/tracer` 完成。

调试时可绕过 LLM，直接提交一条动作链；以下命令也会实际移动：

```bash
ros2 action send_goal /gpsr/execute_actions seu_llm_interfaces/action/ExecuteActions \
  "{actions: \"[['move_to', 'kitchen']]\"}" --feedback
```

该入口仍执行整条链和导航依赖检查，但不经过 `analyze_command/execute_command`
客户端，因此不自动生成它们的逐次命令日志。
执行结果 `results` 是 JSON 数组字符串，每项包含 `index/action/destination/status`，
失败项还包含 `error`。索引从 0 开始。

客户端常用选项：

| 选项 | 默认值 | 含义 |
| --- | --- | --- |
| `--timeout` | `180.0` 秒 | 等待 LLM 服务响应的总时间，与单次 HTTP 超时不同 |
| `--server-timeout` | `10.0` 秒 | 等待 LLM 服务、执行 Action 出现以及执行目标应答的时间 |
| `--navigation-timeout` | `1800.0` 秒 | 等待整条动作链完成的总时间；超时后请求取消 |
| `--log-dir` | 默认 `~/gpsr_ros2_test/log/commands` | 单次命令 JSON 日志目录 |

### 导航依赖检查与错误返回

执行前要求底盘、雷达、定位和所需 Nav2 节点可发现，所需生命周期节点为 active；
要求里程计、非空 PointCloud2、定位位姿、NDT 诊断持续更新，发布者、消息类型和
frame 与配置匹配。`/alignment_status` 中
`lidar_localization_ros2/alignment` 必须为 OK。
`/map` 必须收到非空 OccupancyGrid；静态地图不要求持续重发。
三维 `/initial_map` 点云不能替代 Nav2 的 `/map`。

还检查新鲜的 `map → odom`、`odom → base_link`、存在的
`base_link → livox_frame` 安装 TF，`/navigate_to_pose` 可用，以及
`/cmd_vel_nav → velocity_smoother → /cmd_vel → /tracer` 的发布订阅关系。
TF 发布者应保持唯一：定位负责 `map → odom`，底盘负责 `odom → base_link`，
静态安装变换负责 `base_link → livox_frame`。
每个新动作重新检查生命周期状态，导航过程中按 `health_poll_period` 持续检查；
异常会请求取消当前目标并停止后续动作。

失败时 `state=false`，`errormsg` 给出原因，可能合并多项问题。
以下为典型返回；其中具体航点、节点名或底层错误会随实际情况变化。

| 情况 | 典型 `errormsg` 或输出 | 处理 |
| --- | --- | --- |
| LLM 服务不可用 | `fail: node not working: /llm_service_node (service /baidu_llm_service unavailable in this ROS domain)` | 检查环境和 LLM 服务进程 |
| 执行器不可用 | `fail: node not working: /gpsr_navigation_executor (action /gpsr/execute_actions unavailable in this ROS domain)` | 检查执行器和 ROS 域 |
| 节点没启动或不可发现 | `fail: navigation not ready: node not working: /controller_server (not discovered)` | 按返回名称检查节点；先排除 DDS/域不一致 |
| 生命周期未激活或服务不响应 | `node not working: /planner_server (lifecycle inactive)`、`(get_state unavailable)`、`(no fresh lifecycle response)` | 检查原启动日志和生命周期管理器 |
| 动态数据停止 | `node not working: /lidar_localization (no fresh data on /localization/pose_with_covariance)` | 检查底盘/雷达数据、定位及时间戳 |
| NDT 匹配不健康 | `node not working: /lidar_localization (localization unhealthy: ...)` | 恢复可靠定位后再执行 |
| TF 缺失或过期 | `TF not working: map -> odom (unavailable)`、`(stale/invalid timestamp)` | 检查对应 TF 发布者和时钟 |
| 速度链缺少端点 | `node not working: /tracer (not subscribed to /cmd_vel)` | 检查实际节点和话题映射 |
| 动作不支持 | `fail: not supported action: grasp (index 1)` | 整链拒绝，不发送任何目标 |
| 地点不存在 | `fail: unknown waypoint: bedroom` | 添加名称/别名并标定 |
| 航点未标定 | `fail: waypoint not calibrated: kitchen` | 为该航点写入真实 `x/y/yaw` |
| 文件、别名或坐标非法 | `fail: invalid waypoint configuration: ...`、`fail: invalid waypoint pose: ...` | 修正 YAML、别名冲突或非有限数值 |
| 动作格式或参数非法 | `fail: invalid action chain`、`fail: invalid parameters: lead_to (index 0)` | 使用规定的列表字符串和地点参数 |
| 航点坐标系不一致 | `fail: waypoint frame does not match navigation map frame` | 使用当前导航地图坐标系重新标定 |
| Nav2 不可用或拒绝目标 | `node not working: /bt_navigator (action /navigate_to_pose unavailable)`、`fail: Nav2 rejected the navigation goal` | 检查 Nav2 状态及日志 |
| Nav2 执行失败 | `fail: navigation failed: kitchen (Nav2 status 6)` | 状态 6 为 aborted，检查路径、代价地图和控制器 |
| 单航点执行超时 | `fail: navigation timeout: kitchen` | 当前目标请求取消，后续动作终止 |
| 整链等待超时 | `fail: navigation execution timeout; canceled` 或 `...; cancellation unconfirmed` | 确认当前目标终止状态，检查客户端与单目标超时设置 |
| 执行器忙或取消未确认 | `fail: navigation executor busy, stopping, or previous goal cancellation unconfirmed` | 等待先前目标真正结束，再提交新链 |
| 收到取消 | `fail: canceled` | 当前目标请求取消，剩余动作停止 |
| 云端解析失败 | `state: false`、`errormsg: failure` | 查看 LLM 服务日志中的鉴权、网络、HTTP 或输出格式错误 |
| 采集航点时定位不可用 | `fail: localization/base not working: no fresh TF map -> base_link` | 恢复底盘与定位 TF 后重新采集 |

`check_navigation` 返回 JSON：成功为 `state=true, errormsg="success", problems=[]`；
失败为 `state=false, errormsg="fail: navigation not ready"`，详细原因在 `problems` 数组。
它不自动启动缺失节点，也不因节点进程存在就认定数据有效。
若导航依赖与航点同时有错，执行器会同时附带相关错误。

客户端退出码：`0` 为本次调用成功，`1` 为规划/执行返回失败或被拒绝，
`2` 为服务不可用、等待超时、异常或日志写入失败，`130` 为中断。
`check_navigation` 和 `waypoint` 工具失败时使用退出码 `2`。

### 逐次命令日志与取消注意事项

`analyze_command` 和 `execute_command` 每次运行都创建独立 JSON 文档，默认目录
`~/gpsr_ros2_test/log/commands/`，文件名形如
`command_YYYYMMDD_HHMMSS_microseconds_random.json`。记录字段为：

- `command`：原始输入字符串；`mode`：`analyze` 或 `execute`。
- `status`：本次调用最终的 `success` 或 `fail`；执行模式以整条链结果为准。
- `stdout`：客户端实时输出的完整副本，执行模式包含动作链、导航进度和最终结果。
- `started_at`、`finished_at`：北京时间；`exit_code`、`error`：退出码及失败原因。

服务不可用、拒绝、超时、异常和中断也会尝试保存日志。可用 `--log-dir` 或
`GPSR_COMMAND_LOG_DIR` 改变目录；未指定时若设置了 `ROS_LOG_DIR`，使用其父目录
下的 `commands`。日志路径提示写到 stderr；`stdout` 不包含其他服务端进程的日志、
stderr 或 ros2run 退出后打印的启动器提示。

执行客户端按 Ctrl+C 会请求取消动作链和当前 Nav2 目标。返回取消请求不等于车辆
已经停止，只有目标进入终态才能确认取消处理结束。若输出
`Nav2 cancellation unconfirmed; new executions are blocked`，执行器会阻止后续链，
直到先前目标真正终止；应检查 Nav2、速度链和实际底盘状态。
执行器只允许一条链运行，调试时不要再从 RViz 或其他客户端同时发送 Nav2 目标。

本次封装完成了代码构建及真实云端 LLM、真实 Nav2 与模拟定位/底盘的链路验证；
这些结果不代表实车定位精度或硬件运动验收。实车使用前仍需实际地图下完成航点标定，
并确保底盘 CAN、雷达和定位导航模块已经运行。已有结果见
本机 `~/gpsr_ros2_test/docs/validation/navigation_real_llm_report.json`。
