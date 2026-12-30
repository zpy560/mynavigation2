# /robot_move_state 模拟与按状态切换碰撞框

> **2026-12 合并说明**：原三脚本 `car_op_status_sim.py`＋`car_op_zones.py`＋
> `obstacle_status_translator.py` 已合并为单进程
> [collision_state_generation.py](../tools/collision_state_generation.py)，以减少实车上
> DDS participant／topic 端点数、缓解多节点激活变慢。合并后：
>
> - **不再**发布 `collision_stop_zone` / `collision_slowdown_zone` / `collision_slowdown_l1`
>   三路可视化话题（性能优先），也未再发布 `/car_op_zones/markers`。
> - 仍对外发布 `/car_op_zones/{stop,slow_l2,slow_l1}`（供展示/调试）与
>   `/collision_state`＋`/obstacle_status_int`（给规控栈与运控）。
> - 可视化改为**单话题** `/collision_monitor_boundaries`（visualization_msgs/MarkerArray），
>   一个 marker 数组承载 stop/slow_l2/slow_l1 三个线框＋标签，与官方
>   `collision_boundary_visualizer` 话题名一致，RViz 只需添加这一个显示项。
> - 内部三级边界直接在进程内计算并判定，不再经话题回环。
> 本文下述的"两个工具/两终端"历史命令仅作原理说明，实际请改用单进程入口。

用两个工具把「Manager 发移动状态」和「边界随状态变」跑通，全部只读现有设计，
不改 `nav2_collision_monitor` 源码。生产 `myworld2.yaml` 的三角色已切为订阅
`car_op_zones/stop|slow_l2|slow_l1` 动态框（见 `production-statebox-wiring.md`），
本工具是那个动态框的发布端。

| 工具 | 角色 |
|---|---|
| [collision_state_generation.py](../tools/collision_state_generation.py) | 合并：默认状态源 + 计算三级边界 + 雷达判定枚举，单进程 |

### 本地运动学细分：窄空间转向自动切圆形框

上位机 `/robot_move_state` 通常只下发「正走/倒走」，不单独报「转弯」。而窄空间转向时，
矩形碰撞框会因贴近两侧障碍提前触发避障（停车）而转不过去；圆形框更紧凑，更容易通过。

合并进程会根据**实测 `/motion_state` 的角速度 `|w_car|`** 做本地细分：命令状态仍是「正走/倒走」，
但当 `|w_car|` 超过阈值时，把碰撞框切换为**原地旋转（状态7）的圆形框**；`|w_car|` 回落后自动切回命令状态的矩形框。

- 开关/阈值（launch 参数，三个入口都支持）：`turn_w_threshold:=0.3`（默认）。
  `|w_car|` ≥ 它判定为转向并切圆；`0` 关闭该细分。
- **滞回**避免在阈值附近反复跳框：进入圆用 `turn_w_threshold`，退出用 `0.7 × 阈值`。
  （故 `turn_w_threshold:=0.0` 时完全不启用。）
- 前置：`/motion_state` 必须携带真实 `w_car`（由运控/odom_to_motion_state 提供），否则无法判旋。
- 只对行进类命令状态（1/2/3/4/5）细分；原地旋转(6)/静止(7)/暂停(8)/未知(0) 不覆盖。

边界数值一个都不在脚本里：全部 `import` [tools/gen_zones.py](../tools/gen_zones.py)，
取它的 `STATES[*]["layers"]`。设计改了，工具跟着改。

## 接口契约（V0.2 定稿）

| 项 | 值 |
|---|---|
| 话题 | `/robot_move_state`（可用 launch 的 `car_op_status_topic` 覆盖） |
| 类型 | `byd_custom_msgs/msg/RobotMoveState`（ooii: 2026-11 由 `std_msgs/msg/Int32` 迁移） |
| 发布者 | Manager / 行为解析模块（本工具在演示时代替它） |
| 订阅者 | 底盘避障节点（`car_op_zones`） |
| QoS | RELIABLE（发布端与订阅端一致） |
| 周期 | 100 ms |

`collision_state_generation.py --period` 默认 `0.1`，即文档的 100 ms。
消息字段：`Header header`、`uint8 robot_move_state`（九值 0–8）、
`uint32 change_seq`（状态切换才 +1，周期重发不变）。

## 状态映射

ooii: V0.2 九值映射到原有 9 个设计状态。设计层 `gen_zones.py` 未改动，
只改消费端映射（见 `collision_state_generation.py` 的 `MOVE_STATE_*` 常量）：

| robot_move_state | 设计状态 | key | 形状/轴 |
|---:|---|---|---|
| 0 未知 | 1 空载正走 | idle_forward | rect / v（ooii: 2026-11-17 起按原协议默认态处理） |
| 1 正走 | 1 空载正走 | idle_forward | rect / v |
| 2 倒走 | 2 空载倒走 | idle_backward | rect / v |
| 3 正走去取 | 3 正走抓料框 | grab_approach | rect / 固定 |
| 4 正走去放 | 5 搬货正走 | cargo_forward | rect / v（载货） |
| 5 行走但方向未知 | 6 静止 | stationary | circle / 固定 |
| 6 原地旋转 | 7 原地旋转 | spin_in_place | circle / w |
| 7 静止 | 6 静止 | stationary | circle / 固定 |
| 8 任务暂停 | 6 静止 | stationary | circle / 固定 |

V0.2 裁撤了负载维：只有 4（正走去放）隐含载货，按货框外缘量净空；
其余行走态按空载几何处理。5（方向未知）没有单向包络，落到静止的全向圆框，
比任一单向框都保守；8（暂停）按静止包络处理。

> TODO（ooii）：`doc/collision_zones/gen_zones.py` 已把状态 6 静止从同心圆改成微小矩形
> （净空 前 0.08 / 后 0.05 / 侧 0.05），所以上面 43/45/46 行的 shape 列和「全向圆框更保守」
> 这句待随设计定稿一起重写；本次只合默认状态值的改动，先留标记不动结论。

`/motion_state` 里的 `v_car`／`w_car` 仍用于在该状态的档位里选档（按 `|v|` 或 `|w|`）。

## 档位

带 `v`／`w` 轴的状态按 `|v_car|`（或 `|w_car|`）落入速度档（L3/L2/L1 三层净空随之变）；
轴为「固定」的状态（抓料框、静止）单档。载货与否由状态决定：只有 状态4/5（搬货走）
的边界自货框外缘量起，其余均自车体。

实车要**自动换状态/换档**，必须同时有两个输入：

- `/robot_move_state`（`RobotMoveState`，RELIABLE，100 ms）由 Manager 发布；
  没有外部发布者时，launch 里的默认状态源（合并脚本 `--mode hold`）固定发
  `car_op_status_value`（默认 1 正走；外部发布者出现时自动让位）。
- `/motion_state`（`byd_custom_msgs/MotionState`）由运控/底盘发布，`v_car`/`w_car`
  决定档位；合并脚本以 BEST_EFFORT（SensorDataQoS）订阅，兼容运控的
  BEST_EFFORT 与仿真的 RELIABLE 发布端。没有它时 `v=w=0`，永远第 0 档。

两个输入都缺时，框会一直停在 launch 默认状态（1 正走 / 第0档），启动日志会提示未收到
`/motion_state`。验证：`ros2 topic info /robot_move_state -v`、
`ros2 topic echo /motion_state --once`。

## 跑起来

两个工作空间不要叠加加载；本工具在 `nav2_ws` 里。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

两个终端：

```bash
# 终端 1：合并进程（默认状态源 + 三级边界 + Enum 判定）
# 仿真车体用 sim；实车用 real（缺省即 real）
ros2 run nav2_collision_monitor collision_state_generation.py --profile sim \
  --mode cycle --hold 3.0 --mock-motion
```

`--mock-motion` 会一并模拟 `/motion_state`，所以脱离整车也能跑。
要接真实底盘就去掉它，改订阅真实的 `/motion_state`；要关闭默认源只用外部 `/robot_move_state`，
加 `--no-sim-source`。

### 尺寸档：仿真 / 实车

`collision_state_generation.py --profile sim|real`，默认 `real`（漏传时按更保守的实车尺寸）：

| 档位 | 车体外廓 | 空载 tier0 L3 前/后/侧 | 静止 L3 半径 |
|---|---|---|---|
| `sim` | 0.52 × 0.36 m（diffbot） | 0.56 / 0.41 / 0.28 | 0.35 |
| `real` | 1.2 × 0.8 m（footprint） | 0.90 / 0.60 / 0.50 | 0.75 |

两档的**净空值相同**，边界 = 车体外缘 + 原设计净空，所以实车框整体更大。
净空表分别为 `spec_table.md`（sim）与 `spec_table_real.md`（real）。
launch 已固定：`myworld_bringup/entry.launch.py` 传 `--profile sim`，
`regulated_modules.launch.py` 传 `--profile real`。

只想看一个状态（`--value` 取 `robot_move_state` 0–8）：
- `--value 1` = 正走
- `--value 2` = 倒走
- `--value 6` = 原地旋转
- `--value 7` = 静止（launch 默认）

```bash
ros2 run nav2_collision_monitor collision_state_generation.py --mode hold --value 6 \
  --mock-motion --mock-w 1.2
```

跑固定序列（CSV：`robot_move_state,保持秒数`，取值 0–8）：

```bash
printf '0,2\n3,2\n6,3\n7,3\n' > /tmp/sched.csv
ros2 run nav2_collision_monitor collision_state_generation.py --mode script --file /tmp/sched.csv --mock-motion
```

## 边界话题 vs 真的会停

合并进程默认对外发布 `car_op_zones/{stop,slow_l2,slow_l1}` 三级边界（TRANSIENT_LOCAL），
供 demo YAML 的真实 `collision_monitor` 消费；可视化用单话题
`/collision_monitor_boundaries`（MarkerArray，TRANSIENT_LOCAL），一个数组承载
stop/slow_l2/slow_l1 三个线框＋标签，RViz 只需添加这一个显示项（与官方
`collision_boundary_visualizer` 的话题名一致，但不再需要单独跑那个 C++ 节点）。
旧的可视化三话题 `collision_stop_zone` 等与 `/car_op_zones/markers` 已取消。

**真的会停**（合并进程发框 + demo YAML 的 C++ `collision_monitor`）：
`nav2_collision_monitor/params/car_op_zones_demo.yaml` 单独给一个 `collision_monitor`，
`PolygonStopL3` 用 `type: "polygon"` + `polygon_sub_topic` 订阅 `car_op_zones/stop`，
所以在 RViz 看到框的同时，碰撞判定用的就是同一个框。

```bash
ros2 run nav2_collision_monitor collision_monitor --ros-args \
  --params-file $(ros2 pkg prefix nav2_collision_monitor)/share/nav2_collision_monitor/params/car_op_zones_demo.yaml \
  -r __node:=collision_monitor_demo
```

它是**生命周期节点**，起来后还要手动 configure + activate，否则不建订阅：

```bash
ros2 lifecycle set /collision_monitor_demo configure
ros2 lifecycle set /collision_monitor_demo activate
```

它还有个坑：只有 `cmd_vel` 有流入时才会跑周期并重发框。空转的话看不到任何输出，
需要给点速度：

```bash
ros2 topic pub -r 20 /cmd_vel_collision_in geometry_msgs/msg/Twist \
  "{linear: {x: 0.4}, angular: {z: 0.0}}"
```

安全性：demo YAML 的 `cmd_vel_out_topic` 是 `cmd_vel_car_op_demo`，
**不接 `cmd_vel`**，避免演示时误驱动实车。要真接入速度链须自己改这一行，
并先确认没有第二个节点也在发 `cmd_vel`。

## 翻译成 regulated／运控枚举

上面两条路径（看得见 / demo 里真会停）都还是让 `collision_monitor` 自己截速度。
正式方向相反：**避障只发状态，减速／停车由真实运控模块执行**。合并进程内置枚举输出就是这段接口：

| 项 | 主接口（regulated） | 兼容接口（原运控） |
|---|---|---|
| 话题 | `/collision_state` | `/obstacle_status_int` |
| 类型 | `std_msgs/msg/UInt8` | `std_msgs/msg/Int32` |
| 发布者 | 避障（本工具） | 避障（本工具） |
| 订阅者 | `regulated_navigator` / `controller_server` / `velocity_smoother` | 运控 |
| 周期 | 默认 25 Hz；SLOWDOWN 40 Hz；STOP 80 Hz | 同左 |
| QoS | RELIABLE，depth 10 | 同左 |

主接口与 `nav2_util::CollisionState` 对齐：regulated 的订阅端是
BEST_EFFORT + VOLATILE depth 1，RELIABLE 发布端对它兼容；`collision_state_timeout`
为 0.5 s，超时后 regulated 按 0（停车）处理。兼容接口用 `--legacy-status-topic ''`
可关闭。

| 枚举 | 含义 | regulated 行为 | 触发条件 |
|---:|---|---|---|
| 0 | ERROR | 停车 | 雷达断流超过 `--scan-timeout`，或动态框缺失／超过 `--zone-timeout` |
| 1 | STOP | 停车 | 落点在 `car_op_zones/stop` 内 |
| 2 | SLOWDOWN | 限速到任务速度 35% | 落点在 `car_op_zones/slow_l2` 内 |
| 3 | WARNING | 限速到任务速度 65% | 落点在 `car_op_zones/slow_l1` 内 |
| 4 | CLEAR | 不限制 | 三级框内都没有落点 |

`enable_collision_state:=true`（entry 默认，fixed_path 生效）时，regulated 会真正
按枚举减速／停车——即仿真里现在能直接看到避障动作。只想验证协议、不想改变
仿真行为时，传 `enable_collision_state:=false`。

优先级 L3 > L2 > L1；每级至少 `--min-points`（默认 3）个落点才算命中。
枚举变化时立即补发一帧，其余按当前档位的固定周期发布（`timer_period_ns` 随枚举切换，
不靠 10 ms 轮询判 due——那样实测只有约 22 Hz）。

翻译器**不依赖** `collision_monitor`：CM 的状态是边沿触发的，启动时给不出 CLEAR，
也没法按 25/40/80 Hz 主动上报。它自己订阅 `/scan` 和三个动态框，用 TF 把每条
LaserScan 的落点按**该帧自己的时间戳**投到 `base_link`，再做点在多边形内判断。

实车 2D 雷达会扫到自己的车体、支架和另一颗雷达；这些点按定义就落在 L3 停止框内
（L3 = 车体外缘 + 净空），单帧噪点即可让枚举在 4/CLEAR 与 1/STOP 之间反复跳。
翻译器默认按 `--profile`（sim 0.52×0.36 m / real 1.2×0.8 m）把投影后位于车体
矩形（外扩 `--body-margin`，默认 0.05 m）内的点丢掉，再做三级判定；可传
`--no-body-filter` 关闭。注意 `collision_monitor` 的 `scan_blind_zone` 剔除区
只作用于速度门，翻译器不订阅它，开不开都不影响枚举。

合并进程不提供 cmd 透传：它只发枚举，**不发布 `/cmd_vel`**，减速／停车一律由下游按枚举执行
（原 translator 的 `--passthrough`/`--cmd-*` 透传路径在合并时移除，速度链由独立的
`use_collision_velocity_gate` 管理）。

### 实车：obstacle_status.launch.py（独立入口，与规控解耦）

自 2026-12 起检测状态链从 `regulated_modules.launch.py` 拆出：规控 launch 不再启动
`collision_state_generation`，其 `use_collision_monitor` 参数已移除。实车固定路径与
检测链**各自启动**：

```bash
# 规控（不再带任何状态链开关）
ros2 launch nav2_regulated_modules regulated_modules.launch.py \
  operation_mode:=fixed_path use_sim_time:=false \
  use_collision_velocity_gate:=false

# 避障检测模块：独立 launch，默认即启动整链
ros2 launch nav2_collision_monitor obstacle_status.launch.py \
  use_sim_time:=false scan_topic:=/c200_lidar_node/scan
```

- `use_collision_monitor`（本 launch 默认 **true**）是**碰撞检测模块总开关**，
  传 false 可让 launch 进程保留但整链关闭；启动才生成合并的
  `collision_state_generation`（默认源 + 三级边界 + 枚举判定）。
- `use_obstacle_status`（默认 true）只控制枚举输出：开启时进程发布 `/collision_state` 等；
  传 false 只保留动态框和默认源，不发布枚举话题。
- `arc_bulge`（默认 **0.1**）：矩形避障框**前/后两条直边改为外凸圆弧**的弓高（矢高，米），
  即“弧度”调节量：值越大越凸、四角内收越多、面积越小。弧顶仍贴原 F/B 边界（净空承诺
  不变、只削角不扩张），两侧边保持直线；-1 用尺寸档默认（sim/real 均 0.10），
  传 0 关闭弧边回退直角（或配合 `corner_radius` 用旧四角倒圆）。屏蔽方向（状态 8/9）
  压平侧弧顶仍为 0，语义不变。**车体回波屏蔽框共用同一值**（弧顶贴“车缘+margin”）；
  注意弧外角区不再滤除自身回波——车体角部有强反射物（支架、雷达座）时误触发风险升高，
  必要时调小或传 0。发布多边形与雷达点判定共用同一顶点集
  （`gen_zones.arc_end_rect_pts`），转弯圆框不受影响。
- `use_collision_velocity_gate`（默认 false）是独立的 Nav2 `collision_monitor` **速度门**开关。
  状态模块不改速度；需要 CM 截速度时才开它。两个都开会让 CM 和 regulated 的
  `collision_state` 门控同时作用，默认只选一个。
- 两种都开时，CM 的 `velocity_polygon` 与合并进程的 `car_op_zones/{stop,slow_l2,slow_l1}`
  是不同话题集合，互不冲突；合并进程不再发布 `collision_stop_zone` 等可视化话题。
- 模块**只发状态、不改速度**：合并进程不发布 `/cmd_vel`，减速/停车由运控按
  `/obstacle_status_int` 执行。
- 默认状态源带 `--yield-to-other-publishers`；现场有自己的 `/robot_move_state` 时会自动让位。
  没有状态源时传 `use_car_op_status_sim:=false`（对应合并进程 `--no-sim-source`）。
- 前置条件：`base_link→<scan frame>` 静态 TF 必须存在，否则翻译器一直发 0（ERROR）。
- 可视化：三级边界与车体回波屏蔽框同走 `/collision_monitor_boundaries`（MarkerArray），
  屏蔽框为蓝色线框 + `SHIELD` 标签（namespace `collision_monitor_body_shield`），
  开启 `--no-body-filter` 时不显示；`unified.rviz` 已带 “Collision zones” 显示项。
- `shield_bulge`（默认 -1）：车体回波屏蔽框与避障边界同款**前后弧头**形状（弧顶贴
  `车缘+margin` 边界，只削角不扩张），-1 跟随 `arc_bulge`/尺寸档默认，0 回退轴对齐
  矩形。注意：弧外角区不再滤除自身回波——若实车车体角部有强反射（支架、雷达座），
  角部回波可能进入 STOP 框造成误触发，此时应调小 `shield_bulge` 或传 0。

速度门和状态模块的输入相近（雷达 + 碰撞框），输出不同：前者直接改速度；
后者输出固定频率的枚举。速度门的状态边沿触发，不能当枚举/心跳用。

### 随 entry.launch 一起起

```bash
ros2 launch myworld_bringup entry.launch.py \
  operation_mode:=fixed_path use_collision_monitor:=true
```

`use_collision_monitor` 是碰撞检测模块的总开关（entry 里默认 false）：entry 通过 include
复用 `launch/obstacle_status.launch.py`（sim 尺寸档、`/scan`），传 true 时启动合并的
`collision_state_generation`（默认源 + 三级边界 + 枚举）。`use_obstacle_status` 默认 true，
只控制是否对外输出枚举；传 false 时保留动态框和默认源，但不发布枚举（对应
`--no-status-out`）。模块**不改速度**；原来 Nav2 `collision_monitor` 的速度门拆成独立开关
`use_collision_velocity_gate`（默认 false），确有需要时才开。

合并进程的默认源持有 `car_op_status_value`（ooii: 默认 1，空载正走），所以启动后就有
状态 1 的边界框。这个默认源带 `--yield-to-other-publishers`：

- 窗口 4 再起状态源时，它检测到 `/robot_move_state` 有第二个发布者，自动暂停；
- 窗口 4 退出后，它恢复发布默认状态 1（正走）。

所以“默认框 → 命令切换成别的状态框”仍是同一个状态话题在换值，不会两套框打架：

```bash
ros2 run nav2_collision_monitor collision_state_generation.py --mode cycle --hold 6
```

如果外部状态源是别的进程/节点，效果相同——默认源只看话题上是否出现第二个发布者。
需要纯外部源时给合并进程加 `--no-sim-source`（对应 `use_car_op_status_sim:=false`）。
单窗口固定状态仍可用 `car_op_status_value:=0..8`。

### TF 前置条件

`/scan` 和 `/odometry` 用墙钟，Gazebo 的 `odom→base_footprint` 原来用仿真钟，
直接按 scan 时间戳查 TF 会外推失败。`entry.launch.py` 的墙钟模式因此改为：

```text
gazebo_tf_bridge_raw → /tf_raw → tf_wallclock_reframe.py → /tf
```

`tf_wallclock_reframe.py` 把所有变换的时间戳改写成墙钟，并把子帧
`base_footprint` 改名为 `base_link`（entry 的 URDF 已经把 `base_joint` 翻成
`base_link→base_footprint`，不改名会形成同名父子环）。`base_link→base_scan`
与 `map→odom` 都是 `/tf_static`，静态变换对任意时间戳有效，翻译器只订阅
`/tf_static`，不用承受约 50 Hz 的 `/tf` 回调。

### 单独跑

```bash
ros2 run nav2_collision_monitor collision_state_generation.py \
  --scan-topic /scan \
  --frame-id base_link \
  --status-topic /collision_state --status-type uint8 \
  --legacy-status-topic /obstacle_status_int
```

`--status-topic`／`--status-type` 默认就是 `/collision_state` + `uint8`，上面的
写法只是显式列出。只发原运控接口时传
`--status-topic /obstacle_status_int --status-type int32 --legacy-status-topic ''`。

注意不要和 `collision_action_test.py` 同时起：它也发布 `/collision_state`，
该工具会检查该话题必须恰好 1 个发布者。

`ros2 run ... --ros-args -p use_sim_time:=true` 也可用：脚本用 `parse_known_args`
接收 launch 追加的 `--ros-args`，不会被 argparse 拒掉。

### 已实测

在 `myworld2` 里用 Gazebo 生成/删除方块，逐级退开：

| 场景 | 枚举 | 实测频率 |
|---|---:|---:|
| 方框在停止框内 | 1 | 80.008 Hz |
| 退到减速框 | 2 | 40.001 Hz |
| 退到预警框 | 3 | 24.995 Hz |
| 退到 2.3 m 外 | 4 | 25.006 Hz |
| 杀掉 `cloud 状态链` | 0 | —（框超时） |
| 重启 `状态链` | 4 | 24.999 Hz |

合并进程不发布 `/cmd_vel`，有限速/停车需求由运控按 `/obstacle_status_int` 执行；
launch 里默认也不启动独立的速度门，`/cmd_vel` 由 `velocity_smoother` 单独发布。

### 用 Cartographer 做定位（窗口 2）

entry 默认认为外部定位（Cartographer）负责 `map→base_link`：不启动 Gazebo TF
桥／reframe，也不发静态 `map_odom_anchor`，只保留 `base_link→base_scan`、
`base_link→base_footprint` 等固定变换。本车 Cartographer 直接发
`map→base_link`（没有独立的 `odom` 帧），导航参数里的 `odom_frame_id`
已被适配成 `map`。

正常启动不需要额外参数：

```bash
ros2 launch myworld_bringup entry.launch.py \
  operation_mode:=fixed_path use_collision_monitor:=true
```

只有完全不用外部定位、想让 entry 自己用 Gazebo 里程计凑出定位时才传
`use_external_localization:=false`。

窗口 2 不要用整份 `cartographer.launch.py`：它自带的 `robot_state_publisher`
发 `base_footprint→base_link`，和 entry 的 `base_link→base_footprint` 反向成环；
两个 `static_transform_publisher` 也和 entry 的 `base_scan` 重复。只起节点即可：

```bash
source /home/forlinx/lidar_slam/colcon_ws/install/setup.bash
ros2 run cartographer_ros cartographer_node --ros-args \
  --params-file /home/forlinx/lidar_slam/colcon_ws/install/cartographer_ros/share/cartographer_ros/configuration_files/cartographer.yaml \
  -r scan:=/scan -r /odometry:=/odometry
```

它自带 `/initialpose` 订阅，窗口 1 RViz 的 **2D Pose Estimate** 可以直接用。
实测：`map→base_link` 由 Cartographer 发布且时间戳为墙钟，`/tf_static` 里
只有 entry 的 `base_link→base_scan` 等固定边，翻译器仍保持 CLEAR 25 Hz，
`/initialpose` 会触发 `HandleInitialPose SetInitialPose ok!`。
窗口 3 的 `NavigationService` 目标可被接受，小车起步并前进 0.101 m（进度 1.37%），
取消后速度归零、状态回到 CLEAR。

## 为什么 demo YAML 必须单独一份

`velocity_polygon` 现在是主配置的默认模式（`myworld2.yaml`、`regulated_modules.yaml`），
原 `*_vp.yaml` 对比配置已删除。
`VelocityPolygon::getParameters` 固定传 `use_dynamic_sub_topic=false`
（`velocity_polygon.cpp:47`），所以 **velocity_polygon 无法订阅 `polygon_sub_topic`**，
只能按速度档自己切。要按外部状态整帧换框，只能用 `type: "polygon"`（示例见
`params/car_op_zones_demo.yaml`）。

另外 `Polygon::dynamicParametersCallback` 只接受 `enabled`（bool），
运行中改不了顶点 —— 所以换框只能靠重发整帧，不能靠改参数。

## 自检（gen_zones 几何一致性）

边界顶点与净空都源自 `tools/gen_zones.py`（与合并脚本同目录），它自带自检：

```bash
python3 /home/test/nav2_ws/src/mynavigation2/nav2_collision_monitor/tools/gen_zones.py
```

不启动 ROS，只做两件事：

1. 逐点核对 9 状态 × 各档 × 3 层的顶点与 `gen_zones` 的 `layers` 一致
2. 逐格核对 `gen_zones` 的净空与对应档位的 `spec_table*.md` 一致

任一处漂移都会 assert 失败并返回非零。改完设计后先跑这个再跑仿真。

> 注：`self_check()`（自检）和全部 SVG 画图代码当前包在 `if False:` 内保留（暂不使用）。
> 需重新启用自检/画图时，把该处 `if False:` 改回 `if True:` 即可。
