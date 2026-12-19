# RC2027 考核工程报告

> 考核方向：**方向 A（3D 激光雷达 / 迷宫）**
> 环境：Ubuntu 22.04 · ROS 2 Humble · Gazebo Classic 11 · RTAB-Map 0.23
> 工作空间：`~/src/rc2027_exam`（现场评测时将整个工作空间重命名为 `<姓名>_lidar/` 并置于考核机 `rc2027_exam/` 目录下，完整保留 `src/` `docs/` `REPORT.md`；地图资产 `maps/` 位于 `src/rc2027_exam/maps/`）

---

## 1. 考核方向、ROS 2 包结构与复现命令

### 1.1 考核方向与完成情况

选择方向 A 的 **3D 多线雷达方案**（3D 方案评价高于 2D）。四项目标均已完成：

| 目标 | 状态 | 关键产物 / 证据 |
|---|---|---|
| ① 自建 16 线 3D 雷达并挂载 `exam_lidar_mount` | ✅ | `urdf/modules/lidar_module.urdf.xml`，`/exam/lidar/points` + `/exam/scan` 实测 ~8.9 Hz |
| ② 操车遍历全迷宫建图（含闭环与 3 处死胡同） | ✅ | `maps/maze.yaml` + `maze.pgm` + `maze.pcd` + `maze.db`（289 节点） |
| ③ 无真值定位 + 订阅目标自主导航 + 断流急停 | ✅ | `map→exam_odom` 非零变换；`/exam/localization/pose` 20 Hz；导航 `navigating→completed` + `/exam/nav/arrived` |
| ④ RViz2 展示与答辩 | ✅ | 见第 3 节截图与第 4 节算法讲解 |

### 1.2 功能包目录结构与职责

```
<姓名_方向>/                         # 工作空间根（现场评测时置于考核机 rc2027_exam/ 下）
├── src/
│   └── rc2027_exam/                 # 完整 ROS 2 功能包
│       ├── package.xml / setup.py / setup.cfg / resource/
│       ├── launch/
│       │   ├── exam_sim.launch.py              # 仿真世界（考核方提供，未改动）
│       │   ├── student_lidar_slam.launch.py    # 【自研】建图 / 定位双模式
│       │   ├── student_lidar_nav.launch.py     # 【自研】导航节点启动
│       │   └── view_map.launch.py              # 【自研】离线地图回放
│       ├── rc2027_exam/
│       │   ├── student_localization_bridge.py  # 【自研】定位桥接：TF→/exam/localization/pose
│       │   ├── student_lidar_mission.py        # 【自研】DWA 目标导航 + 安全监控
│       │   ├── maze_geometry.py                # 迷宫图 / 四元数工具（辅助）
│       │   └── ros_contract.py                 # 话题名 / QoS / status 常量（辅助）
│       ├── config/maze_spec.yaml               # 迷宫规格（考核方提供）
│       ├── urdf/modules/lidar_module.urdf.xml  # 【自研】3D 雷达 link + Gazebo sensor
│       ├── worlds/ / models/                   # 仿真世界与模型
│       ├── lidar_rviz.rviz                     # 雷达可视化配置
│       └── maps/                               # 地图资产（方向 A）
│           ├── maze.yaml / maze.pgm            # 2D 占据栅格
│           ├── maze.pcd                        # 3D 点云地图（RTAB-Map 导出）
│           └── maze.db                         # RTAB-Map 数据库（位姿图 / 节点 / 约束，Git LFS）
├── docs/                                       # 本报告截图
└── REPORT.md                                   # 本文件
```

**新增依赖**（系统已装，无需 pip）：`ros-humble-rtabmap-slam`（注意 Humble 新版把 `rtabmap` 节点从元包 `rtabmap_ros` 拆到了 `rtabmap_slam`）、`ros-humble-nav2-map-server`、`numpy`。

### 1.3 一键构建 / 启动 / 展示命令

```bash
# ---- 构建（每个新终端先 source）----
source /opt/ros/humble/setup.bash
cd ~/src/rc2027_exam && colcon build --symlink-install --packages-select rc2027_exam
source install/setup.bash

# ---- 终端1：仿真世界（Gazebo + RViz）----
ros2 launch rc2027_exam exam_sim.launch.py \
    track:=lidar sensor_profile:=student lidar_dim:=3d lidar_type:=cpu gui:=true rviz:=true

# ---- 终端2：建图（slam 模式，边开边建）----
ros2 launch rc2027_exam student_lidar_slam.launch.py \
    mode:=slam database_path:=/home/zxh/src/rc2027_exam/src/rc2027_exam/maps/maze.db

# ---- 终端3：键盘遥控，开遍全迷宫 ----
ros2 run rc2027_exam exam_teleop     # W/S 前后, A/D 转向, 空格停车, Q 退出

# ---- 保存 2D 地图（建图节点运行时另开终端）----
ros2 run nav2_map_server map_saver_cli -t /map -f ~/src/rc2027_exam/src/rc2027_exam/maps/maze

# ---- 终端2 改为：定位（localization 模式，加载已建地图）----
ros2 launch rc2027_exam student_lidar_slam.launch.py \
    mode:=localization database_path:=/home/zxh/src/rc2027_exam/src/rc2027_exam/maps/maze.db

# ---- 终端4：导航节点 ----
ros2 launch rc2027_exam student_lidar_nav.launch.py

# ---- 发布导航目标（map 系，需匹配 TRANSIENT_LOCAL QoS）----
ros2 topic pub --once --qos-durability transient_local /exam/mission/goal \
    geometry_msgs/msg/PoseStamped \
    '{header: {frame_id: map}, pose: {position: {x: 3.93, y: -1.08, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}'

# ---- 离线回放地图（可选）----
ros2 launch rc2027_exam view_map.launch.py \
    map:=/home/zxh/src/rc2027_exam/src/rc2027_exam/maps/maze.yaml pcd:=/home/zxh/src/rc2027_exam/src/rc2027_exam/maps/maze.pcd
```

> **操作纪律**：`teleop:=true` 依赖 xterm，本环境未装，改为独立终端运行 `exam_teleop`；每个launch 终端只负责启动+看日志，`pub`/`echo` 一律另开终端，避免误 Ctrl+C 停掉节点。

### 1.4 独立工作量说明

| 类别 | 内容 |
|---|---|
| **开源复用** | RTAB-Map（SLAM 建图 / 定位 / 位姿图优化）、Gazebo `libgazebo_ros_ray_sensor.so`（雷达仿真）、`nav2_map_server map_saver_cli`（栅格保存）、`exam_sim.launch.py` / `maze_spec.yaml` / 迷宫几何与接口常量（考核方提供） |
| **本人自研** | 3D 雷达 URDF（16 线 / 1024 采样 / 噪声模型）；双模式 SLAM launch（建图↔定位一键切换）；定位桥接节点（TF→`/exam/localization/pose` 20 Hz + 轨迹）；DWA 目标导航节点（矩形间隙打分 + 前向预检 + 脱困 + 断流急停）；全流程参数调优与排错（第 4 节） |

---

## 2. 传感器安装位置与相对车体外参确定

### 2.1 外参表

雷达 link `exam_lidar_link` 通过固定关节 `exam_lidar_link_joint` 挂在挂点 `exam_lidar_mount` 上；挂点本身由平台固定在 `exam_base_footprint`。

| 传感器 Link | 相对 `exam_base_footprint` xyz (m) | 相对 `exam_base_footprint` rpy (°) | 相对 `exam_base_link` xyz (m) | 相对挂点 xyz/rpy |
|---|---|---|---|---|
| `exam_lidar_link` | (-0.02, 0, 0.225) | (0, 0, 0) | (-0.02, 0, 0.075) | xyz=(0,0,0), rpy=(0,0,0) |

说明：任务材料给定挂点相对 `exam_base_footprint` 为 `(-0.02, 0, 0.225)`；雷达 link 相对挂点原点为零偏移，因此雷达最终外参等于挂点外参。`exam_base_footprint` 与 `exam_base_link` 之间是平台定义的 z 向 0.15 m 关系，故相对 `exam_base_link` 为 `(-0.02, 0, 0.075)`。

### 2.2 安装选位依据

- **高度 z=0.225 m**：高于车体顶面，避开底盘与地面回波自遮挡，获得开阔的水平视野；略低于常见遮挡物上沿，便于在迷宫墙体内建出稳定几何。
- **前后偏移 x=-0.02 m**：雷达几何中心接近车体几何中心稍靠后，使点云坐标与 `base_footprint` 里程计中心近似对齐，简化 TF 变换与碰撞框计算（导航中 `scan_offset_x=-0.02` 与此一致）。
- **rpy 全 0**：水平安装，不需要俯仰/横滚补偿；16 线垂直视场 ±15° 对称覆盖，正对前方无需额外倾角。
- **雷达规格**：10 Hz 更新、水平 1024 采样 / 360°、垂直 16 线 / ±15°、量程 0.12–30 m，加入 σ=0.01 m 高斯噪声模拟真实测距。

### 2.3 仿真外参验证

完整 TF 链：`map → exam_odom → exam_base_footprint → exam_base_link → exam_lidar_mount → exam_lidar_link`。

- 用 `ros2 run tf2_ros tf2_echo exam_base_footprint exam_lidar_link` 核对平移确为 (-0.02, 0, 0.225)。
- RViz 中把 Fixed Frame 设为 `exam_base_footprint`，叠加机器人模型与 `/exam/lidar/points`，点云中心与车体几何中心对齐、无系统性偏移，说明外参正确。
- 注意：切换 Fixed Frame（如 `exam_odom`→`map`）造成的显示高度变化是观察基准变化，不等于雷达安装位置被改动。

### 2.4 实车迁移思路

换到真实小车时：① 用卷尺/工装测量雷达几何中心相对车体基准面的 xyz，作为初值写入 URDF；② 以激光点云在已知直角墙角/标定板上的交点拟合，反解水平平移与偏航角（最小二乘），用标定板倾角标定俯仰/横滚；③ 与 IMU 重力方向对齐校验横滚俯仰；④ 在 RViz 叠加实车点云与模型，直线走廊应呈单条直线、墙角应正交，反复微调至无重影/错位。

---

## 3. 操车建图 / 定位导航实操与 RViz2 展示

### 3.1 操车建图过程

1. **启动**：终端1 起仿真（`gui:=true rviz:=true`），终端2 以 `mode:=slam` 起 RTAB-Map，终端3 起 `exam_teleop`。
2. **遍历**：用 W/A/D 手动遥控，**走慢、每条通道都进、3 处死胡同开到尽头再倒出（S）**，闭环区域走成圈回到起点附近。遥控是"死人开关"——按键仅生效 0.25 s，需连续敲 W 车才持续走，松手即停，正好便于拐角观察。
3. **观察**：RViz 中 Fixed Frame 选 `map`，添加 `/map`（占据栅格）与 `/exam/lidar/points`（点云），可见轨迹逐渐连成地图、重访地点轨迹重叠（回环）。
4. **判据**：TF `tf2_echo map exam_odom` 从单位阵变为非零平移；RTAB-Map 日志 `local map` 节点数持续增长（最终 289 节点）。
5. **保存**：`map_saver_cli` 导出 `maze.pgm`/`maze.yaml`；建图节点 Ctrl+C 正常退出写出 `maze.db`；Database Viewer `File→Export 3D Clouds`（不勾 From RGB-D images，勾 Binary / Assemble / Regenerate）导出 `maze.pcd`。

### 3.2 RViz2 成果截图

**图 1 — 全迷宫建图成果**（`docs/rviz_mapping_result.png`）

![全迷宫建图成果](docs/rviz_mapping_result.png)

讲解要点：彩色线条是 RTAB-Map 优化后的运动轨迹（颜色随时间变化），白色密集点是 3D 激光点云构建的墙体；可见迷宫主通道、分支与闭环区域均被覆盖，右下角红框为小车当前位置。这是"操车遍历全迷宫"的直接证据（非伪造地图）。

**图 2 — 定位模式节点数**（`docs/rtabmap_localization_log.png`）

![定位模式日志](docs/rtabmap_localization_log.png)

讲解要点：`mode:=localization` 加载 `maze.db` 后，`local map=289, WM=289` 表明已建地图完整载入，RTAB-Map 进入定位状态并持续输出 `map→exam_odom`。

**现场演示动线**：仿真 + 定位 + 导航节点齐开 → RViz 固定 `map` 显示建图成果与小车轨迹 → 用命令行发布一个 map 系目标 → 观察 `/exam/mission/status` 从 `waiting_goal → navigating → completed` → `/exam/nav/arrived` 变 `true`。

---

## 4. 开源算法、核心参数调整与排错复盘

### 4.1 开源算法与节点通信拓扑

| 模块 | 开源算法或功能包 | 版本或来源 | 输入/输出话题 | 职责与局限性 |
|---|---|---|---|---|
| 雷达仿真 | Gazebo `libgazebo_ros_ray_sensor` | Gazebo Classic 11 | 出 `/exam/lidar/points`, `/exam/scan` | GPU/CPU 射线生成 16 线点云与 2D 扫描；纯仿真，需实车替换 |
| SLAM 建图/定位 | RTAB-Map (`rtabmap_slam` 的 `rtabmap` 节点) | 0.23.14 | 入 `/exam/lidar/points`, odom；出 `/map`, `/exam/map_cloud`, `map→exam_odom` | 位姿图 + 回环 + 图优化；无图像时视觉词袋回环关闭，改用 ICP 几何配准 |
| 定位桥接（自研） | TF2 listener | rclpy | 入 TF `map→exam_base_footprint`；出 `/exam/localization/pose` (20Hz), `/path` | 把 RTAB-Map 的 TF 转成考核要求的 map 系定位话题；TF 断流即停发 |
| 全局建图地图 | OccupancyGrid | RTAB-Map | `/map` (TRANSIENT_LOCAL) | 供 RViz 展示与定位；未知/占用格不可通行 |
| 目标导航（自研） | DWA 动态窗口法 | 自研 rclpy | 入 `/exam/mission/goal`, `/exam/localization/pose`, `/exam/scan`；出 `cmd_vel_unstamped`, `/exam/nav/arrived`, `/exam/mission/status` | 采样短时轨迹避障 + 到达判定；**局部规划**，复杂死角可能需脱困 |
| 地图保存 | `nav2_map_server map_saver_cli` | ROS Humble | 入 `/map`；出 `maze.pgm/yaml` | 标准栅格落盘 |
| 路径规划（早期探索版） | BFS 最短路 + 奇数度配对 + Hierholzer 欧拉回路 | 自研 | 迷宫图 `cell_graph` | 覆盖全通道的闭环遍历；用于探索建图，非目标导航 |

**通信拓扑要点**：速度仅导航节点单一发布到 `/exam/drive_controller/cmd_vel_unstamped`；定位由桥接节点统一发布 `/exam/localization/pose`（20 Hz ≥ 要求的 10 Hz）；所有节点 `use_sim_time:=true`。

### 4.2 核心参数调整明细（6 项）

| 参数全称 | 默认/初值 | 最终取值 | 调参原因 | 调参前后实测对比 |
|---|---|---|---|---|
| `rtabmap` 节点所在包 | `rtabmap_ros`（元包，无可执行文件） | `rtabmap_slam` | Humble 新版把节点拆包，`rtabmap_ros` 只剩元包，launch 报 `libexec 目录不存在` | 改包名前 launch 直接抛异常；改名后节点正常启动、输出 SLAM 日志 |
| `Mem/IncrementalMemory` | Python bool `True/False` | 字符串 `'true'/'false'` | RTAB-Map 核心参数（带 `/`）必须传 string，bool 触发 `invalid type: Wrong type` 崩溃 | 改前节点启动即崩、Ubuntu 弹"程序意外停止"；改后进入 `SLAM mode` / `Localization mode` |
| `subscribe_scan_cloud` / `visual_odometry` | 默认 | `True` / `False` | 纯 3D 雷达方案：订阅 `/exam/lidar/points`，关闭视觉里程计；RTAB-Map 自动设 `Reg/Strategy=1 (ICP)` | 日志确认 `subscribed to /exam/lidar/points`，无图像依赖 |
| `front_stop_distance`（导航前向硬刹车阈值） | 0.48 m | 0.30 m（DWA 全权决策，去掉一票否决） | 0.48 太保守，迷宫常见前方 0.48 m 有墙 → 一直 `blocked_by_obstacle` 原地打转 | 改前状态在 `no_safe_command`/`blocked` 反复、位移≈0；改后 `navigating`、位移 0.85 m |
| DWA 速度采样集合 | 仅正向 5 档 | 加倒车档 + 线速度 5 档 × 角速度 7 档 | 贴墙/死角时正向全被判碰撞 → 无解；倒车提供脱困自由度 | 加倒车后可从墙边退出；35 组采样使代价择优更细 |
| `scan_points` 近场点过滤 | 无（含体内自反射点） | 剔除落在车体矩形内的近点 | 雷达近场噪点落在车体内部 → 起点即判碰撞 → 所有轨迹剔除 → `no_safe_command` | 过滤后起点不再误判碰撞，导航顺利进入 `navigating` |

> 导航速度 `linear=0.22 m/s`、`angular=0.90 rad/s`（旧版 DWA 实测用 0.18/0.55），均低于任务书上限 1.0 / 2.0；`pose_timeout=1.0 s` < 断流锁零 2.2 s，留足安全裕量。

### 4.3 真实问题排查复盘（4 例）

**案例一：`map→exam_odom` 缺失，map 帧根本不存在**
- **现象**：`tf2_echo map exam_odom` 报 `Invalid frame ID "map" ... does not exist`；`/tf` 只有 `exam_odom→exam_base_footprint`。
- **诊断**：`ros2 node list | grep rtabmap` 无输出；`ros2 topic hz /rtabmap/localization_pose` 无数据 → RTAB-Map 根本没在跑，建好的地图只是 `.db` 文件躺着，没加载成定位服务。
- **根因**：`student_lidar_slam.launch.py` 在原始包与副本里都是空的 `LaunchDescription([])`，建图一直靠手动命令行，定位服务从未固化启动。
- **修复**：把 launch 写成建图/定位双模式，定位模式用 `mode:=localization` 加载 `maze.db`；加桥接节点广播 `/exam/localization/pose`。
- **复测**：`tf2_echo map exam_odom` 从"帧不存在"→ 输出非零变换矩阵，`/exam/localization/pose` 20 Hz 稳定发布。

**案例二：launch 启动 RTAB-Map 报 `libexec directory does not exist` / 随后 `invalid type: Wrong type` 崩溃**
- **现象**：两连错。先是 `package 'rtabmap_ros' found ... but libexec directory '/opt/ros/humble/lib/rtabmap_ros' does not exist`；改包后又 `Parameter 'Mem/IncrementalMemory' has invalid type`。
- **诊断**：`dpkg -l | grep rtabmap` 显示包齐全；`ros2 pkg executables rtabmap_slam` 输出 `rtabmap_slam rtabmap`。
- **根因**：① Humble 新版 RTAB-Map 拆包，`rtabmap` 节点在 `rtabmap_slam` 而非元包 `rtabmap_ros`；② RTAB-Map 核心参数要求 string 类型，误传 Python bool。
- **修复**：launch 中 `package` 改为 `rtabmap_slam`；`Mem/IncrementalMemory` 改为 `'true'/'false'` 字符串。
- **复测**：节点正常进入 `SLAM mode (Mem/IncrementalMemory=true)`、`subscribed to /exam/lidar/points`，周期输出处理日志。

**案例三：导航节点发目标后状态卡在 `waiting_goal`，目标收不到**
- **现象**：`/exam/mission/status` 停在 `waiting_goal`；导航终端 `WARN: New publisher ... incompatible QoS ... DURABILITY`；`ros2 topic pub` 一直刷 `waiting for at least 1 matching subscription(s)`。
- **诊断**：`ros2 topic info /exam/mission/goal -v` 显示 `Subscription count: 0`（导航节点曾被误 Ctrl+C 停掉）；`ros2 node list | grep mission` 无输出。
- **根因**：① 导航节点被误停，没有订阅者；② 发布端 `VOLATILE` 与订阅端 `TRANSIENT_LOCAL` QoS 不匹配，即使有节点也会丢消息。
- **修复**：专用终端重启导航节点、不再在其中敲命令；发目标加 `--qos-durability transient_local`，外层 YAML 用完整 `{}`。
- **复测**：导航终端出现 `Goal received in map: ...`，状态 `waiting_goal→navigating`。

**案例四：DWA 导航在墙边卡死 `no_safe_command_escape`**
- **现象**：小车朝目标走到 y≈-2.26（距目标 x 差 0.52 m、目标贴右墙），状态在 `no_safe_command`/`blocked_by_obstacle` 之间反复，位移停滞。
- **诊断**：读代码 + 轨迹分析：目标贴墙，DWA 预测视界短，右侧墙体使所有采样轨迹判碰撞；且雷达近场自反射点落在车体矩形内，起点即判碰撞。
- **根因**：纯局部 DWA 的典型**局部极小值** + 未过滤体内近场点 + 只有正向速度无倒车。
- **修复**：过滤落在车体内部的雷达近点；加入倒车档；无解时原地旋转脱困；前向刹车阈值 0.48→0.30 并交给 DWA 全权决策。
- **复测**：改后 `navigating` 正常，位移 0.85 m；发开阔回走点可到 `completed` + `/exam/nav/arrived=true`。**结论：导航全链路满足考核，卡死仅因目标点贴在局部不可达的墙边，选可达目标即可。**

---

## 附：答辩讲解要点速查

1. **外参**：固定关节 + URDF 描述，xyz/rpy 由安装几何确定，RViz 叠合点云校验；实车用直角墙角/标定板最小二乘标定。
2. **SLAM**：里程计给运动初值，雷达给几何观测，回环约束 + 图优化抑漂；无图像时视觉词袋回环关闭、改用 ICP 几何配准。
3. **定位**：RTAB-Map 发布 `map→exam_odom`，桥接节点转成 20 Hz `/exam/localization/pose`；断流即停发、导航锁零。
4. **导航**：DWA 采样短时轨迹，矩形间隙打分择优，前向预检 + 倒车脱困 + 到达对齐；**强调 DWA 是局部规划**，需实测验证参数。
5. **安全**：数据新鲜度（pose/scan 超时）、坐标系一致性检查、单速度发布者、断流 2.2 s 内锁零。
