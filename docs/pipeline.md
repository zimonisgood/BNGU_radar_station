# 数据流与调试

## 数据约定

所有点云距离和位置用米，速度用米每秒，配置中的姿态角用弧度，带 `_deg` 的阈值用度。图像坐标用像素。地图变换 `T_field_from_lidar` 左乘雷达齐次坐标得到场地坐标。

| 模式 | 点云输入帧 | 配准输出、跟踪及仲裁帧 | 时间基准 |
|---|---|---|---|
| sim | lidar_link | field，场地地面中心，X 沿长边，Y 沿宽边，Z 向上 | /clock |
| replay | livox_frame | recording_map，空场录制时的参考系 | 设备首帧对齐本机 ROS 时间 |
| hardware | livox_frame | desk_south，实验室参考系 | 默认与回放相同，已同步设备关闭 device_time |

`/livox/lidar` 保留原始时间。总入口在设备时间模式下，仅在 ROI 入口加一次固定偏移量，保留帧间隔。设备回拨时重新计算偏移。首帧接收延迟和设备时钟漂移仍会影响绝对精度，跨传感器同步应使用同一时钟源。单独启动预处理或旧点云入口默认保留原始时间。

仿真使用装配 TF 和 world → field，实机倒置雷达的翻转 TF 只用于实机显示。ICP 给出地图 ← 雷达的估计，`/registration/pose` 是 TransformStamped 消息，不额外广播同名 TF。仿真 17 m 布站距离为临时值。直连相机旧单应性地图以角点为原点，默认帧名 camera_map。修改帧名不能替代标定。

## 逐段检查

| 观察点 | 应看到什么 | 异常时先查 |
|---|---|---|
| /livox/lidar → /preprocess/roi → /preprocess/valid | PointCloud2，ROI 后保留有限点 | PointCloud2 字段、雷达帧、ROI 界限。Gazebo 的 XYZ 转为 XYZI，缺失强度补零 |
| /registration/icp → /registration/foreground | 已配准点云和去背景前景 | /registration/diagnostics、/registration/background_diagnostics，地图摘要、点数、TF、初值、覆盖率和跳变阈值 |
| /preprocess/output → /segment/cluster_array | 统计滤波后的结构化聚类，空帧也应发布 | /segment/clusters 是调试点云。检查邻居数、聚类半径和最小点数 |
| /tracking/tracks → /target/position | 跨帧轨迹和激光主目标 | 检查时间顺序和坐标系。COASTING 是短时预测，LOST 不参与选源 |
| /camera/detections → /target/camera | 像素框、定位状态及单个相机候选 | CameraInfo、光学帧、成像时刻 TF、畸变设置及 /camera/diagnostics |
| /camera/detection_image · /camera/detection_image/compressed | 与源相机帧同时间戳、同 frame_id 的标注帧：车体框、装甲框与车号、PnP 结果 | 是否有订阅者（未订阅时不生成）；PnP 参数见 camera_params.yaml |
| /camera/pnp_diagnostics | 每帧 PnP 状态摘要：成功时含 optical_x/y/z_m、rms_px；失败时 level=1 并附原因。no physical solution 后的 candidate 是去掉安装角先验的探索解，仅供参考，不是定位输出 | 灯条端点、双解、重投影误差、CameraInfo/TF |
| /visualization/lidar · fused · selected · truth | pipeline_view 将雷达轨迹、融合目标、仲裁主目标和 Gazebo R3 真值转换为 field 帧 MarkerArray，COASTING 半透明，过期自动删除，不反馈算法 | /tracking/tracks、/target/fused_array、/target/selected 消息时间戳和 frame_id |
| /simulation/route_status · /simulation/R3/odometry | 轮驱仿真路线进度（waypoint、mode、位置）和 Gazebo 实测车体位姿 | route 文件、轮关节命令及 /simulation/R3/cmd_vel |
| /target/fused_array、/target/fused | 关联成功后的机器人身份与位置 | /fusion/association，检查编号、时间差、像素和地面距离门限 |
| /target/selected、/target/selected_array | 主目标与多目标集合 | /target/arbiter_status，检查超时、恢复等待和有效性 |

聚类 ID 只在当前帧内有效。相机识别编号和跟踪 ID 属于不同命名空间。融合将雷达位置预测至成像时刻，仿真默认配对窗口 60 ms。主目标按融合、激光、相机的顺序选源，无可用来源时 `valid=false`。多目标集合按轨迹合并，保留各自的估计和身份时间戳。数组时间是评估时刻。读取身份前先检查 `identity_valid`，不要把无编号色靶当作机器人。

## 常用验证

先按根目录 README 加载环境。不同测试使用独立 ROS 域，避免其他发布者影响结果。

```bash
export ROS_DOMAIN_ID=88
ros2 launch launch/radar_system.launch.py --show-args
ros2 launch camera camera_debug.launch.py
# 测试图验证结束后按 Ctrl+C，再运行 ICP 数值测试
/usr/bin/python3 simulation/test_icp_fixture.py \
  --map simulation/maps/rmuc2027_field.reference.pcd \
  --metadata simulation/maps/rmuc2027_field.manifest.json \
  --output /tmp/icp.json --node-log /tmp/icp.log
```

ICP 正常用例要求每帧有位姿和点云，平移误差不超过 2 cm、旋转误差不超过 1°。可分别加 `--time-jump`、`--empty-cloud --expect-empty`、`--frame-id bad --expect-frame-mismatch`。错误地图用不同的 PCD 配原清单并加 `--expect-invalid`。不要改写生产地图做故障测试。

```bash
./scripts/bag_to_pcd.sh data/bags/empty_scene --max-frames 3 -o /tmp/sample.pcd
./scripts/cluster_replay.sh --input data/clusters/robot_moving.jsonl --use-current-stamp
```

已有同名输出时换新路径。JSONL 回放适合配合 `ros2 launch tracking tracker_debug.launch.py`，单独运行时保留历史帧名。用当前时间回放可避免旧数据触发过期检查。需要查看裁判槽位时单独运行 `ros2 run referee_bridge referee_bridge --ros-args -p use_sim_time:=true`，订阅 `/referee/dry_run`。该示例适用于仿真 field 帧。

## 跟踪参数与回归窗口

跟踪参数默认值集中在 `src/tracking/tracking/tracker_node.py` 的 `TrackerParams`。只在对应场景 YAML 的 `tracker_node.ros__parameters` 下写需要覆盖的值。离线回归也读取这些默认值，支持用 `--params` 指定覆盖文件。

在仓库根目录执行过 `./scripts/verify.sh` 后，可以用下列命令移动回归窗口。所有操作都在内存中派生场景，原始录制保持不变。

```bash
source /opt/ros/jazzy/setup.bash
source build/verify/install/local_setup.bash
./scripts/tracker_state_regression.sh --motion-range 31 100 --stop-local 24 --pause-frames 42
```

帧号从 0 开始，区间包含起点、不含终点。上例选取第 31 至 99 帧，在运动段内索引 24 的位置停车 42 帧。用 `--start-range` 和 `--static-frames` 调整起步，用 `--drop-local` 调整遮挡起点。完整选项见 `--help`。

跟踪和融合的指派测试共用 `tests/fixtures/assignment.csv`。C++ 优先最大化合法匹配数量，Python 为未匹配轨迹计入固定代价。最后一组用例保留了两种策略产生不同结果的情形。

## Foxglove 查看标注相机帧与三路坐标

`scripts/radar.sh sim/replay/hardware` 默认只启动 Foxglove bridge，不打开 Gazebo 窗口和 RViz，监听 `ws://127.0.0.1:8765`。需要时用 `--gazebo`（仅 sim）、`--rviz`、`--no-foxglove`、`--foxglove-port`、`--foxglove-address` 调整；关闭 Foxglove Studio 不影响仿真和算法。也可直接用 launch 启动：

```bash
ros2 launch launch/radar_system.launch.py mode:=sim
ros2 launch launch/radar_system.launch.py mode:=sim gui:=true rviz:=true
ros2 launch camera camera_debug.launch.py foxglove:=true
```

Foxglove Studio 连接 `ws://127.0.0.1:8765` 后：

- 导入 `docs/foxglove_camera_layout.json` 只查看标注相机帧，Image 面板订阅 `/camera/detection_image/compressed`。
- 导入 `docs/foxglove_pipeline_layout.json` 同时查看三路结果：左侧 3D 面板在 field 帧显示彩色点云和 `/visualization/lidar`（青色雷达轨迹）、`/visualization/fused`（橙色融合输出）、`/visualization/selected`（绿色仲裁主目标）、`/visualization/truth`（白色 R3 Gazebo 真值）；右侧保留标注相机帧和原始消息面板。

`/camera/detection_image/compressed` 只在有人订阅时编码 JPEG，时间戳与 `frame_id` 和同帧 `/camera/detections` 一致；`/camera/detection_image` 是同一画面的原始 bgr8。画面内容：

- 绿色框为车体；红/蓝框为装甲，标签为车号和置信度（如 `R3 92%`）。
- 装甲框旁的 `PnP ...` 为调试用平面 PnP：从装甲框内灯条像素连通域提取四角，再解 IPPE；成功时显示相机光学系下的 x/y/z 和重投影 RMS，并画出重投影四边形与法向。失败时显示 `light bars not found`、`ambiguous`、`high residual` 或缺失的 CameraInfo/TF 状态；`no physical solution` 且带 `candidate Z=... (prior rejected)` 表示去掉安装角先验后的探索解仍不满足安装约束，不能当作定位结果。
- 只有已知 `R#`/`B#` 车号的检测尝试 PnP；色靶或未知身份只画框。PnP 不参与 `/camera/detections` 与 `/target/camera` 的定位输出。
- 默认 `pnp_armor_width_m: 0.1317`、`pnp_armor_height_m: 0.0588`、`pnp_expected_normal_up: 0.2588`（sin 15°）对应仿真西侧场景的 RMUA19 小装甲；实机更换装甲或安装倾角后须在 `src/camera/config/camera_params.yaml` 修改。

相机地面定位在提供 `terrain_mesh` 参数时与 2027 场地碰撞 STL 做射线求交，不再使用固定 `ground_plane_z`；输出的 `field_position` 与雷达一样是 field 坐标，而 PnP 诊断里的 XYZ 是相机光学坐标下的装甲中心。

远程电脑访问时把监听地址改为 `foxglove_address:=0.0.0.0`（仅限可信局域网）。

## 轮驱路线仿真

`scripts/radar.sh sim --moving` 使用 `field_targets:=moving` 生成 2027 西侧场景：R3 位于 `simulation/routes/east_spawn_route.json` 的 `start`，非静态并由 `gz-sim-diff-drive-system` 通过四个轮关节速度驱动（`/simulation/R3/cmd_vel`）；R4 保持 `static=true` 作静态对照。`simulation/wheel_route.py` 用 Gazebo 模型实测位姿做纯跟踪控制，按路线前进，在 `stops` 指定路点停车等待后继续，结束后停在终点并把 `/simulation/route_status` 标为 `mode=done`；3 秒内命令前进但位移不足 0.05 m 时进入 `mode=stalled`。逐帧位姿、偏航、进度、模式和四轮关节速度写入 `build/wheel-route-<域号>-<时间戳>.jsonl`。

2027 场地碰撞网格中，东侧与中央区域只由 NE/SW 两段高约 7 cm 的波纹板连接，RMUA19 底盘离地约 5.6 cm，驶入会搁浅。因此当前路线全程留在东侧可通行地面（东侧低地、南侧坡道高台、北侧坡道与北侧通路），不穿越波纹连接段；起点仍按场地几何选为东侧候选出生点，正式出生区待对照规则图确认。

跑完后可用下面的命令核对记录：要求最终 `mode=done`、无 `stalled`、四次停车时长与路线一致、单步位移无跳变、横向偏差有界，且四轮在车体移动时都有转速、轮子里程与车体路径长度接近。

```bash
/usr/bin/python3 simulation/check_wheel_route.py build/wheel-route-<域号>-<时间戳>.jsonl
```

裁判通信见[雷达站坐标上报](referee.md)，包含仿真预览、实机坐标标定和串口联调步骤。
