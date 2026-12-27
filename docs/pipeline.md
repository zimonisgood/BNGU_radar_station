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
  --map simulation/maps/rmuc2026_field.reference.pcd \
  --metadata simulation/maps/rmuc2026_field.manifest.json \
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
