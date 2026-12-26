> 早期输入验证记录。当前启动、坐标和话题约定见仓库根目录 README。

# RoboMaster 雷达站 Gazebo 集成 · P0

环境为 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。使用
`~/Documents/gazebo_ws` 中已校正整体侧倾的装配。P0 的 Gazebo 分区为
`bngu_radar_p0`，ROS 域为 59。已有项目修改保留在 `sim/gazebo-p0`
分支，改动前记录和相机源备份位于 `build/sim-p0/source-backup/`。

## 源码拓扑

粗线标出仿真启动入口实际运行的算法输入节点。硬件总入口
`launch/radar_station.launch.py` 启动 Livox 和点云链至聚类；
相机、跟踪和仲裁由各自的调试入口启动。

```mermaid
flowchart LR
  L[Livox SDK 驱动] -->|/livox/lidar| R[roi_filter]
  G[Gazebo 高保真 Mid-70] ==>|PointCloudPacked 经桥接| A[P0 点云适配]
  A ==>|/livox/lidar · PointCloud2 XYZI| R
  R ==>|/preprocess/roi| V[invalid_removal]
  V -->|/preprocess/valid| I[ICP]
  I -->|/registration/icp| B[背景过滤]
  I -->|/registration/target| Z[调试视图]
  B -->|/registration/foreground| S[统计离群点过滤]
  B -->|/registration/background| Z
  S -->|/preprocess/output| C[欧式聚类]
  C -->|/segment/clusters · PointCloud2| Z
  C -->|/segment/cluster_array · ClusterArray| T[跟踪器]
  T -->|/tracking/tracks · TrackArray| W[跟踪可视化]
  T -->|/target/position · TargetPosition| U[仲裁器]
  T -->|/target/position · TargetPosition| W
  W -->|/tracking/markers · MarkerArray| Z
  M[海康 MVS 或图像/视频文件] --> N[相机 ROS 节点]
  H[Gazebo 相机与图像校正链] ==>|/camera/image_raw · Image| N
  N -->|/camera/detections · CameraDetectionArray| D[检测输出]
  N -->|/target/camera · TargetPosition| U
  F[当前无发布节点] -.->|/target/fused · TargetPosition| U
  U -->|/target/selected · TargetPosition| O[最终选源]
  U -->|/target/arbiter_status · String| O
```

| 包 | 节点和运行条件 |
|---|---|
| `livox_ros2_driver`、`livox_interfaces`、`livox_sdk_vendor` | MID-70 真机输入依赖 Livox SDK。当前真机 launch 使用 xfer_format=0，`livox_frame` 下的 PointCloud2。另有 `CustomMsg`/ `CustomPoint` 定义。仿真入口不启动真机驱动。 |
| `preprocess` | C++、PCL、pcl_conversions。ROI、无效点和统计滤波；话题和范围见 `preprocess_params.yaml`。P0 启动前两级。 |
| `registration` | C++、PCL、Eigen。ICP 需要与场景一致的 PCD；背景过滤需要同坐标系占据先验。硬件 launch 默认实验室 `desk_south.pcd`。本场地的 PCD 留待 P1。 |
| `segment` | PCL 欧式聚类；输出供调试的点云和含质心、包围盒、点数等信息的 `ClusterArray`。阈值在 `segment_params.yaml`。 |
| `tracking` | rclpy、NumPy。恒速卡尔曼滤波、距离门限和贪心距离匹配；状态包括 TENTATIVE、STATIONARY、DYNAMIC、COASTING、LOST。跟踪 ROI、超时与噪声参数在 `tracker_params.yaml`。 |
| `camera` | C++、OpenCV DNN、YAML、cv_bridge。复用 `cpp/` 车体/装甲检测器及 ROI 拼接。真机模式依赖 MVS；原场地定位以地平面单应性为基础。P0 仅实例化同一节点的 ROS 输入和 RGB→BGR 转换，检测器和历史标定均未加载。 |
| `arbiter` | rclpy。按 fused、lidar、camera 优先级和超时选择 TargetPosition，输出状态为 String。配置见 `arbiter_params.yaml`。 |
| `radar_interfaces` | rosidl、std_msgs、geometry_msgs。自定义 Cluster/Track/CameraDetection 及数组，以及带状态和有效标志的 TargetPosition。 |

仿真 TF2 静态树由当前装配提供，链路为 `world → radar_station_link → lidar_link`
和 `world → radar_station_link → camera_link → camera_optical_frame`。
硬件 launch 的 `base_link → livox_frame` 翻转 TF 只用于硬件路线。
仿真点云按真实安装保留 `lidar_link`，无需再翻转一次。原始主题还带
`offset_time`（相对帧首的纳秒），供之后需要逐点时序的节点使用。
适配主题只输出核心 PCL 所需的 XYZ 和占位 intensity，保留帧名、时间戳及非有限点。
相机以可靠 QoS 发送 RGB8，节点转换为 BGR8。CameraInfo 使用 OpenCV 0 基主点
(961.6583, 659.4630)，plumb_bob 的 D 为 [-0.0735, 0.1500, 0, 0, -0.1319]。

## P0 实测

独立 colcon 安装目录为 `build/sim-p0/install`。构建完成 10 个包；
相机仿真构建关闭 MVS，真机安装目录没有覆盖。使用 Gazebo GUI 和 RViz2
的 10 秒墙钟采样如下。

| 接口 | 帧数 | 仿真 Hz | 墙钟 Hz | 验证 |
|---|---:|---:|---:|---|
| Mid-70 原始和适配点云 | 各 79 | 10.00 | 7.88 | 均为 10,000 采样/帧；79 对 XYZ 和时间戳相同 |
| 原 ROI 节点输出 | 79 | 10.00 | 7.88 | 实际输出 3,232–3,695 点/帧 |
| 原无效点过滤输出 | 79 | 10.00 | 7.88 | 与 ROI 时间戳对应，该场景 ROI 已先排除非有限点 |
| RGB8 图像、CameraInfo、投影 | 各 79 | 10.00 | 7.87–7.88 | 图像为 1920×1200；真实相机节点日志确认转换成功 |
| /clock | 6,235 | 791.32 | 623.68 | 启用 use_sim_time 的探针和最近时钟样本相差 1 ms |

另一次关闭 Gazebo GUI 和 RViz2 的 10 秒对照也通过。点云及预处理各收 69 帧，
墙钟 6.86 Hz；图像和投影各 68 帧，墙钟 6.88 Hz。仿真时间仍为 10.00 Hz。
这两次样本不能把墙钟降速归因于 GUI。对照数据见
`build/sim-p0/{headless.log,headless-results.json}`。

现场 TF2 和生成的 LiDAR→Camera Optical Frame 矩阵逐元素最大绝对差
为 6.25e−17。独立读取生成的 SDF 位姿并复算的差为 7.72e−15，
渲染相机与光学帧的原点、前向轴也一致。这验证了仿真装配和 TF 发布的一致性，
光心仍用装配配置中的名义轴向偏移。P0 的投影数据来自真实仿真点云与图像；
该验证不计入 P3 的目标级融合。原始运行记录可在
`build/sim-p0/{compile.log,launch.log,results.json}` 查看。

## 复现

在仓库根目录构建：

```bash
source /opt/ros/jazzy/setup.bash
/usr/bin/colcon --log-base build/sim-p0/log build \
  --build-base build/sim-p0/build --install-base build/sim-p0/install \
  --packages-up-to camera preprocess registration segment tracking arbiter \
  --cmake-args -DRADAR_WITH_MVS=OFF --parallel-workers 2
source build/sim-p0/install/local_setup.bash
ros2 launch launch/simulation.launch.py
```

另一个终端 source 同一环境并运行：

```bash
ROS_DOMAIN_ID=59 /usr/bin/python3 simulation/check_p0.py \
  build/sim-p0/assembly/station.json --output build/sim-p0/results.json
```

`gui:=false rviz:=false` 关闭界面，`start_gazebo:=false` 可接入已运行的
仿真（同步指定 ros_domain_id）。RViz 配置包含已有的 ROI 和有限点话题。
真机继续走 `launch/radar_station.launch.py` 和 `camera_debug.launch.py`；
切换相机输入由 `camera_mode` 参数控制。真机实际采集未在本次测试中运行。

## 已发现的问题与阶段边界

- P0 已解决 PointCloud2 字段和话题不匹配，以及真实相机 ROS 节点没有图像订阅。
  intensity 零值仅为接口占位，不能用于反射率分析。
- P1 待查：ICP 将点变换到 PCD 坐标后沿用输入 header，PCD 与输入不共享坐标系时
  会产生 frame_id 语义错误。需要先确定仿真地图坐标及变换，再生成静态参考 PCD。
- P2 待查：当前 ROS 相机定位使用单应性，现有 ROS 主链未找到 SolvePnP 节点。
  仿真帧不会走旧硬件单应性。YOLO 尚未验收，当前色靶也不能作为 RoboMaster 车型识别样本。
- P3 待查：代码存在贪心跟踪关联和多输入仲裁。实际 ROS 主链中未找到匈牙利关联、
  相机/雷达目标融合或 `/target/fused` 的发布实现。
- P4 待查：仲裁接收超时现在使用 monotonic 墙钟，发布计时使用 ROS clock。
  暂停、倍速、断流及恢复测试需要明确这一时基差异。动态场景、错误率及资源指标未测试。
