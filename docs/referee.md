# 雷达站坐标上报

按 [RMU 2027 通信协议 V1.0.0（2026-10-29）](https://bbs.robomaster.com/wiki/20204847/1969151) 表 1-36 实现。裁判桥单独启动，订阅仲裁节点的 `/target/selected_array`。使用电源管理模块常规链路，115200、8N1、无流控。

## 先看仿真报文

在仓库根目录运行 `scripts/radar.sh sim`，另开终端运行以下命令。新环境需安装 `python3-serial` 并先用 `scripts/verify.sh` 编译。

```bash
source /opt/ros/jazzy/setup.bash
source build/verify/install/local_setup.bash
export ROS_DOMAIN_ID=87
ros2 run referee_bridge referee_bridge --ros-args -p use_sim_time:=true -p own_team:=B
```

同一 ROS 环境和域下用 `ros2 topic echo /referee/dry_run` 查看。默认预览不打开串口。这里假设己方蓝色，R3 在对方槽。以仿真坐标 (1, 2) m 为例，`positions_cm` 中应为 [1500, 950]，`frame_hex` 的数据段偏移 8 应为 `dc 05 b6 03`。

## 接裁判系统

1. 先检查 `ros2 topic echo /target/selected_array --once`。实机默认是实验室地图 `desk_south`，纯激光跟踪没有可靠的阵营和车号，需接入带身份的融合结果。不要把跟踪 ID 当车号。
2. 用场地已知点核对坐标。`map_transform` 依次为平移 X、Y（米）和逆时针转角（度），计算时先旋转再平移。默认 [14.0, 7.5, 0.0] 假设原点在 28 × 15 m 场地中心、两轴同向。表 1-36 未单独定义轴向，目前沿用 0x020B 的约定，原点在红方补给站附近围挡交点，X 朝蓝方，Y 朝红方停机坪。换边只交换槽位。实机至少用两个已知点核对方向和偏移。
3. 以下示例假设上游已输出裁判坐标系下的 `field` 米制坐标、己方红色、设备为 `/dev/ttyUSB0`。按实际设置修改。先去掉最后一行的 `-p dry_run:=false` 预览，确认后再发送。

```bash
source /opt/ros/jazzy/setup.bash
source build/verify/install/local_setup.bash
export ROS_DOMAIN_ID=0
ros2 run referee_bridge referee_bridge --ros-args \
  -p own_team:=R -p serial_port:=/dev/ttyUSB0 \
  -p expected_frame:=field -p map_transform:="[0.0, 0.0, 0.0]" -p dry_run:=false
```

查看 `ros2 topic echo /referee/status`。WRITTEN 仅表示本机写入成功，需在选手端核对车号、位置及运动方向。SERIAL_ERROR 时检查端口和权限，有有效目标时每秒重试。NO_TARGET 时检查帧名、时间戳、身份及诊断里的 rejected 和 skipped。

每个 0x0305 帧共 57 字节，最多 5 Hz。48 字节数据段先对方再己方，每方 24 字节，依次为 1 号、保留、3 号、4 号、保留、7 号，各占两个小端 uint16 厘米坐标。保留和缺失位置填零。位置超过 0.6 秒、车号超过 1.0 秒、身份冲突、场外或量化成 (0, 0) 的目标不报。全部无效时停发。

## 坐标和车号的更新时间

相机确认车号后，仲裁节点用同一条轨迹上时间较新的雷达位置更新坐标，保留原始识别时间。新的雷达扫描不会延长身份有效期。裁判桥的 `identity_timeout` 与仲裁节点默认值均为 1.0 秒，位置和数组仍按 `max_age` 检查。串口按单调时钟控制相邻写入至少间隔 200 毫秒，仿真暂停、超过 `max_age` 没有新数组时也会停发。

仿真图像发布端支持可靠传输，`camera_sim_params.yaml` 打开 `reliable_image` 并只保留最新一张图。20 Hz 是检查图像缓存的频率，传感器仍按 5 Hz 出图。若更换为只提供 best-effort 的图像发布端，需要将该选项设为 false。
