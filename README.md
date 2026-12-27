# BNGU 雷达站：先看一次仿真

**第一次只做下面两步。** 这台电脑已经编译好了，不用接雷达，不用先播放录包。

## 第一步：打开终端

在 Ubuntu 桌面上同时按 **Ctrl + Alt + T**。弹出的窗口就是终端。

## 第二步：启动仿真和 Foxglove

复制下面这一行，在终端按 **Ctrl + Shift + V** 粘贴，再按 **Enter**。

```bash
~/Documents/BNGU_radar_station/scripts/radar.sh sim
```

这条命令启动无界面的 Gazebo 仿真、雷达和相机程序，并打开 Foxglove bridge（`ws://127.0.0.1:8765`）。默认**不打开** Gazebo 窗口和 RViz 窗口。终端会继续打印文字，这是正常的，**先别关它**。

打开 Foxglove Studio，点击 **Open connection**，选择 **Foxglove WebSocket**，地址填 `ws://127.0.0.1:8765`；再在左侧 Layouts 面板导入 `docs/foxglove_pipeline_layout.json`。连接后左侧 3D 面板显示点云和各路坐标，右侧 Image 面板显示相机帧：绿色框是车体，红/蓝框是装甲并标着车号和置信度（如 `R3 92%`），框旁是 PnP 结果。

需要窗口时再按需添加（默认都不打开）：

| 命令 | 效果 |
|---|---|
| `radar.sh sim --gazebo` | 额外打开 Gazebo 场地窗口 |
| `radar.sh sim --rviz` | 额外打开 RViz 点云/相机画面 |
| `radar.sh sim --gazebo --rviz` | 两个窗口都打开 |
| `radar.sh sim --no-foxglove` | 不启动 Foxglove bridge |

**如果打开了 Gazebo 窗口**，想看清车和雷达站，在 Gazebo 右侧的 Entity Tree 里双击下面任意一个名字，再滚动鼠标滚轮拉近或拉远。

- `radar_station_assembly` 是西侧雷达站，高 3.84 米，朝场内下倾 14°。
- `rmua19_red3` 和 `rmua19_red4` 是两台车。这个场景用来核对车号和位置，车会停在原地。
- `rmuc2027_field` 是整个 2027 国赛赛场（保留官方 STEP 面颜色和立体高度碰撞）。

[查看本机相机原图](docs/images/west-camera.jpg)

**如果只想看场地，到这里就可以了。** 看完后回到刚才的终端，按 **Ctrl + C** 关闭仿真。

## 第三步（可选）：检查程序能否认出两台车

等几秒让仿真启动完成，保持第一个终端运行。按 **Ctrl + Alt + T** 打开第二个终端，粘贴下面这一行，按 **Enter**。

```bash
~/Documents/BNGU_radar_station/scripts/radar.sh check
```

等约 20 秒，读最后几行。

1. **相机定位**显示读出 R3 和 R4 车号、并且位置正确的帧数。这一步用 YOLO 识别车辆和装甲。
2. **雷达同时跟踪两车**表示在两个停车位置都测到了车。
3. **融合同时匹配两车**表示程序把两个车号分别配给了正确的雷达目标。

最后显示 **“通过”** 才算这次检查成功。若帧数为 0，先确认第一个终端里的仿真仍在运行、没有报错，再执行一次检查。检查结束后，回第一个终端按 **Ctrl + C** 关闭仿真。

## Foxglove 画面说明

`radar.sh sim`、`replay`、`hardware` 默认都会启动 Foxglove bridge（`ws://127.0.0.1:8765`），加 `--no-foxglove` 可关闭；需要从其他电脑连接时加 `--foxglove-address 0.0.0.0`。关闭 Foxglove Studio 不影响仿真和算法。Image 面板订阅 `/camera/detection_image/compressed`，与同一帧的检测结果时间戳、坐标系一致：

- 绿色框是车体；红/蓝框是装甲，标签是车号和置信度（如 `R3 92%`）。
- 装甲框旁的 `PnP ...` 是该帧的平面 PnP 结果：成功时显示相机坐标 x/y/z 和重投影 RMS，并画出重投影的装甲板和法向；`light bars not found`、`ambiguous`、`high residual` 等表示这帧没有可用位姿。

PnP 只是画面上的调试叠加，不改变检测和定位输出。默认装甲尺寸和倾角对应仿真西侧场景的 RMUA19 小装甲，实机更换装甲后改 `src/camera/config/camera_params.yaml` 中的 `pnp_*` 参数。单独调试相机或界面远程访问见[数据流与调试](docs/pipeline.md)。
---

## 接上真实雷达后，怎么验证？

### 1. 接好设备

先关闭仿真和其他雷达驱动。固定 MID-70，接通电源，用网线接到电脑。电脑有线网卡和雷达要在同一网段。

程序默认使用实验室的 `desk_south.pcd`。这是提前记录的空场地图，用来去掉墙面、地面等固定物体。**换了场地或雷达安装位置，先做到第 3 步检查雷达收数。** 要验证定位，还需准备与现场匹配的地图和安装参数。

### 2. 在第一个终端启动雷达

```bash
~/Documents/BNGU_radar_station/scripts/radar.sh hardware
```

这条命令启动真实雷达，默认只打开 Foxglove bridge，不打开 RViz。需要看 RViz 点云/聚类窗口时运行 `radar.sh hardware --rviz`：一个窗口显示去掉背景后剩下的点，另一个显示程序把哪些点归成了同一个物体。保持终端运行。

### 3. 在第二个终端检查雷达有没有发数据

```bash
~/Documents/BNGU_radar_station/scripts/radar.sh rate
```

等几秒。看到 `average rate: 10.0` 左右，表示电脑每秒收到约 10 帧雷达数据。

- 有数字持续更新：按 **Ctrl + C** 停止测速，继续下一步。第一个终端里的雷达仍在运行。
- 一直没有数字：先检查供电、网线、网卡地址和第一个终端的驱动报错。

### 4. 让机器人动起来，检查位置

在第二个终端执行：

```bash
~/Documents/BNGU_radar_station/scripts/radar.sh target
```

让机器人在雷达前缓慢移动一段距离，再离开视野。观察终端里反复出现的这几项：

| 看到的内容 | 怎么判断 |
|---|---|
| `valid: true` | 当前有可用目标。只有这时才看坐标。 |
| `track_id` | 同一辆车连续可见时，编号应保持稳定。 |
| `position` 下的 `x`、`y` | 机器人移动时，坐标应随之变化。单位是米。 |
| `valid: false` | 当前没有可用目标。机器人离开几秒后，没有其他目标时应看到它。 |

如果一直显示 `false`，先让机器人移动。实机默认忽略从未移动过的静止物体。再看第一个终端有没有 `ICP OK`，它表示雷达扫描与空场地图对齐成功。

结束时，先在第二个终端按 **Ctrl + C** 停止查看，再在第一个终端按 **Ctrl + C** 关闭雷达程序。以上步骤只验证激光雷达跟踪，海康相机另见[相机测试](cpp/README.md)。

---

## 原来那些命令什么时候用？

**录包回放**就是把以前录下的雷达数据再放一遍。想看真实机器人移动时的点云，又没接设备，可以单独运行下面这一条。约 20 秒播完，按 **Ctrl + C** 退出。

```bash
~/Documents/BNGU_radar_station/scripts/radar.sh replay
```

**编译**就是把源码变成能运行的程序。**回归测试**就是用已知数据检查原来的功能有没有被改坏。只有第一次准备项目、改过代码，或提示找不到编译结果时，才需要执行下面这一条：

```bash
~/Documents/BNGU_radar_station/scripts/verify.sh
```

看到 `0 failures` 和 `5/5 场景通过` 后，再运行上面的启动命令。这个脚本不安装 Livox 驱动。

| 旧命令 | 起什么作用 |
|---|---|
| `source /opt/ros/jazzy/setup.bash` | 让当前终端能使用 ROS 2 命令。 |
| `source build/verify/install/local_setup.bash` | 让 ROS 2 找到本项目编译好的程序。 |
| `export ROS_DOMAIN_ID=87` | 给仿真程序和检查程序设置同一个通信频道，方便它们互相找到。 |
| `ros2 launch …` | 一次启动雷达站所需的多个程序。 |
| `rosdep install …` | 新电脑缺少软件包时，安装项目需要的依赖。日常启动不用执行。 |

前四项已由 `radar.sh` 处理。以上命令按本机目录编写，仿真还需要已有的 `~/Documents/gazebo_ws`。需要查看话题、坐标系和参数时，再读[数据流与调试](docs/pipeline.md)。

## 新克隆的仓库如何取回模型和录制？

本机已有文件可以跳过。新电脑请完整克隆，在仓库根目录执行下列命令。浅克隆先执行 `git fetch --unshallow`。

```bash
python3 scripts/restore_assets.py all
```

脚本从 Git 历史快照 `3340611` 取回资产，逐个核对内容，只补缺失文件。若本地文件有改动，脚本会停止并保留原件。无需 Git LFS。大文件已移出当前版本，旧提交仍占用克隆空间。

只运行 Gazebo 时把 `all` 换成 `models`，恢复 ONNX 和 PT 权重。录包回放需要分别恢复 `bags` 和 `pcd`。单独使用 `engines` 可取回原 TensorRT 引擎，跨 GPU 或 TensorRT 版本时可能需要重新生成。以后新增的录制和模型请单独备份，历史快照不包含新文件。


## 看雷达、相机和融合的坐标

启动仿真后，Foxglove 连接 `ws://127.0.0.1:8765`，导入 `docs/foxglove_pipeline_layout.json`。

- 青色是雷达轨迹，标签显示轨迹 ID、状态和 field 坐标，单位为米。
- 橙色是融合输出，标签带相机关联出的车号。
- 绿色是仲裁选中的主目标。
- 白色是动态 R3 的 Gazebo 真值，供对照。COASTING 标记半透明，过期数据自动清除。
- 相机面板显示检测框和 PnP 状态。PnP 有双解或不满足安装约束时显示失败原因及候选，候选坐标应结合状态查看。
- 原始消息面板可以展开每辆车的位置、速度和有效性。

相机地面定位使用 2027 场地碰撞网格做射线求交。PnP 的 XYZ 是相机光学坐标下的装甲中心，地面定位和雷达 XYZ 使用 field 坐标，两者参考点不同。

## 看轮子驱动的车辆

在新终端执行下面一行。

```bash
~/Documents/BNGU_radar_station/scripts/radar.sh sim --moving --gazebo
```

R3 从东侧起点按 `simulation/routes/east_spawn_route.json` 的路线行驶：沿中央岛东/南侧低地经南侧坡道上高台并停车，下坡后沿中央岛西侧通道北行，再经北侧坡道上北侧通路停车结束。R4 保留为静态对照。轮关节接收速度命令，车辆通过轮地接触运动；中途按 `stops` 停车再起步，3 秒无位移会报 `mode=stalled`。路线进度在 `/simulation/route_status`，实际车体位姿在 `/simulation/R3/odometry`，记录保存在 `build/wheel-route-域号-时间戳.jsonl`。

2027 场地东、中央、西三块地面只由两段约 7 cm 高的波纹板连接，高于 RMUA19 约 5.6 cm 的底盘离地间隙，驶入会搁浅，因此路线全程留在东侧可通行地面。当前东侧起点按场地几何选择，尚待对照规则图确认正式出生区。
