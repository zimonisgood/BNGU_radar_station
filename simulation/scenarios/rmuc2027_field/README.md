# RMUC 2027 国赛场地

2027 国赛场地由官方 STEP 转换而来，保留 42 种面颜色和带高度的地形碰撞网格。
默认仿真通过[西侧布站生成器](../rmuc2027_radar_baseline/generate.py)加载本场景，
并保留原有 RMUA19 双车的模型与停放位姿（`rmua19_red3` 在 `(-2, -2, 0.38)`、
`rmua19_red4` 在 `(-2, 2, 0.38)`，朝北 `yaw=2.69 rad`），未移动或改动机器人。

原始 STEP 文件不随仓库分发，抽取过程与哈希见 `source/README.md`。

## 文件

| 文件 | 作用 |
|---|---|
| `scenario.yaml` | 场地、临时基准、world→field、雷达位姿和源文件哈希 |
| `build_scene.py` | 读取 `meshes/palette.json` 生成四个 SDF 世界和 `layout.json` |
| `source/README.md` | 官方 STEP 来源、哈希与颜色/碰撞网格抽取说明 |
| `meshes/field_color_XX.stl` | 42 个按 STEP 面颜色分组的视觉网格（field 米制，共 189,329 三角形） |
| `meshes/field_collision.stl` | 整场立体碰撞网格（60,000 三角形，z 范围 -0.3…3.498 m） |
| `meshes/palette.json` | 每个颜色网格的颜色、三角形数、SHA-256 和包围盒 |
| `worlds/field_static.sdf` | 静态参考世界，无测试目标 |
| `worlds/field_single_target.sdf` | 含单个静态测试目标（field `(-3,0)`）的测试世界 |
| `worlds/field_with_targets.sdf` | 含两个静态测试目标的测试世界 |
| `worlds/field_camera_target.sdf` | 相机验收世界：field `(-3,-6)` 的近侧红色色靶 |
| `layout.json` | 生成后的机器可读清单，含控制点、变换矩阵、颜色网格与碰撞哈希 |

## 坐标基准（临时）

官方 STEP 只声明 `SI_UNIT(.MILLI.,.METRE.)`，没有命名的 field 坐标系、地理参考或
雷达安装基准。因此本场景使用临时基准：

- `field` 原点：CAD 中心线地面顶面 `(0, 1624.34365, -1641.34367649) mm`。
- `field +X`：CAD +X（长边，28 m）；`field +Y`：CAD +Y（宽边，15 m）；`field +Z` 向上。
- 单位：m。战场地面为向长边两侧倾斜约 1.5° 的 V 形，长边边缘比中心线低约 0.2 m；
  外侧钢屏障高约 2.4 m，整体包围盒 y 向约 ±8.0 m、z 向最高约 3.5 m。
- 雷达站保持 `world` 原点和现有倒置装配；`world→field` 为
  `translation=(17, 0, 0) m`, `yaw=-90°`。17 m 是 P0 临时布站距离，不是官方值。

控制点（field 米制）：A `(-14, -7.5, 0)`、B `(14, -7.5, 0)`、C `(14, 7.5, 0)`、
O `(0, 0, 0)`；名义与实测尺寸均为 28×15 m，距离/方向误差为 0。

## 高度与机器人位置说明

- 碰撞使用 `field_collision.stl` 网格，而不是平板 `box`；镜像和激光可感知地面坡度、
  中央高地、隧道、基地与资源区的真实高度。
- 按要求机器人保持原停放位姿不变：RMUA19 轮半径 0.0758 m，位姿 z=0.38 m，轮底约在
  0.304 m；2027 中央高地在 `(-2, ±2)` 处表面约 0.248 m，因此车体比高地表面高约
  5.6 cm。相机地面投影仍取原轮底高度 `ground_plane_z=0.30`。

## 构建

先确保雷达装配已生成（`build_scene.py` 读取 `build/sim-p0/assembly/station.sdf`）：

```bash
ASSEMBLY_RUNTIME="$PWD/build/sim-p0/assembly" ~/Documents/gazebo_ws/start-radar-assembly.sh --generate
/usr/bin/python3 simulation/scenarios/rmuc2027_field/build_scene.py --force
```

## 运行

```bash
source /opt/ros/jazzy/setup.bash
source build/verify/install/local_setup.bash
ros2 launch launch/simulation.launch.py \
  field_scenario:=rmuc2027_field field_targets:=false gui:=false rviz:=false \
  ros_domain_id:=87 gz_partition:=bngu_field2027
```

`field_targets:=false` 使用静态参考世界；`single` 使用单目标世界；`camera` 使用近侧
色靶世界；`true` 使用双目标世界；`robots`/`west_empty` 使用西侧布站生成器。

相机链路：

```bash
ros2 launch launch/simulation.launch.py \
  field_scenario:=rmuc2027_field field_targets:=camera \
  field_registration:=false field_camera:=true gui:=false rviz:=false
```

`station_assembly/fusion.py` 给 Gazebo 针孔图像施加畸变后发布到
`/camera/image_raw`，并用 `camera_optical_frame` 发布 `/camera/camera_info`；
相机节点消费这两个规范话题，不直接使用 Gazebo 内部的 sensor 帧名。

配准/背景/聚类链路在该命令上追加 `field_registration:=true`（默认即 true），并使用
`simulation/maps/rmuc2027_field.manifest.json` 作为 ICP 的 `target_metadata` 和
背景过滤的 `prior_metadata`（西侧双车场景使用 `west.manifest.json`）。

## 导出与校验

另开终端，加载相同环境，设置 `export ROS_DOMAIN_ID=87`（与 launch 的
`ros_domain_id` 一致）。静态场地录制命令：

```bash
/usr/bin/python3 simulation/export_reference.py \
  --layout simulation/scenarios/rmuc2027_field/layout.json \
  --world simulation/scenarios/rmuc2027_field/worlds/field_static.sdf \
  --output /tmp/rmuc2027_field.reference.pcd \
  --manifest /tmp/rmuc2027_field.manifest.json \
  --duration 40 --voxel 0.10 --forbid-targets
```

生产参考 PCD 位于 `simulation/maps/rmuc2027_field.reference.pcd`（二进制 PCD，
20,018 点，0.10 m 体素，`map_frame=field`，长度 m）。`rmuc2026_field.*` 和
`rmuc2026_radar_baseline/` 仅作为历史记录保留，不再被默认启动使用。
