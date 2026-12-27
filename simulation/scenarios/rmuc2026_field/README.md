# RMUC 2026 场地网格与早期测试世界

2026 场地已由 [RMUC 2027 场地](../rmuc2027_field/README.md) 替换，默认仿真使用 [rmuc2027_radar_baseline](../rmuc2027_radar_baseline/generate.py)。本目录仅作为 2026 历史场景保留，下文的侧向布站、灰色场地和圆柱只用于复现早期测试。

场景以官方 STEP 导出的轻量 STL 和外部 Gazebo 装配生成。仓库包含提取后的网格及四个可直接运行的世界。原始 STEP 文件不随仓库分发。重新生成前先运行下方装配生成命令。

## 文件

| 文件 | 作用 |
|---|---|
| `scenario.yaml` | 场地、临时基准、world→field、雷达位姿和源文件哈希 |
| `build_scene.py` | 烘焙 field 坐标系网格并生成四个 SDF 世界和 `layout.json` |
| `source/doc.stl` | 从官方 STEP 的 `DOCUMENT_A_ASM` 子文档抽取的 10 mm 偏置 STL（CAD mm） |
| `meshes/field.stl` | 已烘焙到 `field` 坐标系、单位为 m 的轻量场地网格（48,343 三角形） |
| `worlds/field_static.sdf` | 静态参考世界，无测试目标 |
| `worlds/field_single_target.sdf` | 含单个静态测试目标（field `(-3,0)`）的测试世界 |
| `worlds/field_with_targets.sdf` | 含两个静态测试目标的测试世界 |
| `worlds/field_camera_target.sdf` | 任务 04 相机验收世界：field `(-3,-6)` 的近侧红色色靶，底部无遮挡 |
| `official_placements.json` | 官方根装配 26 个顶层实例的位姿（相机/场地文档用） |
| `layout.json` | 生成后的机器可读清单，含控制点、变换矩阵和哈希 |

## 坐标基准（临时）

官方 STEP 只声明 `SI_UNIT(.MILLI.,.METRE.)`，没有命名的 field 坐标系、地理参考或
雷达安装基准。因此本场景使用临时基准：

- `field` 原点：CAD 地面 `z=-1627.0 mm` 上，28×15 m 地面的实测中心
  `(0, 1624.34365, -1627.0) mm`。
- `field +X`：CAD +X（长边）；`field +Y`：CAD +Y（宽边）；`field +Z`：向上。
- 单位：m。
- 雷达站保持 `world` 原点和现有倒置装配；`world→field` 为
  `translation=(17, 0, 0) m`, `yaw=-90°`。17 m 是 P0 临时布站距离，不是官方值。

控制点（field 米制）：

| 点名 | x | y |
|---|---:|---:|
| A | -14.000004 | -7.4965655 |
| B | +14.000004 | -7.4965655 |
| C | +14.000004 | +7.4965655 |

名义设计值 28×15 m；CAD 地面实测 28.000008×14.993131 m。AB=28.000008 m，
BC=14.993131 m，AC=31.761524 m，对应误差 0.000008 / -0.006869 / -0.003236 m，
方向误差 ≤0.011°，均满足 ≤1 cm。

## 构建

```bash
ASSEMBLY_RUNTIME="$PWD/build/sim-p0/assembly" ~/Documents/gazebo_ws/start-radar-assembly.sh --generate
/usr/bin/python3 simulation/scenarios/rmuc2026_field/build_scene.py --force
```

## 运行

```bash
source /opt/ros/jazzy/setup.bash
source build/verify/install/local_setup.bash
ros2 launch launch/simulation.launch.py \
  field_scenario:=rmuc2026_field field_targets:=false gui:=false rviz:=false \
  ros_domain_id:=87 gz_partition:=bngu_field_run02
```

`field_targets:=false` 使用静态参考世界；`field_targets:=single` 使用单目标世界；
`field_targets:=camera` 使用任务 04 的近侧色靶世界；`field_targets:=true` 使用双目标世界。
静态参考录制必须使用 `field_targets:=false`，否则 `export_reference.py --forbid-targets` 会拒绝。

任务 04 相机链路：

```bash
ros2 launch launch/simulation.launch.py \
  field_scenario:=rmuc2026_field field_targets:=camera \
  field_registration:=false field_camera:=true gui:=false rviz:=false
```

`station_assembly/fusion.py` 给 Gazebo 针孔图像施加畸变后发布到
`/camera/image_raw`，并用 `camera_optical_frame` 发布 `/camera/camera_info`；
相机节点消费这两个规范话题，不直接使用 Gazebo 内部的 sensor 帧名。

Task 02 的配准/背景/聚类链路在该命令上追加
`field_registration:=true`（默认即 true），并使用
`simulation/maps/rmuc2026_field.manifest.json` 作为 ICP 的 `target_metadata` 和
背景过滤的 `prior_metadata`；仿真参数位于 `src/registration/config/registration_sim_params.yaml`、
`src/preprocess/config/preprocess_sim_params.yaml`、`src/segment/config/segment_sim_params.yaml`。

## 导出与校验

另开终端，加载相同环境，设置 `export ROS_DOMAIN_ID=87`。先用静态场地录制两次，第二次将 run01 改为 run02。

```bash
/usr/bin/python3 simulation/export_reference.py \
  --layout simulation/scenarios/rmuc2026_field/layout.json \
  --world simulation/scenarios/rmuc2026_field/worlds/field_static.sdf \
  --output /tmp/run01.pcd --manifest /tmp/run01.manifest.json \
  --duration 20 --voxel 0.10 --forbid-targets

/usr/bin/python3 simulation/validate_reference.py /tmp/run01.pcd /tmp/run02.pcd \
  --manifest-a /tmp/run01.manifest.json --manifest-b /tmp/run02.manifest.json
```

生产参考 PCD 位于 `simulation/maps/rmuc2026_field.reference.pcd`，其
`map_frame=field`、长度为 m。盲区由 `export_reference.py` 的 0.25 m 网格统计，
主要来自 Mid-70 70° 圆形视场外的近场两角和中心结构遮挡。
