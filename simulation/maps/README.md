# 参考地图

## 默认西侧双车场景

`west.reference.pcd` 和 `west.manifest.json` 来自 RMUC 2027 场地的西侧无车场景
（`rmuc2027_field`，`west_empty`），共 419 帧、49,418 个体素点，体素边长
0.08 m，0.25 m 覆盖网格覆盖率 0.500。雷达站位于场地坐标 (-15.5, 0, 3.84) m，
下倾 14°。更改站位、场地或遮挡物后应重新采集。

在仓库根目录打开两个已加载 Jazzy 的终端。终端一启动西侧空场，关闭配准以免依赖旧地图。

```bash
ros2 launch launch/simulation.launch.py field_scenario:=rmuc2027_field field_targets:=west_empty field_registration:=false ros_domain_id:=87 rviz:=false
```

终端二把新地图导出到临时目录。核对结果后再替换对应的 PCD 和清单。

```bash
ROS_DOMAIN_ID=87 /usr/bin/python3 simulation/export_reference.py \
  --layout build/sim-p0/assembly/87/west.layout.json \
  --output /tmp/west.reference.pcd --manifest /tmp/west.manifest.json \
  --duration 50 --voxel 0.08 --forbid-targets
```

## 静态场地参考图

`rmuc2027_field.reference.pcd` 与 `rmuc2027_field.manifest.json` 来自 2027 静态
场地（无测试目标），共 399 帧、20,018 个点，体素边长 0.10 m，覆盖率 0.302。
该清单同时是 Task 02 ICP 的 `target_metadata` 和背景过滤的 `prior_metadata`；
ICP 会校验 `map_frame`、PCD 点数、单位和 SHA-256，失败时不输出有效配准。

清单记录：

- `map_frame=field`、`length_unit=m`；
- 源话题、帧数、输入/有限点、仿真与墙钟采集窗口；
- `T_field_from_lidar`、`world_from_field`、雷达装配位姿；
- 场地 42 色视觉网格、碰撞网格、SDF 的哈希；
- 0.25 m 覆盖网格、盲区簇、控制点误差；
- `dynamic_target_ids=[]`（静态参考不允许测试目标）。

重新生成：

```bash
source /opt/ros/jazzy/setup.bash
source build/verify/install/local_setup.bash
export ROS_DOMAIN_ID=87
/usr/bin/python3 simulation/export_reference.py \
  --layout simulation/scenarios/rmuc2027_field/layout.json \
  --world simulation/scenarios/rmuc2027_field/worlds/field_static.sdf \
  --output /tmp/rmuc2027_field.reference.pcd \
  --manifest /tmp/rmuc2027_field.manifest.json \
  --duration 40 --voxel 0.10 --forbid-targets
```

两次一致性校验：

```bash
/usr/bin/python3 simulation/validate_reference.py \
  run_a.pcd run_b.pcd --manifest-a run_a.manifest.json \
  --manifest-b run_b.manifest.json
```

PCL 载入校验：

```bash
simulation/tools/check_pcd_pcl.sh simulation/maps/rmuc2027_field.reference.pcd
```

`rmuc2026_field.*` 参考地图和 `west` 的旧版 2026 采集结果已被 2027 版本替换；
需要复现旧场景时请从 git 历史取回对应文件并使用 `rmuc2026_field` 场景。
