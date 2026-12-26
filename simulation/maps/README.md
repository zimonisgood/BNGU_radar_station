# 参考地图

## 默认西侧双车场景

`west.reference.pcd` 和 `west.manifest.json` 来自西侧无车场景，共 499 帧、49,580 个体素点，体素边长 0.08 m。雷达站位于场地坐标 (-15.5, 0, 3.84) m，下倾 14°。更改站位或遮挡物后应重新采集。

在仓库根目录打开两个已加载 Jazzy 的终端。终端一启动西侧空场，关闭配准以免依赖旧地图。

```bash
ros2 launch launch/simulation.launch.py field_scenario:=rmuc2026_field field_targets:=west_empty field_registration:=false ros_domain_id:=87 rviz:=false
```

终端二把新地图导出到临时目录。核对结果后再替换对应的 PCD 和清单。

```bash
ROS_DOMAIN_ID=87 /usr/bin/python3 simulation/export_reference.py \
  --layout build/sim-p0/assembly/87/west.layout.json \
  --output /tmp/west.reference.pcd --manifest /tmp/west.manifest.json \
  --duration 50 --voxel 0.08 --forbid-targets
```

## 旧侧向场地

历史参考点云：`rmuc2026_field.reference.pcd`（二进制 PCD，字段 `x y z intensity`，
`map_frame=field`，长度单位 m，体素 0.10 m，18,255 点）。

该清单同时是 Task 02 ICP 的 `target_metadata` 和背景过滤的 `prior_metadata`；
ICP 会校验 `map_frame`、PCD 点数、单位和 SHA-256，失败时不输出有效配准。

旁车清单：`rmuc2026_field.manifest.json`，记录：

- `map_frame=field`、`length_unit=m`；
- 源话题、帧数、输入/有限点、仿真与墙钟采集窗口；
- `T_field_from_lidar`、`world_from_field`、雷达装配位姿；
- 场地网格、STEP、SDF 的 SHA-256；
- 0.25 m 覆盖网格、盲区簇、控制点误差；
- `dynamic_target_ids=[]`（静态参考不允许测试目标）。

重新生成：

```bash
source /opt/ros/jazzy/setup.bash
source build/verify/install/local_setup.bash
export ROS_DOMAIN_ID=87
/usr/bin/python3 simulation/export_reference.py \
  --layout simulation/scenarios/rmuc2026_field/layout.json \
  --world simulation/scenarios/rmuc2026_field/worlds/field_static.sdf \
  --output /tmp/rmuc2026_field.reference.pcd \
  --manifest /tmp/rmuc2026_field.manifest.json \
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
simulation/tools/check_pcd_pcl.sh simulation/maps/rmuc2026_field.reference.pcd
```
