# 官方 STEP 抽取说明

- 官方原件：`RMUC2027_V1.0.0.stp`（未随仓库分发，保留在本机 `~/Downloads/`）
- 来源：RoboMaster 社区《RMU 2027场地图纸&可移动道具开源》（2026-10-15）
- 大小：653,443,279 B
- MD5：`3d3d6a411f44e9a4983794261b3f0bf7`
- SHA-256：
  `a5ad3ede3b7674fc98f2e73b71717216383cb2b4b5dcdbe900c2038918bea8e0`
- 格式：ISO-10303-21，AP203 `CONFIG_CONTROL_DESIGN` +
  `SHAPE_APPEARANCE_LAYERS_GROUPS`，CREO Parametric 输出。
- 单位：长度 `SI_UNIT(.MILLI.,.METRE.)`（mm），角度 rad。
- 根装配：`00_RMUC20270001_ASM`，18 个顶层实例、84 个
  `NEXT_ASSEMBLY_USAGE_OCCURRENCE`、49 个 `PRODUCT`、406 个
  `MANIFOLD_SOLID_BREP`、110,586 个 `ADVANCED_FACE`，最大实体 ID 4,774,318。

## 转换方法

1. 对 653 MB 的完整 STEP 直接运行 XCAF 导入耗时过长且内存超过 4.8 GB，因此按根
   装配的 18 个顶层实例拆分，为每块补上根包装与关系记录后单独读取。
2. 使用 OCP（OpenCASCADE，`cadquery-ocp 8.0.1.2.0`）的 `STEPCAFControl_Reader`
   读取子装配，按 80 mm 线性偏置调用 `BRepMesh_IncrementalMesh` 三角化
   （整个场地源网格合计 1,641,734 个三角形）。
3. 通过 `XCAFDoc_ColorTool.GetColor_s(..., XCAFDoc_ColorSurf, ...)` 读取每个
   face 子标签的面颜色；无颜色面回退为 solid/label 颜色，仍缺失时用中灰
   `[0.5, 0.5, 0.5]`。按颜色合并后得到 42 组面网格，写入
   `meshes/field_color_00.stl` … `field_color_41.stl` 和 `meshes/palette.json`。
4. 使用 VTK 清理重合点并减面（`vtkQuadricDecimation`）：视觉网格合计
   189,329 个三角形，保留 42 种原始面颜色。
5. 碰撞网格由同一份三角化几何生成：清理并减面为 60,000 个三角形的
   `meshes/field_collision.stl`，保留地面、中央高地、隧道、基地、资源区等全部
   高度起伏（z 范围 -0.3 m 至 3.4979 m），不是平板或盒子。`build_scene.py`
   在 SDF 中只挂这一份 `<collision><geometry><mesh>`。

## 坐标系

官方 STEP 未声明场地坐标基准。`scenario.yaml` 使用临时基准：

- CAD mm 原点 `[0.0, 1624.34365, -1641.34367649]` 对应 `field` 原点，即场地
  中心线地面顶面；`+X` 为 CAD +X（长边），`+Y` 为 CAD +Y（宽边），`+Z` 向上。
- 2027 场地地面实测为向长边两侧倾斜约 1.5° 的 V 形，长边边缘比中心线低约
  0.2 m；网格保留这一坡度。
- 碰撞网格与视觉网格使用同一基准，单位均为 m（STL 顶点已是 field 米制）。

原始 STEP 未修改。`meshes/` 中每个 STL 的 SHA-256、三角形数与包围盒记录在
`meshes/palette.json`，几何与颜色转换的一次性 OCP/VTK 环境不随仓库保留。
