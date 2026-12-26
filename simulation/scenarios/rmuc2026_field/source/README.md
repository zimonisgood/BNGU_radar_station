# 官方 STEP 抽取说明

- 官方原件：`UTF-8__RMUC2026_V2.0.0.stp`
- 大小：1,254,821,405 B；SHA-256：
  `8dfe9ebd761e44d91361b3e593bc05416329112217b58cb35800b3cde2ffae33`
- 格式：ISO-10303-21，AP203 `CONFIG_CONTROL_DESIGN` + `SHAPE_APPEARANCE_LAYERS_GROUPS`，
  CREO Parametric 输出，19,922,201 行。
- 单位：所有长度 `SI_UNIT(.MILLI.,.METRE.)`（mm），角度 rad，模型闭合容差 5e-3 mm。
- 根装配：`00_RMUC2026_FINALS_ASM`，26 个顶层实例、446 个
  `NEXT_ASSEMBLY_USAGE_OCCURRENCE`、2,182 个 `PRODUCT`、157,610 个
  `ADVANCED_FACE`。
- 场地主体：子文档 `DOCUMENT_A_ASM`（实体 ID `#0-#740418`），含 420 个
  `MANIFOLD_SOLID_BREP`、6,572 个面。地面在装配后为 `z≈-1627 mm`，
  `x∈[-14000,14000] mm`，`y∈[-5872.22,9120.91] mm`。
- 抽取：`step_shape_probe.py` 用 OCC `STEPControl_Reader` 读取上述实体段，
  以 10 mm 线性偏置三角化，输出 `doc.stl`（CAD mm）。
  该文件 SHA-256 为
  `670a26d6963b770d5c5597ca2ffd044233bd24e47bd626c401b463e414c09095`。
- 原始 STEP 未修改。`outputs/radar-review/task01/split/` 保留 `doc.stp`（44 MB）、
  10 mm 偏置 `doc_def10.stl` 和各段 `.split.json`；其余大分块已删除，可由
  `outputs/radar-review/task01/tools/step_split.py` 从原 STEP 重建。一次性的 OCP
  venv 已删除；复现时用 `python3 -m venv .venv && .venv/bin/pip install cadquery-ocp`。

全量 OCC/XCAF 导入在约 6.8 GB RSS 时崩溃，因此采用按 ID 段切分。根装配中的
`资源区`、`前哨站`、`基地`、`飞镖发射井`、`能量机关`、`HANDAO` 等实例位置已
写入 `official_placements.json`；`DOCUMENT_A_ASM` 网格本身已包含这些静态构件，
所以静态世界只加载该网格，避免重复几何。
