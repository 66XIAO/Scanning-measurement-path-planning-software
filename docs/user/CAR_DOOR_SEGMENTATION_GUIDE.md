# 车门曲面分割与扫描参数复现指南

## 1. 一句话原理

普通矩形自由曲面继续使用等参数线切面；像车门这样包含大量孔洞和裁剪边界的曲面，
先生成保留孔洞的三角网格，再把每个三角形裁剪到 XOY 网格中，最后从每个连通面片
生成一个真实位于原曲面上的中心点和法向，由此得到后续扫描视点和路径点。

## 2. 为什么车门不能继续使用旧方法

确认使用的 `真实组件最终版.step` 并不是规则矩形参数面：

- 文件约 65.97 MB；
- OCC 读取后是一个大 B-spline face；
- face 内有 52 条裁剪边界；
- `BRepCheck_Analyzer` 报告 `UnorientableShape`。

旧算法逐条生成 U/V 等参数线，再反复调用三维布尔切分。切线穿过孔洞时，可能产生
重叠或错误拓扑，因此面积检查会拒绝部分切分。把容差调大只会隐藏重叠，不能解决
问题。

## 3. 当前实现的完整流程

1. 软件导入 STEP，并统计 face 和 wire 数量。
2. 若所有 face 均无内环，自动使用原来的 `equal_param`。
3. 若发现多 wire trimmed face，自动使用 `mesh_grid`。
4. OCC 只负责把原始 face 三角化，不把每个三角形变成临时 BRep face。
5. 每个三角形在 XOY 平面中与 U x V 网格矩形裁剪，而不是只按三角形重心归类。
6. 同一网格内再按共享边求连通分量；孔洞两侧的材料不会被合并为一个面片。
7. 每个连通面片选择一个真实三角形内部 UV 点，在原始 B-spline 曲面上重新计算
   精确中心点和法向。
8. 中心视点沿法向偏移 `VIEWPOINT_DISTANCE`，当前配置值为 300 mm。
9. 后续候选视点、碰撞包围盒、路径排序和速度规划继续使用这些中心和法向。

关键代码：

- `surface_segmentation.py`：网格裁剪、连通分量和 `SurfacePatch`。
- `geometry.py`：自动策略路由、法向和 OBB 兼容。
- `main.py`：UI 调用、中心点和诊断信息。
- `scripts/validate_car_door_segmentation.py`：真实 STEP 无界面回归。

## 4. 当前设备配置与默认 U/V

当前采用用户确认的 MetraSCAN 配置：参考工作距离 300 mm，扫描区域 310 x 350 mm，
景深 250 mm。设备规格来源：
[Creaform 官方规格](https://www.creaform3d.com/products/portable-3d-scanners/optical-3d-scanner-metrascan/technical-specifications?sc_lang=en)。

以 300 mm 处的 310 x 350 mm 为参考截面、景深对称分布以及截面宽高与距离成正比，
均为本项目采用的建模假设：近端 175 mm，远端 425 mm；W(z)=310z/300，H(z)=350z/300。
配置记录在 `config.py`，本次未增加三维视野显示。

车门 XOY 范围约 837 x 970 mm，暂按 X 对应 310、Y 对应 350 mm，不额外引入裕量：

```text
U = ceil(837 / 310) = 3
V = ceil(970 / 350) = 3
单元约为 279 x 323.3 mm
```

因此首次默认改为 **U=3，V=3**。窗口只保留 U/V 和确认、取消按钮。
已保存的 U/V 继续恢复；默认值不根据每个导入模型动态重算。
实际连通区域数量不一定等于 U*V。等参数方法中的 U/V 是参数域分段数，不能保证相同物理尺寸。
2026-11-14 对同一原车门模型验证：3×3 得到 9 个非空网格、10 个连通区域，
分区／源网格面积比 0.999999894247，无无效中心点或法向；记录入口见下方复现命令。

## 5. 距离参数与历史设置

中心视点距离继续取 `VIEWPOINT_DISTANCE=300 mm`，其数值现有设备规格依据。
旧设置 9 x 11 来自 2026-08-08 的另一份扫描范围说明：130 x 120 mm、激光网格 30 x 17 mm，
结合半网格裕量得到保守单元 100 x 90 mm，再由车门尺寸向上取整得到 9 x 11。
该设置当时得到 90 个非空网格、92 个连通面片，面积比约 0.999999894。
这些是历史实验结果，不用于描述新版 3 x 3 的实际结果。原始记录保留在
`docs/history/CAR_DOOR0808_WORKLOG.md` 和 `diagnostics/cardoor0808/scanner_grid_study/`。

## 6. 使用和复现

双击项目根目录的 `start_software.cmd`，然后：

1. 导入 `真实组件最终版.step`。
2. 选择 `Segment Faces`。
3. 使用默认的 U=3、V=3。
4. 允许软件显示 `Input Geometry Warning`；这是原 STEP 的 BRep 质量警告，不是
   分割失败。
5. 继续执行 `Compute Centers` 和 `Generate Viewpoints`。

无界面验证示例：

```powershell
conda run -n '<包含 PythonOCC 的环境名称>' python `
  scripts\validate_car_door_segmentation.py `
  '<真实组件最终版.step的路径>' --u 3 --v 3 --summary-only `
  --json-output diagnostics\cardoor0808\scanner_grid_study\mesh_grid_u3_v3.json
```

区域数量以实际输出为准；检查分区/源网格面积比、中心点和法向。新版实测入口见 diagnostics/cardoor0808/scanner_grid_study/mesh_grid_u3_v3.json。

## 7. 文件组织和验证边界

- 代码、测试、脚本和文档放在对应的源目录。
- 真实模型 JSON 归入 Git 忽略的 `diagnostics/cardoor0808/`。
- 不复制真实 STEP 到仓库，不在项目根目录生成过程文件。
- 当前显示方式是“原曲面 + 彩色面片代表点”，不是对每个三角形整体染色。
- 自动化结果不等于实际扫描覆盖验收；最终仍需在真实扫描仪最佳距离下检查漏扫、
  重叠率、边缘质量和机器人可达性。

