# 曲率自适应分割

在“路径规划”页的曲面处理组选择 **曲率自适应分割**。已选中一个 CAD 面时仅处理该面，
否则处理整个模型。新方法采用独立算法；原有“分割面片”的等参数线 / XOY 网格自动选择逻辑保持不变。

参数窗口默认隐藏详细设置，直接确认即可使用按当前对象尺寸推荐的参数。
勾选“显示详细参数”后可修改阈值，也可恢复自动推荐值。相同对象已保存的设置会恢复，
但详细设置仍默认隐藏。

## 原理与参数

算法先在模型副本上生成带 UV 坐标的控制网格。以网格的连通性处理孔洞和裁剪边界，
在原始 CAD 曲面上求值两个主曲率，并用 `max(abs(k1), abs(k2))` 控制局部尺寸。
每个区域还会检查 CAD 顶点、边中点及内部位置的几何偏差和法向变化；超限区域沿三维局部长轴继续细分。
每个最终连通区域输出一个位于 CAD 有效裁剪域内的代表点及法向。

设待处理对象定向包围盒的对角线为 D，初始推荐值为：

| 参数 | 推荐值 |
| --- | --- |
| 最大区域尺寸 | D / 10 |
| 允许几何偏差 | D / 1000 |
| 最大法向变化 | 10 度 |
| 最小区域尺寸 | D / 10000 |
| 最大区域数量 | 5000 |

长度单位为毫米。区域尺寸采用代表点到区域验证点最大距离的两倍，
几何偏差采用验证点到代表点切平面的距离；法向变化相对于代表点法向。
这些是采样位置上的几何检查，不是整张连续曲面的严格误差上界。
原始曲率无法计算的位置使用直接几何检查并报告诊断，不当作平面处理。
达到最小尺寸、数量或递归限制时，保留完整分区并报告仍未满足要求的区域。

## 后续操作与保存

分割后显示区域边界和代表点。随后使用现有的“生成中心视点”或“生成候选视点”，
继续筛选和路径规划。原始 CAD 面来源、区域编号和候选视点编号保持对应。
新分割成功后旧视点和路径失效；取消或失败不替换当前结果。

区域、边界、参数和检查结果均随 `.swstation` 保存。包含新区域类型的文件使用格式版本 2，
新软件也能读取版本 1；只包含原有分割结果的文件继续保存为版本 1。

## 开发验证

- 算法入口：`curvature_segmentation.segment_curvature_adaptive(shape, config=None, cancelled=None, reference_normal=None)`。
- 输出：`(AdaptivePatch 列表, diagnostics 字典)`；独立于原分割函数。
- `patch_geometry.is_patch_record` 是三种分割结果接入下游几何处理的共同适配入口。
- 单元测试：`tests/test_curvature_segmentation.py`。
- 真实模型验证：`scripts/validate_curvature_segmentation.py`，检查中心、法向、视点、路径和工作站往返。
- 界面验证：`scripts/curvature_ui_smoke.py`，检查独立入口、参数展开和分区显示。

使用已配置 PythonOCC 的项目解释器运行：

```powershell
python scripts/validate_curvature_segmentation.py '<model.igs>' --output-dir diagnostics/curvature_adaptive
python scripts/curvature_ui_smoke.py '<model.igs>' diagnostics/curvature_adaptive/ui
```

本机 BigSurface.IGS 验证文件保存在 Git 忽略的 `diagnostics/curvature_adaptive/`，不复制原始模型。
