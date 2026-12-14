# 项目说明

本项目是基于 PythonOCC / OpenCASCADE 和 Qt 的机器人曲面扫描路径规划桌面软件。
主要流程为 CAD 导入、曲面分割、视点生成与筛选、开放路径规划、速度规划、
位姿变换及 RoboDK 可达性分析。总体介绍见 `README_zh-CN.md`，文档索引见 `docs/README.md`。

文件整理方案见 `docs/plans/PHASE2_REORGANIZATION_PLAN.md` 和
`docs/plans/PHASE3_REORGANIZATION_PLAN.md`。方案中的包目录是迁移目标，当前源码仍采用根目录平级导入。
主要热点、已修复的边界和后续架构决策见 `docs/architecture/ENGINEERING_REVIEW_20261204.md`。

## 主要入口

- `main.py`：界面初始化与业务流程；`state.py`：应用状态和下游结果失效管理。
- `ui_scene.py`：场景树、显示状态与路径点属性编辑；`path_point_edit.py`：固定轴 XYZ
  姿态转换及路径点位姿校验与写入。实时草稿由 `renderer.PathPointOverlay` 单独绘制。
- `ui_view_cube.py`：三维视口右下角的前视、右视、俯视按钮，复用功能区的视图命令。
  OCC 的方向标放在视口左下角，立方体属于 Qt 界面层。
- `ui_theme.py`：全局主题与命令区。应用调色板和样式表共用配色，覆盖弹出列表、输入框、
  选中项、表格和停靠面板。小箭头、勾选标记和停靠按钮由 Qt 绘制并随 QApplication 缓存。
- `cad_io.py`：STEP / IGES 读取；`geometry.py`：几何工具、等参数线分割及分割策略入口。
- `surface_segmentation.py`：XOY 网格裁剪、连通区域分组与 `SurfacePatch` 数据结构。
- `curvature_segmentation.py`：独立的曲率自适应分割与 `AdaptivePatch`；`patch_geometry.py`：区域记录的下游几何适配。
- `viewpoints.py`：视点生成与筛选；`planning.py`：顺序、贪心、ABC、MSCGA 路径规划。
- `speed_planning_core.py`：速度规划；`robodk_bridge.py`：RoboDK 接口。
  可达性检查与候选修复使用工作站映射中的 `UR10` 或 `AUBO-i16` 模型。
  路径和速度导入均使用「前缀 + 序号」命名目标点，空前缀按 `P` 处理。
  RoboDK 4 在添加 Move 指令时记录目标名，须先赋予最终目标名称再创建指令。
- `workstation_io.py`：`.swstation` 工作站保存与恢复。
- `tests/`：单元测试；`scripts/`：模型验证及界面检查脚本；`locales/`：中英文界面资源。

## 启动与环境

在项目根目录使用 `start_software.cmd` 或 `run_integrated_app.ps1` 启动。
`start_software.cmd --check` 仅检查运行环境。环境配置见 `docs/user/ENVIRONMENT_NOTES.md`。
正常启动和 `-ValidateModel` 均在同一个 Python 进程内完成预检并继续运行。
PowerShell 根据预检完成标记，只在预检阶段异常退出码为 `-1` 时重试一次。
几何测试依赖 PythonOCC；阅读测试结果时注意相关测试可能因缺少 OCC 而跳过。
配色回归见 `tests/test_ui_theme.py`，检查实际绘制的下拉项、选中项和帮助文本。
Windows Qt 5 的离屏插件若没有加载字体，运行这些像素测试时将 `QT_QPA_FONTDIR` 指向系统 `Fonts` 目录。
`scripts/ui_smoke.py <STEP文件> <输出目录> [Qt缩放系数]` 使用真实 OCC 窗口检查场景树、位姿编辑、
存档及重新规划，输出截图到指定目录。

## 打包与发布

- `build_software.cmd` 使用已有项目环境生成 PyInstaller 目录包；参数和成品结构见
  `docs/user/PACKAGING.md`，实现为 `scripts/build_software.ps1`、`scripts/build_software.py`
  及 `config/SurfaceScanPlanner.spec`。
- `dist/` 下各版本目录相互独立，可清理旧版本；构建失败也可能留下不完整目录。
  保留包应有 `build-info.json` 的通过记录，并用包内 `check_environment.cmd` 检查。
  发布时复制整个 `SurfaceScanPlanner/`，保留 `_internal/` 及全部依赖资源。
- `build/packaging-tools/` 存放后续构建要复用的打包工具，不属于重复发布包。

## 分割实现与数据约定

- 统一入口为 `geometry.segment_model`，函数默认策略为 `equal_param`。
- `equal_param`：每个原始面按 UV 参数范围等分，使用等参数曲线和
  `BOPAlgo_Splitter` 切割，返回 `TopoDS_Face`；等参数不保证等物理尺寸或等面积。
- `mesh_grid`：按待处理对象的 X/Y 包围范围建立 U×V 网格，裁剪源三角形，
  每个原始面、每个网格单元内再按连通分量生成 `SurfacePatch`。在分析副本上构网，
  保留源 CAD 面引用和原始显示网格。
- `main.segment_faces` 使用 `strategy="auto"`；有选中面时仅处理该面，否则处理整个模型。
  自动策略通过 `inspect_shape_topology` 检查线环：任一面的 wire 数大于 1 时，
  整个待处理对象走 `mesh_grid`，否则走 `equal_param`，不是逐面混合分派。
- `state.current_faces` 可包含 `TopoDS_Face`、`SurfacePatch` 或 `AdaptivePatch`；下游通过
  `patch_geometry.is_patch_record` 识别区域记录，不将新区域伪装成 U/V 网格面片。
  分割更新后通过 `state.invalidate_after_segmentation()` 使旧下游结果失效。
- 分割说明见 `docs/architecture/CAR_DOOR_SEGMENTATION.md` 和
  `docs/user/CAR_DOOR_SEGMENTATION_GUIDE.md`；相关测试为
  `tests/test_surface_segmentation.py`、`tests/test_segmentation_diagnostics.py`。
- 曲率方法通过独立按钮与 `segment_curvature_adaptive` 调用，不加入旧方法的 `auto` 分派。
  数量模式由 `curvature_count.py` 在固定控制网格上自动调参并作连通区域数量修正；
  可选 `target_region_count` / `exact_count`，不传时仍是旧阈值模式。窗口默认目标 100、
  普通模式约 ±5%，精确模式必须恰好 N；每个原始面独立连通部分至少保留一个区域。
  操作方式及参数见 `docs/user/CURVATURE_SEGMENTATION.md`；真实模型验证脚本为
  `scripts/validate_curvature_segmentation.py`，输出保存在 Git 忽略的 `diagnostics/curvature_adaptive/`。
- 工作站加载器兼容格式 1、2、3。采样点、可调视点参数或候选批次写格式 3，只有旧数据时沿用原格式。
- `renderer.clear_scene_safely()` 先清除 OCC 选择引用，再释放临时 AIS 对象。
  同一批自适应区域边界的 compound 和 AIS 对象可随层显隐而复用；
  更换区域集合、打开工作站或清空模型时移除旧对象。
- 本机测试需按 `config/local_environment.ps1` 的已有环境加载 `runtime_environment.configure_runtime()`，
  再导入 OCC；直接使用 PATH 中的默认 Python 不等于项目运行环境。
- 当前名义设备配置为 300 mm 基准距、310×350 mm 扫描区域、250 mm 景深；
  景深对称分配和参考截面随距离成比例是建模假设。U/V 首次默认 3×3，
  旧 U/V 窗口无预览；原 9×11 计算及结果留在历史记录，不覆盖已保存设置。

## 候选视点生成约定

- `viewpoint_sampling.py` 在裁剪曲面上求面中心和同点法向。评分采用九个按面中心局部 X/Y
  近似等面积分布的曲面点。网格和曲率分割在区域三角网可用时保存这九点。
- `viewpoints.py` 用工作站参数生成每片一个中心视点及均匀分布的倾斜视点，默认 6 个、
  天顶角 10°、起始方位 0°。所有视点距代表点 300 mm，局部 +Z 指向代表点。
  筛选累加九项工作距离绝对偏差。同分优先中心视点。下游按 `ViewpointRecord.face_index` 和
  `candidate_index` 识别来源，候选重生成成功后才替换批次并使其下游失效。
- `ui_viewpoints.py` 提供参数对话框、相对位姿及评分面板。相对位姿为 B 在 A 中的位姿。
  场景树与高亮使用同一批视点位姿，工作站或批次更换时清空 A/B。
- 缺少区域采样的旧网格和曲率工作站可查看原结果。使用新筛选时按原参数重新分割。
- 本机真实 CAD 验收使用 `500X250.STEP` 的选中曲面、`BigSurface.IGS` 整件和 `CarDoor.step`
  整件，分别覆盖 UV、曲率自适应和带孔网格分割。数值复核、真实 Qt 截图和存档见
  `diagnostics/real_cad_viewpoints/`。

## 路径点位姿与显示约定

- 场景树中的 `P001` 等编号取自 `optimal_path` 的当前顺序。选中、单点显隐及手调位姿
  使用同一批最优视点的索引，重新规划后按该索引延续。工作站将单点显隐存于
  `path.hidden_points`，旧档缺省为全显示，仍受原最优视点层开关控制。
- 「反转路径」原地反转 `optimal_path`。场景树、CSV 和 RoboDK 路径导入沿用新顺序；
  保留视点、手动位姿、单点显隐和逐点碰撞结果。速度方案与可达性报告按路径顺序失效。
- 应用位姿会同步更新最优视点坐标、位姿对和来源记录，来源类型为 `manual`。
  重新规划使用编辑后的点，自动可达性修复保留手调记录并报告仍不可达的点。
  新的最优视点批次清除旧的编辑及显隐索引。
