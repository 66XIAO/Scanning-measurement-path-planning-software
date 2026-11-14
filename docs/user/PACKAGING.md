# Windows 打包与发布

本项目采用 PyInstaller **onedir 目录包**：一个 GUI 可执行程序，加随包携带的
Python、OpenCASCADE、Qt、NumPy 等依赖和资源。接收者无需另装 Python / Conda。
RoboDK 桌面软件仍为可选的独立安装项，不随本软件打包。

## 日常命令

在项目根目录执行；也可以双击 `build_software.cmd`。

| 命令 | 用途 |
| --- | --- |
| `build_software.cmd -CheckOnly` | 检查 CAD/Qt 运行环境与打包工具，不生成发布包 |
| `build_software.cmd -InstallTools -CheckOnly` | 首次准备打包工具，然后检查；需要能访问 pip 包源 |
| `build_software.cmd` | 使用当前工作区代码生成新的目录包 |
| `build_software.cmd -Version 0.2.0` | 指定本次版本号 |
| `build_software.cmd -Version 0.2.0 -Console` | 保留控制台，便于诊断 DLL、CAD、GUI 问题 |

首次准备工具仅将固定版本的 PyInstaller 及其依赖装入项目的
`build/packaging-tools/`，不升级现有 CAD / Qt / NumPy 环境。
打包使用与 `start_software.cmd` 相同的 `config/local_environment.ps1` 配置，
也支持已有的 `SCANNING_APP_PYTHON_EXE` / `SCANNING_APP_CONDA_ENV` 设置。
如果使用独立 OCC 前缀，继续配置 `SCANNING_APP_OCC_PREFIX`。
Windows 程序应在相应架构的 Windows 开发环境中构建。

## 成品结构

每次构建生成独立的 `dist/SurfaceScanPlanner-版本-UTC时间/SurfaceScanPlanner/`。
旧发布目录不会覆盖或删除。应将最后一级 **整个 SurfaceScanPlanner 目录**打包成 ZIP
或交给安装器，不要仅复制 EXE。

| 成品中的路径 | 内容 |
| --- | --- |
| `SurfaceScanPlanner.exe` | 用户启动入口，默认不显示控制台 |
| `_internal/python312.dll` 等 | 对应构建环境的 Python 运行时，文件名随 Python 版本变化 |
| `_internal/OCC/`、`_internal/TK*.dll` | PythonOCC 扩展模块及 OpenCASCADE 原生库 |
| `_internal/PySide6/` 或 `PyQt5/` | 选定的一种 Qt 绑定、DLL 与 platforms、SVG 等插件 |
| `_internal/numpy/` 等 | 分析到的 Python 扩展与第三方依赖 |
| `_internal/occt-resources/` | OpenCASCADE 着色器、单位定义及交换格式资源 |
| `_internal/assets/`、`_internal/locales/` | 图标与中英文资源 |
| `build-info.json` | 软件版本、构建时间、Git 提交/工作区状态、依赖版本、自动检查结果 |
| `check_environment.cmd` | 对成品执行依赖检查，退出码 0 表示通过 |
| `PACKAGING.md` | 本说明 |

具体 DLL 和包子目录由当前依赖版本决定。Python 源码通常收录为字节码，
第三方原生模块仍以 `.pyd` / `.dll` 交付；打包不是源码加密或 C++ 原生编译。
单文件模式依然需要 DLL，通常在运行时释放到临时目录。本项目优先维护目录包，
减少大型 CAD/GUI 依赖每次解包的成本，方便检查缺失文件。

## 清理历史发布目录

`dist/` 下各个带版本号和时间的目录相互独立，可以只保留一个确认可用的版本，
删除其余历史目录。构建失败也可能留下空目录或不完整的包；保留前应确认
`SurfaceScanPlanner/build-info.json` 中的 `validation.status` 为 `passed`，
并运行该包内的 `check_environment.cmd` 检查依赖。

清理时删除整个旧版本目录；保留包里的 `_internal/`、DLL 和资源目录必须完整保留。
打包命令仍会为每次构建创建新目录，不会自动清理历史版本。
`build/packaging-tools/` 是后续打包使用的工具目录，不属于重复发布包。

## 随迭代维护

- 修改已有业务模块后，重新执行同一命令即可；使用当前工作区内容，包含尚未提交的修改。
- 普通 `import` 依赖由 PyInstaller 分析；PythonOCC Core/Extend 与 Qt 动态模块另有显式收集。
- `assets/`、`locales/` 下新增文件会随目录自动收集。
- 新增运行时动态导入、插件、自定义资源目录或大型第三方依赖时，更新
  `config/SurfaceScanPlanner.spec` 的 `hiddenimports`、`datas` 或 hooks。
- 更换原生依赖版本后，重新构建并验证成品；不要向旧目录随意混放不同版本 DLL。
- `config/local_environment.ps1`、测试、诊断、历史导出、个人标定、CAD 模型和工作站
  不作为项目资源打包；模型/工作站由用户自行打开。

构建目录 `build/` 和交付目录 `dist/` 已由 Git 忽略。
发布包带有 PythonOCC 的 LICENSE / AUTHORS；正式对外分发前还应整理所用依赖的许可文件。

## 检查与运行数据

构建末尾会从另一个工作目录启动成品 `--check`，移除开发机的 Python / Conda / OCC /
Qt 路径设置，并将 PATH 缩到 Windows 系统目录，确认原生模块、Qt、语言与图标资源
能从包内加载。通过后才写入 `build-info.json` 的通过结果。
失败时保留构建目录中的 `frozen-check.json`（若进程已运行到 Python 入口）及 PyInstaller
诊断文件，命令返回非零退出码。

| 数据 | 位置 |
| --- | --- |
| GUI 无控制台时的输出与错误 | `%LOCALAPPDATA%/SurfaceScanPlanner/logs/application.log` |
| 默认算法绘图、标定等相对输出 | `%LOCALAPPDATA%/SurfaceScanPlanner/data/` |
| 用户主动保存的工作站、CSV、标定 | 保存对话框中选择的位置 |
| Qt 界面偏好 | 继续沿用 Qt 用户设置目录 |

进一步验证：在另一台未安装 Python/Conda 的兼容 Windows 机器上，解压后启动 EXE，
检查界面、图标、中英文切换，导入 STEP/IGES，执行分割、视点、路径/速度规划、
保存并重开工作站；使用 RoboDK 功能时另装 RoboDK 并连接工作站。
构建中的依赖检查不代替这些完整工作流检查。

技术依据：[PyInstaller spec 文件](https://pyinstaller.org/en/stable/spec-files.html)、
[资源路径](https://pyinstaller.org/en/stable/runtime-information.html)、
[依赖 hooks](https://pyinstaller.org/en/stable/hooks.html)。
