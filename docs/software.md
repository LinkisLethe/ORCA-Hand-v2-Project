# 软件接入

当前 STS3215 右手控制程序位于 [`software/orca_core`](../software/orca_core)，作为普通目录随本仓库一起下载。日常开发、环境安装和运行都从这个目录开始。

## 阅读顺序与代码入口

| 目的 | 入口 |
|---|---|
| 首次安装与启动 | [控制程序 README](../software/orca_core/README.md) |
| 了解代码布局、核心模块和数据流 | [代码导览](../software/orca_core/docs/code-guide.md) |
| 使用桌面界面、标定、姿态与猜拳游戏 | [桌面操作手册](../software/orca_core/docs/desktop-guide.md) |
| 查看关节控制与舵机操作细节 | [关节控制](../software/orca_core/docs/joint_control.md) · [STS3215 接入](../software/orca_core/docs/sts3215.md) |
| 安装视觉环境、诊断识别与跟随 | [视觉跟随](../software/orca_core/docs/vision.md) |

软件目录的职责如下；更细的调用关系见代码导览。

| 相对于 `software/orca_core/` 的路径 | 职责 |
|---|---|
| `start_orca.bat`、`start_orca.pyw`、`orca_core/launcher.py` | Windows 启动与桌面入口 |
| `orca_core/` | 手动控制、标定、姿态、硬件驱动及公共 API |
| `orca_core/vision/` | 手势识别、视觉跟随、猜拳与视觉诊断 |
| `configs/sts3215-right/` | 当前右手的配置、已记录限位、方向和姿态 |
| `scripts/` | 环境配置、模型安装、校验与设备诊断入口 |
| `tests/` | 自动化测试 |
| `examples/`、`tools/` | API 示例与维护工具 |
| `legacy/scs225/` | 历史 SCS225、ROS/RViz 实验资料 |

## 安装与启动

从仓库根目录进入控制程序目录，按其中的 [README](../software/orca_core/README.md) 安装并激活环境：

```bash
cd software/orca_core
```

Windows 使用 `start_orca.bat` 或 `start_orca.pyw`。环境配置、缓存和模型下载均相对于控制程序目录。桌面启动后会尝试连接机械手；仅查看命令参数可以运行 `python -X utf8 -m orca_core.launcher --help`。

摄像头手势识别、视觉跟随和猜拳还需要单独安装视觉环境与模型，安装命令见 README 和视觉跟随文档。下载代码本身不等于已经具备完整的离线运行环境。

## 提交前验证

在 `software/orca_core/` 内、激活环境后检查依赖和共享配置（以下命令不连接机械手或摄像头）：

```bash
python -m pip check
python -X utf8 -m orca_core.launcher --help
python scripts/check_checkout.py
```

开发测试使用项目的 `uv` 环境：

```bash
uv sync --locked --group dev
uv run pytest tests/ -n0
```

提交共享运行配置后，可运行 `python scripts/check_checkout.py --git` 检查配置是否已纳入版本控制。该检查不会确认 GitHub 上传状态、模型是否已下载或机械手的实际动作表现。

保存的端点和姿态属于当前这只机械手，不能直接套用到另一只手。视觉防碰撞仍需完成实物匹配与角度标定。自动化测试通过也不代表完成了实物运动验证。

## 来源与更新

| 目录 | 用途 |
|---|---|
| `software/orca_core` | 本项目 STS3215 控制程序，普通目录 |
| `software/orca_core_official` | 官方参考代码，固定提交的子模块 |
| `hardware/official` | 官方 V1000 硬件模型，固定提交的子模块 |

控制代码基于 N-B 版本开发，原 SCS225 内容归档于 [`legacy/scs225`](../software/orca_core/legacy/scs225)。[`sources.json`](../sources.json) 记录了上游来源与历史导入提交；其中内置控制程序的 `commit` 表示导入基线，后续项目版本以本仓库 Git 历史为准。硬件打印文件、BOM 和课程教程保留在原有目录。

两个控制代码目录的 Python 包都叫 `orca_core`，不要安装进同一个环境。`scripts/setup_sources.py` 会跳过已经内置的代码，只初始化仍作为子模块的参考来源。后续直接在 `software/orca_core` 内修改并在本项目提交，无需更新该目录的子模块指针。
