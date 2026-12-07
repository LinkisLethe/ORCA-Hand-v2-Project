# 软件接入

当前 STS3215 控制程序已整合到 [`software/orca_core`](../software/orca_core)，来源为 `test` 分支提交 `c787ec8`。该目录随仓库一起下载，不再需要初始化子模块。

## 安装与启动

进入控制程序目录，按其中的 [README](../software/orca_core/README.md) 安装环境：

```bash
cd software/orca_core
```

Windows 使用 `start_orca.bat` 或 `start_orca.pyw`。环境配置、缓存和模型下载均相对于控制程序目录。

检查共享配置（不连接机械手或摄像头）：

```bash
python scripts/check_checkout.py
```

功能说明：[关节控制](../software/orca_core/docs/joint_control.md)、[STS3215 接入](../software/orca_core/docs/sts3215.md)、[视觉跟随](../software/orca_core/docs/vision.md)。程序包含限位标定、保存姿态和逐关节角度采样。视觉防碰撞仍需完成实物匹配与角度标定；保存的端点和姿态属于当前这只机械手，不能直接套用到另一只手。

## 来源与更新

| 目录 | 用途 |
|---|---|
| `software/orca_core` | 本项目 STS3215 控制程序，普通目录 |
| `software/orca_core_official` | 官方参考代码，固定提交的子模块 |
| `hardware/official` | 官方 V1000 硬件模型，固定提交的子模块 |

控制代码基于 N-B 版本开发，原 SCS225 内容归档于 [`legacy/scs225`](../software/orca_core/legacy/scs225)。来源版本见 [`sources.json`](../sources.json)。硬件打印文件、BOM 和课程教程保留在原有目录。

两个控制代码目录的 Python 包都叫 `orca_core`，不要安装进同一个环境。`scripts/setup_sources.py` 会跳过已经内置的代码，只初始化仍作为子模块的参考来源。后续直接在 `software/orca_core` 内修改并在本项目提交，无需更新该目录的子模块指针。
