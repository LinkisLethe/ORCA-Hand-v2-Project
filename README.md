# ORCA Hand 课程项目

## 机械手控制程序

代码入口是 [`software/orca_core`](software/orca_core)。其中包含 STS3215 右手桌面控制、
限位标定、姿态保存与回放、摄像头手势识别、视觉跟随和猜拳游戏。
控制程序随本仓库一起下载，无需初始化该目录的子模块；Windows 启动入口为
`software/orca_core/start_orca.bat`。

| 要做什么 | 阅读入口 |
|---|---|
| 安装环境、启动程序 | [控制程序 README](software/orca_core/README.md) |
| 了解目录、模块职责和控制调用关系 | [代码导览](software/orca_core/docs/code-guide.md) |
| 操作桌面、标定、姿态与视觉功能 | [桌面操作手册](software/orca_core/docs/desktop-guide.md) |
| 查看软件边界、验证命令和来源 | [软件接入](docs/software.md) |

主程序位于 `software/orca_core/orca_core/`，当前右手配置位于
`software/orca_core/configs/sts3215-right/`，测试位于 `software/orca_core/tests/`。
`legacy/scs225/` 保存历史实验；`software/orca_core_official` 是独立的官方参考子模块。
视觉防碰撞仍有待完成的实物标定，不能视为已验证的整手保护。

方案：**V1000 右手＋N-B 安装件＋飞特 STS3215 新舵机**。整手需 17 个舵机，首批先买 1 个测试。当前已整理好前期交接文件，下一步是采购、打印和实物验证。

## 按分工打开文件

| 负责什么 | 打开哪个文件 | 现在做什么 |
|---|---|---|
| Proposal | [项目目标、预算和提交要求](docs/project.md) | 完成并核对两页内的 proposal |
| 采购 | [Excel 材料清单](hardware/bom/ORCA_v2_Feetech_BOM_中文.xlsx) | 舵机先买 1 个，核对其余配件和耗材 |
| 打印与硅胶 | [3MF 工程](hardware/3d_print/ORCA_v1000_NB_Right_P1S.3mf) · [打印说明](hardware/3d_print/README.md) | 准备 1 kg PLA、约 40–50 g 软 TPU 和硅胶材料 |
| 装配与测试 | [中文教程](docs/tutorial.md) | 先完成单舵机测试和一根手指，再扩展整手 |

**打印盘＝同一批摆在打印机平台上的零件。** 工程共 8 盘，通常分 8 批打印，使用同一块实体打印板即可。文件采用 P1S / 0.4 mm 预设；学校若用 P2S、A1 或 H2D，先切换对应机型再切片。

## Reference

[资料来源](docs/sources.md) · [电源连接](docs/wiring.md) · [软件参考](docs/software.md) · [演示计划](docs/demo.md)
