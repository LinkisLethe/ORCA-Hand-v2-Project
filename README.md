# ORCA Hand 课程项目

## 机械手控制程序

STS3215 桌面控制、限位标定、保存姿态及视觉跟随代码已整合到
[`software/orca_core`](software/orca_core)，随本仓库一起下载，不再需要单独初始化这个目录的子模块。
Windows 启动入口是 `software/orca_core/start_orca.bat`；环境安装见
[控制程序说明](software/orca_core/README.md)和[软件接入](docs/software.md)。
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
