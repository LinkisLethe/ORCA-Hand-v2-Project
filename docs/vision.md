# 右手：官方 orca_teleop 双环境桥接

```text
摄像头 → orca_teleop Conda 环境：官方 MediaPipe 识别 + 官方 URDF 重定向
                              ↓ 私有进程管道：带采集时间的关节角度
robot_project 环境 → 校验、平滑、限速、软限位、电流保护 → STS3215 右手
```

主环境保留本项目 `orca_core 0.4.3` 和 STS3215 驱动。独立 `orca_teleop` 环境使用
上游 `orca_core 0.14.0`、`orca_teleop 0.1.0`、PyTorch 和 MediaPipe。
子进程以 `-I` 隔离模式运行，只调用识别与重定向组件，不导入本地同名包，不创建硬件 sink 或连接舵机。
本项目负责全部实机动作与保护。界面、模型和桥接仅支持右手，左手数据会被拒绝。

## 使用方法

1. 双击 `start_orca.pyw`，打开“视觉跟随”，选择摄像头编号，点击 **启动识别**。
   页面不会自动打开摄像头，也不会自动启用电机。
2. 首次加载需要数秒。保持右手可见，官方重定向器先采集 30 个有效帧校准手型尺度；
   此过程不输出动作，也不等同于电机标定。
3. 查看相机画面和 16 个手指目标角度，包含侧摆和拇指根部；不控制手腕。
4. 完成下述实机标定后，勾选允许使能，再点击 **启用实机跟随**。
5. 停止识别、取消勾选、停止跟随、离开页面、断开或退出应用均会停止跟随。

当前选择上游官方 **RMSprop URDF 重定向器**，不是旧版的十关节几何夹角估计。
上游默认 `adaptive_analytical` 所需的 `pin>=3.8` 在本机 Windows / Python 3.10 的 pip
安装源中没有可用安装包，因此未启用该后端。没有安装与此摄像头链路无关的仿真器、头显和手套组件。

适配器最多检测两只手，只接受唯一匹配、达到置信度要求的右手，并使用上游识别器的三维关键点提取。
双手入镜不会因为先检测到左手就覆盖右手目标；两只右手无法区分时暂停输出。

## 实机条件与保护

当前 `vision_teleop.json` 的 `hardware.confirmed` 仍为 `false`，没有虚构实机标定值。
启用前必须连接正确的 STS3215 右手配置，完成位置标定，并核对全部 16 个关节的方向、零位与范围。
上游使用配套的官方 v2 右手配置与 URDF，它们是运动学模型，不代替实际机械手的标定。

`upstream_teleop.json` 的 `joint_adjustments` 可按关节覆盖 `gain`、`offset_deg`、`min_deg`、`max_deg`。
默认为同名关节度数直接映射，例如修正格式：

```json
{"joint_adjustments": {"index_mcp": {"gain": 1.0, "offset_deg": 0.0}}}
```

在 `vision_teleop.json` 的 `hardware` 中填写每台电机带余量、不跨零的 `position_limits_counts`、
实测 `load_protection`、`torque_limit_raw` 和 `position_speed_counts_s`，核对后才设 `confirmed: true`。
点击重载配置重新启动识别。文字端点和人工标记仅作参考，不会自动作为已验证的控制限位。
具体参数见 [STS3215 说明](sts3215.md)。

控制以当前实测角度为起点，随后低通平滑、20 Hz 下发，默认逐关节限速 30°/s。
角度范围取映射范围与当前机械手有效 ROM 的交集；底层仍执行编码器软限位和电流故障锁定。

通信只使用应用创建的私有管道，不监听网络控制端口。接收端校验会话、递增序号、右手标识、
`deg` 单位、完整的 16 关节集合、有限数值、置信度和原始采集时间。
不会把旧帧重新标为新帧，推理和传输延迟计入默认 0.35 秒超时；不会重放积压动作。
此计时协议只适用于同机进程，不能直接用于跨机网络。
手部丢失、子进程退出、通信失败、帧超时、界面心跳超过 0.35 秒或驱动保护触发时
停止跟随并撤销受控扭矩，恢复后须手动启用。即使识别进程仍在产出图像，界面失去响应也会停止跟随。

关闭窗口会清理识别进程与摄像头。Windows Job Object 保证结束主进程后不残留识别进程。
强杀进程不执行 Python 清理，不能保证向舵机发出撤销扭矩指令，操作实机请优先正常停止或关闭。

## 环境复现与诊断

本机 `orca_environment.local.json` 已配置 `conda_prefix` 和 `teleop_conda_prefix`，界面自动选择解释器。
源码提交固定在 `upstream_teleop.json`，第三方依赖锁定在 `requirements-upstream.txt`。
新电脑配置主项目环境后，从已初始化 Conda 的终端执行：

```powershell
python scripts/setup_upstream_teleop.py --prefix C:\anaconda\envs\orca_teleop
```

脚本下载固定官方源码并验证 Git blob 哈希，创建独立 Conda 环境，安装锁定依赖与源码包，
检查依赖和模型加载。不创建 venv，不替换主驱动。源码与右手 URDF 缓存在 `.cache/upstream`。

不打开摄像头或连接电机的检查：

```powershell
conda run -n orca_teleop python -I -X utf8 scripts/upstream_teleop_worker.py --settings upstream_teleop.json --check
conda run -n robot_project python -X utf8 -m pytest tests/test_upstream_bridge.py tests/test_vision.py -n0
```

日志位于 `.cache/upstream_teleop.log`，每次启动覆盖。可选的 `tests/test_upstream_integration.py`
使用 Google 公开测试图片验证真实识别、官方重定向与跨环境接收；缺少环境或图片时跳过。
已验证 40 帧输入在完成 30 帧尺度校准后产生 10 帧新鲜的 16 关节输出。实际摄像头与机械手动作仍待现场验证。

运行时不保存或上传相机画面，显示图像通过本机私有管道传输；第三方库可能产生运行遥测，
不保证整个进程完全无网络访问。原几何映射可明确设置 `tracker_backend: "local"` 使用，
默认值为 `"upstream"`，上游失败时不会自动降级。

固定的官方来源：[orca_teleop](https://github.com/orcahand/orca_teleop/tree/0a6b459b1f387cc2eafe1025930cc04daee47d40)、
[orca_core](https://github.com/orcahand/orca_core/tree/4d7cd9a3820a5b566023d92d99c67e6305c0c3a4)、
[右手 URDF](https://github.com/orcahand/orcahand_description/blob/78580a550c30cf03e3d984380227eeeca4d06b26/v2/models/urdf/orcahand_right.urdf)。
