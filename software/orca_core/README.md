# ORCA Core / Right-hand STS3215 control desk

桌面启动入口默认显示中文。选中的关节保持深色，按住鼠标或键盘方向键时，
对应方向按钮进一步变深；松开恢复，限位提示保持红色。拇指按钮依次为末端屈伸、
中节屈伸、根部开合、根部屈伸。设置环境变量 `ORCA_LANGUAGE=en` 可切回英文。
界面翻译保留内部方向标识，不改写已有姿态名称或标定数据。

`configs/sts3215-right/` 已同步这只机械手在 2026-12-08 保存的限位、方向、
端点记录和四个姿态（Custom center、scissors、paper、rock）。启动姿态保持未选择。
根目录 `servo_limits.json` 保留原始端点参考；重新标记的端点以
`commissioning_limits.json` 为准。使用另一只手时需要重新核对实物与标定。

The active desktop targets one right hand: finger motors 2-17 and wrist motor 1.
All control pages share one serial connection. Connecting checks saved limits and
moves confirmed joints to a saved pose only when one is selected for connection.

程序运行期间每 0.5 秒在后台检查串口插拔。拔线后停止旧控制并关闭连接，重新插入后自动重新扫描机械手；默认 `port: auto` 支持 COM 口号变化。连接失败属于通信问题时每秒重试，不再限于启动时的 5 次。手动点击“断开”后保持断开，下一次拔插再自动连接；配置错误和运动故障不会被普通重试忽略。重连仍执行原有连接检查和已选择的连接姿态，手势跟随需重新开启。

## 摄像头手势识别与学习

“04 手势跟随”的摄像头预览会在检测到的人手周围画框，并在框上方显示手势名称。

程序启动后在后台加载并预热识别模型，不打开摄像头。手势跟随和石头剪刀布共用常驻模型；切换页面或停止相机只释放摄像头，再进入时直接复用模型。相机打开失败会在 5 秒内重试，首帧另留 5 秒准备时间；相机失败后也保留模型，点击重试即可。退出程序或重新加载设置时才关闭模型后端。
内置 Rock（握拳）、Paper（张手）、Scissors（剪刀）、Point（食指指向）、
Thumb Up（拇指朝上）和 OK。本地与上游视觉模式均支持；匹配模糊时显示 Unknown，
连续稳定的结果才显示名称。跟随页的识别标签仅用于画面标注，不会自动执行已存的舵机姿态。

打开“手势学习”页，选择名称或输入新名称，保持右手姿势稳定，点击“学习此手势（3 秒）”。
采集成功后自动保存；可对同一名称重复采集不同视角，也可删除单个样本。
采集需要足够的连续有效画面，手部丢失、低置信度或姿势变化过大会取消本次采集。
样本保存在视觉配置旁的 `vision_gestures.json`，只含骨骼特征，不保存照片。
无需连接机械手；已有的 scissors、paper、rock 舵机位置不是视觉训练样本，
如需个性化识别，请在相机前分别做出对应动作并采集。

内置判定使用手指弯曲、伸展和指尖距离；自定义识别比较归一化骨骼特征，
同时检查最佳匹配与其他名称的差距。遮挡、极端视角及非常相近的手型可能仍显示 Unknown。

## 石头剪刀布小游戏

左侧“04 石头剪刀布”可与灵巧手对战。先连接机械手，在“02 关节与姿态”保存
Rock、Paper、Scissors 三个完整的手指姿态，确认限位及方向仍与保存时一致。
游戏页会检查三个姿态是否可用；打开页面只开启相机，点击“开始一局”才授权本局出招。

每局开始时灵巧手先随机选择自己的招式，3 秒倒计时剩 1 秒时提前执行保存的姿态。
机器出招不依赖玩家的识别结果，随机对局仍可能平局。开局前、倒计时中及结算后，
画面框和“当前识别”持续显示最新手势；本局锁定的手势另行显示，避免混淆。
倒计时结束后，将右手保持为石头、剪刀或布；相机在接下来的 5 秒内识别稳定手势。
同时等待机械手完成动作：先到位的关节保留扭矩，整手最多再用 5 秒低速修正，
连续稳定 0.2 秒后才算动作完成。识别结果和动作都完成后结算比分。
可随时点击“重新开局”：先停止旧动作，再开始新倒计时；保留已结算比分，旧局不重复计分。
缺少手部画面时会等待重新入镜。到位偏差导致的失败在确认释放扭矩后保留连接，允许重开。
相机识别复用“手势学习”中的视觉样本。未识别到有效手势、动作未完成或取消时不计分。

按 Esc、点击停止、离开游戏页或窗口失去焦点都会取消本局；运动复用现有的限位、
速度、停止及界面心跳检查。游戏不改变已保存的姿态，也不会开启连续视觉跟随。

## Start

### First install (Windows / Anaconda Prompt)

Install Git and Miniconda or Anaconda, then run the following from Anaconda Prompt:

```bat
git clone --branch test https://github.com/LinkisLethe/ORCA-Hand-v2-Project.git
cd ORCA-Hand-v2-Project\software\orca_core
conda env create -f environment.yml
conda activate robot_project
python scripts/configure_environment.py
python -m pip check
python scripts/check_checkout.py
python -m orca_core.launcher --help
start_orca.bat
```

Run these commands from this directory (the one containing `environment.yml`).
The current development version is on `test`; a plain clone selects the repository's
default branch, which may contain an older version. Download ZIP users should also
select `test` before downloading, then enter `software/orca_core`.
The registration step records this computer's Python path, allowing subsequent
double-click launches without activating Conda. It preserves the separate vision
environment setting. For an existing environment, use
`conda env update -n robot_project -f environment.yml` instead of creating it again.
The help command does not connect hardware; launching the desktop automatically
attempts a serial connection. Install the USB serial adapter's driver if Windows
does not show its COM port.

This installs the desktop, manual control, calibration and saved poses. Before
using either hand tracking or Rock paper scissors, install the separate vision
runtime and its models once, from the same directory:

```bat
conda activate robot_project
python scripts/setup_upstream_teleop.py --prefix .conda-teleop
conda run -p .conda-teleop python -I -X utf8 scripts/upstream_teleop_worker.py --settings upstream_teleop.json --check
```

These commands need network access to download the pinned sources, packages and
gesture model; they do not open the camera or connect motors. Subsequent launches
reuse the installed environment and models. A clone or ZIP alone is not an offline
ready-to-run installation. See [the vision guide](docs/vision.md#installation-and-diagnostics)
for additional diagnostics and optional collision geometry installation.
The shipped calibration and saved poses describe this particular assembled hand;
another hand needs its own endpoint and direction calibration before movement.
Camera preview can run without hardware. This checkout uses saved per-hand angle
mappings for legacy visual following; `vision_collision.json` currently has
`enabled: false`. Enabling the optional collision gate additionally requires the
geometry and physical measurements described in that guide.

### 实物 3D
在控制台的 Python 环境中安装显示依赖并下载官方右手模型：

```powershell
python -m pip install -e ".[live-view]"
python scripts/setup_live_view.py
```

连接 STS3215 右手后，在「设备连接」点「打开实物 3D」。浏览器显示从舵机反馈换算的姿态，控制台继续用原串口。已匹配当前标定的角度样本可用于插值。只有屈伸端点时，界面标出按端点和模型角度范围得出的估算。方向未确认的关节保持模型零位，并在页面中列出。关闭视图或断开机械手即结束读取。

### 摄像头虚拟手
在「04 手势跟随」点「打开虚拟手 3D」，浏览器会用同一个摄像头识别结果驱动官方右手模型。工具栏下方会显示本机网址，点击可重新打开浏览器。这项预览只用模型角度，机械手可以保持断开。停止摄像头或离开手势跟随页时结束预览。

### 虚拟关节调试
在「设备连接」点「打开虚拟关节调试」，在浏览器里按手指或手腕拖动滑块。标为「本机标定」的滑块显示模拟舵机读数和换算的角度。标为「官方范围」的滑块直接设置模型角度。可以在机械手和摄像头均关闭时使用。

Run `start_orca.bat` for the console launcher or `start_orca.pyw` for the windowed
launcher. Both use the registered Conda environment (`robot_project` by default).
Close the window or use console Ctrl+C to stop and exit.

Alternatively, activate `robot_project` and run `python -X utf8 -m orca_core.launcher`.
On another computer, use `conda env create -f environment.yml`.
Environment paths are saved in the ignored `orca_environment.local.json`.

Leave the Connection configuration blank to use
`configs/sts3215-right/config.yaml`: STS3215, automatic port, 1,000,000 baud.
Do not open two programs on the same serial port.
The desk automatically attempts a connection once at startup, using the configured
automatic port discovery. Connection failure exposes **Retry connection**; manual
disconnect stays disconnected until **Connect device** is clicked. When a saved
connection pose is selected, its motors move together using the shared action speed and
the existing legacy controller. Each motor stops independently at its target;
initialization finishes for all motors before movement starts.
Within 35 counts of the target, speeds above 60 drop to 60 counts/s for the final approach.
Motors already within 3 counts of the
target stay still. Out-of-range feedback allows retreat toward the nearest end
of the confirmed arc; outward commands stop at the boundary. The existing
20-count margins remain active. Unconfirmed limits/directions are reported and
skipped. Recovery never changes calibration files.
Controls become available after recovery ends. Esc, Stop recovery, changing pages,
disconnecting, or closing stop recovery; an unresponsive UI also cancels it.
Open Joint control for manual movement;
the optional Limit observation button opens read-only feedback separately.

## Default and special poses

The shared `LegacyLimits` layer clamps valid encoder targets to the confirmed
travel with its 20-count margin, including arcs crossing encoder zero. Pose
editing, saved-pose playback, demonstration mappings and visual following use
these boundaries. Manual steps and holds stop at the boundary and allow inward
retreat after an overrun. Future desktop control paths should reuse
`clamp_position` for targets and `position_offset` / `distance_to_limit` for
feedback instead of adding separate out-of-range rejection rules.
Demonstration records preserve `observed_position` separately from the bounded
`position` target; reading and saving never move the motors. Invalid encoder
data, unconfirmed calibration and collision checks remain separate checks.

Open **05 Pose settings** or **Default & special poses** on Connection.

1. Select a saved pose, or click **New pose** and edit **Pose name**.
   **Read current positions** fills the draft from
   live feedback without moving motors.
2. Select a motor row. Set **Target (counts)** (0-4095), then **Apply motor**.
   Clear **Include motor** to leave that motor
   untouched when executing this pose. The table includes all 17 configured motors.
   You can also use the on-screen arrows or keyboard Left/Right to move the selected
   motor: tap for an 11-count step, hold for continuous motion at the shared action speed,
   and release to stop. Recorded limits remain active; the blocked arrow turns red.
   After movement stops, its measured position fills Target in the unsaved draft.
   Select a table row to use keyboard arrows; while typing in an entry they edit
   text. Enter in a motor field or Apply motor returns focus to the motor controls.
3. **Save pose** stores the named targets; saving sends no motion.
4. **Use on connection** makes that pose the next connection's default.
   **Move to saved pose** executes a saved pose now.
5. **Delete pose**, beside Stop / Release torque, removes the selected saved pose.
   Deleting the connection default clears automatic movement; other poses remain.
   The former built-in Automatic midpoint item has been removed.

Each included motor needs confirmed limits and direction. Targets must lie along
its marked travel, including cross-zero travel, with the 20-count clearance.
Feedback up to 3 counts beyond that clearance is replaced by the existing boundary
when filling targets, saving, and executing. Larger overruns are rejected. Raw
feedback remains visible separately from the bounded target. A missing
startup reference clears automatic movement and does not block saving other poses.
Speeds slow near targets and limits. Motors start together and stop independently.
Stop / Release torque, Esc, leaving the page, or disconnecting cancels movement.
Changed endpoint/direction calibration requires reviewing and re-saving named poses.
Pose files are saved as `motor_poses.json` beside the selected hand's
`calibration.yaml`; they do not replace endpoint records or change the legacy motor
controller. Without a startup selection, connecting sends no pose movement.

## 动作速度
在控制台左下角填写「动作速度（计数／秒）」，点「应用」保存到本机。共享默认值由 `motion_speed.json` 提供，当前为 350；本机修改写入不上传的 `motion_speed.local.json`。长按、姿态回放、猜拳和实时跟随在每次启动时读取同一个值，包含手势跟随中的拇指。旧版保存的倍率按 180 的基准换算。短按点动、限位标定和接近行程边界时的减速照常执行。较高速度接近姿态或跟随目标时会更早减速。
实时跟随按标定后的电机计数平滑目标，替代固定的 45°/秒目标限速。目标距离足够时，平滑后的目标推进速度为设置值的 70%～100%（350 对应 245～350 计数/秒）；剩余距离不足时直接到达目标，不越过目标。拇指联动路径按行程最长的轴计算整体推进速度。此规则约束目标推进，实际电机仍遵循停止死区、目标附近减速、行程限位和防碰撞保护。修改速度后需要停止并重新开启跟随。
默认跟随目标更新上限为 50 Hz，平滑时间为 40 ms。摄像头后台持续取图，推理只消费最新画面；跟随页显示画面处理、画面年龄和控制循环耗时。目标拉远后会恢复动作速度，限位和防碰撞减速仍优先执行。实际响应速度取决于摄像头、模型和串口通信耗时。
拇指末端使用已标定的伸直位置：当前 `thumb_tip_open_deg` 为 10°，骨架弯曲角不超过 10° 时目标回到该伸直位置；更大角度连续映射到原内弯端。末端视觉死区为 1°，进入伸直区时立即更新目标，避免残余识别角度使末端一直微弯。骨架丢失时仍暂停该轴。

## Control and calibration

1. **Move directly.** Connect, open Joint control, select joints and use the arrows.
   A single selection shows its recorded directions; multiple selections use a
   table. Motors 2-17 reuse their existing endpoints and inward margins. Missing
   wrist or joint-angle calibration does not block finger motor steps.
2. **Edit limits.** Open Limit calibration, select a motor number, position it with
   the arrows, then enter the joint name and direction and click Mark current limit.
   A valid endpoint pair updates only that motor's soft limits. Partial marks and
   mark history are retained. Position reading and inward margins are automatic.
   Wrist exploratory intervals cannot exceed half a turn.
3. **Tracking mapping.** Visual following maps model angles to confirmed motor
   endpoints through the unchanged legacy controller. Only ready joints move;
   unknown spread directions require an explicit `vision_legacy_mapping.json` entry.
4. **Visual following.** Start tracking, inspect Motor / Mapping, then enable
   following. Limits are checked automatically. MediaPipe and official orca_teleop
   run in a separate Conda environment; the wrist remains manual.

Manual movement uses the original controller's voltage, feedback, direction and
endpoint checks. Visual following calls the same controller, adding camera-loss
and UI-liveness stops. The newer current/stall profile gates are not used by this
desktop path. See the detailed operation documents for its limits.

See [joint control](docs/joint_control.md), [STS3215 operation](docs/sts3215.md)
and [hand tracking](docs/vision.md).

## Data ownership

- `servo_records.txt` and `servo_limits.json`: original endpoint records.
- `vision_teleop.json`: production soft limits and protection settings.
- `vision_legacy_mapping.json`: optional model angle ranges and endpoint directions
  for the desktop legacy follower; `{}` uses confirmed flexion labels.
- `commissioning_limits.json`, beside the selected hand's `calibration.yaml`:
  verified maximum endpoints, margins and raw feedback samples.
- `calibration.yaml`: per-joint motor/angle mapping, with partial progress saved.
- `manual_directions.json`: confirmed motion directions and circular endpoint travel.
- `motor_poses.json`: named targets, stored speeds and optional connection pose.
- `vision_collision.json` and `vision_angle_samples.json`: collision settings and
  measured encoder/angle samples (the latter is created when samples are recorded).
- `commissioning_samples.jsonl` and `commissioning_errors.jsonl`: pose history
  and failure diagnostics beside the calibration file.
- Limit observation and debug marks remain diagnostic references; they do not
  silently rewrite production motion limits.

Keep these configuration files in Git, including newly created files under
`configs/sts3215-right/`. A file showing `??` in `git status` is not ignored, but
must still be added and committed before others can obtain it. Before publishing,
run `python scripts/check_checkout.py --git`: it validates all 16 visual mappings,
the three game poses and the shared speed, then rejects missing, untracked/ignored
runtime files and uncommitted changes. Without `--git`, the same configuration
check also works in a downloaded ZIP. It does not verify remote upload, installed
Python dependencies, downloaded model readiness or physical motion.
Local environment
paths, downloaded models, logs and generated observation history are ignored.
Do not delete `.cache/upstream` or `.cache/collision_reference` as routine cleanup:
they supply the installed vision runtime and geometry; rebuild them with the vision
setup scripts if missing. The nested, obsolete package dependency/lock manifests
have been removed; install from the root `pyproject.toml` only.
The model/download inventory is recorded as comments in `environment.yml`.
Large model weights and CAD meshes are excluded from Git. Unused SCS-225 CAD and
illustrations have been removed from the current source tree; existing historical
Git commits retain them. Local cleanup preserves a copy in `.cache/archive/`.

## Repository boundaries

The desktop uses `launcher.py`, `commissioning.py` / `commissioning_ui.py`,
`manual_control.py` / `joint_jog_ui.py`, `vision/` and the STS3215 driver. Raw calibration
is independent of joint-angle control. Manual and desktop visual movement reuse
`legacy_motion.py`; vision adds its own target adapter and liveness checks.

Old SCS225 per-finger scripts, pose tools, ROS/RViz experiments and their dual-bus
configuration are in [legacy/scs225](legacy/scs225/README.md), outside the installed
package. SCS225 is not registered in the current motor factory. The old README is
retained there as history. Generic upstream APIs and supported/mock drivers remain
for compatibility and testing. `.cache/upstream` supplies the separate vision
runtime and is not a duplicate desktop controller.

## Validation

Run backend tests with `python -X utf8 -m pytest tests/test_commissioning.py tests/test_sts3215_client.py -n0`.
Run UI checks separately with `python -X utf8 -m pytest tests/test_launcher.py tests/test_startup_checks.py -n0`.

Tests cover simulated motion, faults, cleanup, limits-first transitions and file
persistence. Real hardware movement requires supervised verification. Forced
process termination cannot guarantee torque release.
