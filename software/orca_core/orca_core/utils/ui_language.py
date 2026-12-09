"""Display-only Chinese translations; control values and saved records stay intact."""
import os
import re
import tkinter as tk
from tkinter import ttk


CATALOG = {
    'Action speed (counts/s)': '动作速度（计数／秒）', 'Apply speed': '应用',
    'Action speed saved for the next movement': '速度保存好了，下次机械手做动作时就会用这个速度。',
    'Action speed must be an integer in 30..32767 counts/s': '速度必须是 30 到 32767 计数／秒之间的整数。',
    'Choose an arrow direction': '请先选一个你要移动的方向。',
    'Invalid local motion speed settings.': '本机动作速度设置格式无效。',
    'Cannot read action speed': '无法读取动作速度', 'Cannot save action speed': '无法保存动作速度',
    'ORCA Core / Control Desk': 'ORCA 机械手控制台',
    '01   Connection': '01   设备连接', '02   Joint control': '02   关节控制',
    '03   Hand tracking': '03   手势跟随', 'CORE  /  RIGHT HAND': '控制台 / 右手',
    '04   Rock Paper Scissors': '04   石头剪刀布',
    'Automatic connection': '自动连接', 'Waiting to retry': '等待重试',
    'Applies to the next motion': '下次启动动作时生效',
    'Rock Paper Scissors': '石头剪刀布',
    'Show your hand to the camera and challenge the robot with saved poses.': '在摄像头前比划手势，和机械手玩石头剪刀布。',
    'RIGHT HAND / 17 AXES': '右手 / 17 个电机',
    'Your hand. In control.': '机械手控制台',
    'Connect your right hand to monitor feedback and prepare for controlled motion.': '连接机械手，查看各个关节的状态并手动控制它。',
    'Connection moves to the default pose. Configure it in Pose settings. Esc stops movement.': '若已设置连接姿态，连接后会执行该姿态。在“姿态设置”中修改，Esc 停止运动。',
    'Saved limits are checked automatically during motion. No monitoring switch is required.': '运动时会自动检查已保存的限位，无需另外开启监测。',
    'Leave blank for the STS3215 right hand, or choose your own config.yaml.': '默认使用 STS3215 右手配置。如果有自定义的 config.yaml 也可以在这里选择。',
    'Select joints and use the arrows. Movement directions come from your endpoint records.': '选择关节后使用方向键；方向以已保存的端点记录为准。',
    'Select a motor, move with the arrows, then label and save its current limit.': '选好电机，用方向键小步移动到要记录的端点，填写关节和方向，再保存。',
    'Choose your connection pose. Save named target positions for individual motors.': '保存各电机的目标位置，并选择连接后执行的姿态。',
    'Track your right hand. Follow with marked joints using the existing motor controller and limits.': '识别你的右手动作，让标定好的机械手跟着动。',
    'Recorded motor endpoints supply bounded manual calibration. Joint-angle mapping is separate.': '已记录的电机端点用于手动限位，关节角度映射需要单独标定。',
    'Connect a device to begin.': '请先连接机械手。',
    'Select a joint to see its movement directions': '选择一个关节以查看运动方向',
    'Tap for a small step (11 counts). Hold to move; release to stop. Esc releases torque.': '短按点动约 11 个编码器计数；长按连续运动，松开停止；Esc 释放扭矩。',
    'Legacy control / Tap to step. Hold to move. Release to stop.': '短按点动，长按连续运动，松开停止。',
    'Select a motor. Then use the arrows to move it.': '选好电机后，用箭头一点点微调位置。',
    'Select a motor. Tap an arrow to step; hold to move; release to stop.': '选择电机；短按箭头点动，长按连续运动，松开停止。',
    '1 Select motor    2 Move with arrows    3 Label and mark both ends    4 Joint control unlocks': '1 选择电机    2 方向键点动    3 标记两端与方向    4 解锁关节控制',
    'Edit a motor, then Save pose. Use on connection sets the default; saving alone does not move motors.': '编辑电机后保存姿态。“连接时使用”设置默认姿态；仅保存不会驱动电机。',
    'Edit targets or read current positions, then save.': '编辑目标或读取当前位置，然后保存。',
    'Position and current appear automatically.': '位置和电流会自动显示。',
    'Ready. Click an arrow once for one small step; mark when the endpoint is reached.': '准备好了。短按箭头一点点转，到位后点击保存。',
    'Ready. Use the arrows, then mark the endpoint.': '已就绪。使用箭头点动后标记端点。',
    'Saved. Both limits are ready for Joint control.': '两端极限都保存好了，现在你可以正常控制这个关节了。',
    'Saved. Move in the other direction and mark the other limit.': '这头保存好了。请往反方向转，去把另一头也存下来。',
    'Disconnected / Saved records only. Connect device to move or mark.': '机械手还没连上，现在只能看历史记录；连上后才能控制和保存。',
    'Stopped / Selected joint torque released': '已停止 / 所选关节扭矩已释放',
    'Stopped / Torque released.': '已停止 / 扭矩已释放',
    'Connect the device first': '请先连接设备',
    'Connect the hand and select a motor first': '请先连接机械手并选择电机',
    'Connect the device and select a motor before moving.': '请先连接机械手并选好电机，然后再操作。',
    'Connect the hand and select a motor.': '请连接机械手并选择电机。',
    'Connect a device to load recorded limits': '连接机械手后加载限位记录',
    'Select a motor below': '请在下方选择电机',
    'No joints selected': '尚未选择关节',
    'RIGHT HAND / SELECT JOINTS': '右手 / 选择关节',
    'Hold speed (counts/s)': '长按速度（计数/秒）',
    'Stop / Release torque': '停止 / 释放扭矩',
    'Stop recovery / Release torque': '停止姿态恢复 / 释放扭矩',
    'Default & special poses': '默认与自定义姿态',
    'Advanced settings': '高级设置', 'Hide advanced settings': '收起高级设置',
    'Device connection': '设备连接', 'Hand configuration': '机械手配置',
    'Browse...': '浏览…', 'Connect device': '连接设备', 'Retry connection': '重新连接',
    'Disconnect': '断开连接', 'Setup details': '配置详情', 'Back to connection': '返回设备连接',
    'Joint control': '关节控制', 'Limit calibration': '限位标定',
    'Limit references': '限位记录', 'Limit observation': '限位观察',
    'Open live 3D view': '打开实物 3D', 'Close live 3D view': '关闭实物 3D',
    'Live 3D view': '实物 3D', 'Loading live 3D view...': '正在加载实物 3D…',
    'Install the live-view dependencies and model first.': '请先安装实物 3D 依赖并下载模型。',
    'Open joint sliders': '打开虚拟关节调试', 'Close joint sliders': '关闭虚拟关节调试',
    'Loading joint sliders...': '正在加载虚拟关节调试…', 'Open in browser': '在浏览器打开',
    'Joint sliders open in browser': '虚拟关节调试已在浏览器打开',
    'Hand tracking': '手势跟随', 'Pose settings': '姿态设置',
    'DEVICE': '设备', 'LIMIT STATUS': '限位状态', 'REFERENCES': '记录',
    'Copy status': '复制状态', 'Clear': '取消全选', 'Select all': '全选',
    'New pose': '新建姿态', 'Read current positions': '读取当前位置',
    'Pose name': '姿态名称', 'Include motor': '包含此电机', 'Included': '已包含',
    'Target (counts)': '目标（编码器计数）', 'Apply motor': '应用电机目标',
    'Save pose': '保存姿态', 'Use on connection': '连接时使用',
    'Move to saved pose': '执行所选姿态', 'Delete pose': '删除姿态',
    'Move calibrated motors only': '仅运行已标定舵机',
    'Skipped motors': '已跳过舵机', 'limits/direction unconfirmed': '限位或方向未确认',
    'pose target needs confirmation': '此姿态下的目标位置待确认',
    'Pose targets still pending': '此姿态仍有舵机待确认',
    'Mapping unavailable': '映射未就绪',
    'Connect the hand to check its motor limits.': '请先连接机械手，再来查看限位状态。',
    'Pose sequences': '动作序列（用逗号分隔姿态名称）',
    'Cycles': '循环次数', 'Hold seconds': '每步停留（秒）', 'Play sequence': '播放序列',
    'calibration changed; review and save this pose again': '标定已更新，请摆好机械手后重新保存这个姿态',
    'Torque release unconfirmed for motors': '以下舵机的扭矩释放未确认',
    'Stop failed': '停止失败',
    'Stopping the current action...': '正在停止当前动作…',
    'Target outside the calibrated range': '目标超出当前标定的可用范围',
    'Save pose reads the current motor positions. Use on connection selects a saved pose.': '保存姿态会读取当前舵机位置。「连接时使用」可选择已保存的姿态。',
    'Position the hand, then click Save pose.': '摆好机械手后，点击「保存姿态」。',
    'No measured targets were saved': '这次没有保存实测目标',
    'No motors moved': '没有舵机移动',
    'No automatic movement': '不自动执行姿态', 'On connection': '连接时',
    'Pose saved / No movement sent': '姿态已保存 / 未执行运动',
    'Pose deleted / No movement sent': '姿态已删除 / 未执行运动',
    'Default saved. It will be used on the next connection; no movement sent now.': '默认姿态已保存，下次连接时使用；当前未执行运动。',
    'Reading positions / No movement': '正在读取位置 / 不执行运动',
    'Starting saved pose / Stop or Esc to cancel': '正在执行姿态 / 点击停止或按 Esc 取消',
    'Mark current limit': '标记当前端点', 'Mark ← limit': '标记 ← 方向端点',
    'Mark → limit': '标记 → 方向端点', 'Joint name': '关节名称',
    'Movement direction': '运动方向', '← Limit': '← 方向端点', 'Limit →': '→ 方向端点',
    'Check endpoint labels': '请检查端点名称', 'Same direction labels': '两端方向名称相同',
    'Missing left mark': '缺少左侧端点', 'Missing right mark': '缺少右侧端点',
    'Endpoints too close': '两端距离过近', 'Wrist travel exceeds 180 degrees': '手腕行程超过 180°',
    'Use an arrow to select the direction to mark.': '请先点动箭头，选择要标记的方向。',
    'Enter the joint name and its movement direction, then mark the limit.': '填好关节名字和运动方向，然后再保存边界。',
    'Hold speed must be in 30..300 counts/s': '标定时，长按速度只能设在 30 到 300 计数／秒之间。',
    'Speed must be in 30..300 counts/s': '速度应为 30～300 计数/秒',
    'Hold speed must be in 30..32767 counts/s': '长按速度应为 30～32767 计数/秒',
    'Speed must be in 30..32767 counts/s': '速度应为 30～32767 计数/秒',
    'Mark both endpoints and directions': '请先标定两端的极限位置，并确认好运动方向。',
    'Locked / Mark limits first': '已锁定 / 请先标定限位',
    'Selected joints are locked. Mark both endpoints and directions in Limit calibration first.': '所选关节已锁定，请先在限位标定页标记两端并确认方向。',
    'Locked: mark both endpoints in Limit calibration': '已锁定：请在限位标定页标记两端',
    'Not measured / Locked': '未测量 / 已锁定', 'Mark both limits and directions first': '请先标记两端限位和方向',
    'Ready / Choose a configuration to connect': '已就绪 / 请选择配置并连接',
    'Pending calibration': '等待标定', 'Loading references...': '正在加载记录…',
    'Configuration': '配置', 'Automatic port': '自动识别串口',
    'STS3215 right hand': 'STS3215 右手', 'LIMITS / Saved records only': '限位 / 已保存的记录',
    'LIMITS / Checked during motion': '限位 / 运动时自动检查',
    'Loading configuration and detecting motors...': '正在加载配置并检测舵机…',
    'Checking positions before enabling controls...': '正在检查位置…',
    'Disconnected': '未连接', 'Connecting...': '正在连接…', 'Connected': '已连接',
    'Disconnecting...': '正在断开…', 'Connection error': '连接失败', 'Closed': '已关闭',
    'Checking / Recovering...': '正在检查 / 恢复姿态…', 'No device connected': '未连接设备',
    'Connection released': '连接已释放', 'Releasing connection...': '正在释放连接…',
    'Load failed': '加载失败', 'Cannot load limits': '无法加载限位',
    'Refresh records': '刷新记录', 'Refresh': '刷新',
    'Motor': '电机', 'motors': '个电机', 'Joint': '关节', 'Motion': '运动状态',
    'Direction': '方向', 'Servo shaft angle': '舵机轴角度', 'Marked current': '标记时电流',
    'Source': '来源', 'Control limits (counts)': '控制限位（计数）',
    'Manual mark': '手动标记', 'Original record': '原始记录', 'Not configured': '未配置',
    'Record': '记录', 'Not marked': '未标记', 'Marked': '已标记', 'Recorded': '已记录',
    'Verified': '已核验', 'Unlabelled': '未命名', 'Ready': '就绪', 'Stopped': '已停止',
    'Moving': '正在运动', 'Commanded': '指令方向', 'Limit reached': '已到限位',
    'Selected': '所选关节', 'Position': '位置', 'Current': '电流', 'Target': '目标',
    'Move': '点动', 'Count +': '计数增加', 'Count -': '计数减小', 'counts': '计数',
    'Inward': '向内', 'Outward': '向外', 'Left': '向左', 'Right': '向右',
    'Clockwise': '顺时针', 'Counterclockwise': '逆时针',
    'Wrist rotation / Locked': '手腕旋转 / 已锁定', 'Wrist rotation': '手腕旋转',
    'Tip flexion': '末端屈伸', 'Base flexion': '根部屈伸', 'Side spread': '侧向开合',
    'Mid flexion': '中节屈伸', 'Root flexion': '根部屈伸', 'Root spread': '根部开合',
    'Little': '小指', 'Ring': '无名指', 'Middle': '中指', 'Index': '食指',
    'Thumb': '拇指', 'Wrist': '手腕', 'WRIST': '手腕',
    '180° MAX': '最大 180°', 'Maximum 180 degrees': '最大 180°', 'Max 180 degrees': '最大 180°',
    'Locked until endpoints are measured': '测量两端限位后解锁',
    'selected': '个已选', 'more': '个其他关节', 'Yes': '是',
    'motors ready': '个电机就绪', 'motors configured': '个已配置电机',
    'with saved limits': '个已保存限位', 'Save pose to keep it': '保存姿态以保留修改',
    'Reading the selected motor...': '正在读取所选电机…',
    'Preparing the selected motor...': '正在准备所选电机…',
    'Moving one small step...': '正在小幅点动…', 'Step sent': '已发送点动',
    'Limit mark saved': '端点已保存', 'Live position unavailable / Device disconnected': '设备已断开，无法读取实时位置',
}

CATALOG.update({
    'CAMERA': '摄像头', 'CAMERA VIEW': '摄像头画面', 'RIGHT HAND': '右手',
    'Right hand': '右手', 'Retry camera': '重新打开摄像头', 'Stop camera': '停止摄像头',
    'Opening camera...': '正在打开摄像头…', 'Enable following': '开启跟随',
    'Reload settings': '重新加载设置', 'Motor / Mapping': '电机 / 映射',
    'View only / No motor commands': '当前只预览画面，跟随不会驱动机械手。',
    'Settings reloaded / View only': '已重新加载设置 / 仅预览',
    'Connect the hand to load marked endpoints.': '连接机械手以加载已标记的端点。',
    'Enable only the ready joints below, using their marked directions and limits.': '仅启用下方已就绪的关节，使用其已标记方向和限位。',
    'Camera opens automatically on this page': '进入此页后自动打开摄像头',
    'Connect the hand on the Connection page first': '请先在设备连接页连接机械手',
    'Stale frame / No new following commands': '画面已过期 / 暂停发送跟随指令',
    'Camera is still closing; try again shortly': '摄像头正在关闭，请稍后重试',
    'Local geometry / 10 flexion joints': '本地模型 / 10 个屈伸关节',
    'URDF retargeting / 16 finger joints / Wrist excluded': 'URDF 动作映射 / 16 个手指关节 / 不含手腕',
    'Review the hardware settings and check the arming confirmation': '请核对硬件设置，并勾选跟随确认',
    'ORCA / Limit observation': 'ORCA / 限位观察', 'Motor ID': '电机编号',
    'Position / counts': '位置 / 计数', 'Current / mA': '电流 / mA',
    'Speed / rad/s': '速度 / rad/s', 'Enable alerts and marking': '启用提示与标记',
    'Mark measured limit': '保存观察读数', 'Confirm limit and record': '保存观察读数',
    'STS3215 limit alerts and manual marking': 'STS3215 限位提示与手动标记',
    'Debug enabled / Waiting for fresh feedback': '提示已开启 / 等待实时反馈',
    'Debug enabled / Waiting for feedback': '提示已开启 / 等待反馈',
    'Debug off / Alerts and marking disabled; load protection unchanged': '提示已关闭 / 提示与标记停用，负载保护设置保持不变',
    'Debug off': '提示已关闭', 'Select a motor in the table first': '请先在表格中选择电机',
    'Stale feedback': '反馈已过期', 'Current not marked': '未记录电流',
    'Debug alert / Approaching a limit': '限位提示 / 接近已记录端点',
    'Alerts indicate proximity to recorded endpoints or rising load, not a verified mechanical stop.': '这条提示表示接近已记录的边界，或电机负载上升。请查看实物确认是否到达止挡。',
    'Observe feedback and capture limits. Independent load protection remains active.': '在这里看实时数据。保存读数只是留个参考，不会改变实际限位。',
    'Save the latest feedback and recent samples to update this reference.\nSoft limits, current cutoffs and fault latches remain unchanged.': '保存当前位置和近期反馈作为观察参考。\n控制用的限位、电流阈值和故障锁定仍按原设置执行。',
    'Current load warning': '当前负载警告', 'Near reference': '接近参考端点',
    'Record file': '记录文件', 'Reason': '原因', 'Unknown reason': '未知原因',
    'Sampling error': '采样错误', 'Settings not saved': '设置未保存',
    'Reload version': '读取新版本',
    'Save the pose draft before reloading.': '请先保存正在改的姿态，然后再刷新读取。',
    'Shutdown could not be confirmed. The control desk will close.': '没法确认机械手是否已停稳，控制台即将关闭。',
    'Servo {motor_id}': '{motor_id} 号舵机', 'Alarm code {status}': '报警码 {status}',
    'Input voltage error': '输入电压异常', 'Angle sensor error': '角度传感器异常',
    'Overheating': '过热', 'Overcurrent': '过流', 'Overload': '过载',
    'Unknown alarm bits {bits}': '未知报警位 {bits}',
    'Mark not saved': '标记未保存', 'Sample age': '样本时间间隔',
    'Saved endpoint readiness': '已保存端点的就绪状态',
    'Limits are checked automatically during movement. No checkbox enables or bypasses them. The marking page allows supervised movement to record missing endpoints. Visual following uses only ready mapped finger joints; wrist remains manual.': '运动时会自动检查限位。在「标定」页可以看着实物点动并记录端点。视觉跟随只控制已就绪且有映射的手指，手腕仍由你手动控制。',
    'Recorded limits loaded / Joint control uses each motor independently; current position is checked before movement.': '限位记录已加载 / 各电机独立控制，运动前检查当前位置。',
})

_PATTERN = re.compile(r'(?<![A-Za-z])(?:' + '|'.join(re.escape(key) for key in sorted(CATALOG, key=len, reverse=True)) + r')(?![A-Za-z])')


def tr(value):
    """Translate rendered text only; non-text values pass through unchanged."""
    if not os.environ.get('ORCA_LANGUAGE', '').lower().startswith('zh'):
        return value
    if isinstance(value, (list, tuple)):
        return type(value)(tr(item) for item in value)
    if not isinstance(value, str):
        return value
    return _PATTERN.sub(lambda match: CATALOG[match.group()], value)


def display_var(source):
    """Mirror a label variable without translating its underlying control value."""
    if not os.environ.get('ORCA_LANGUAGE', '').lower().startswith('zh'):
        return source
    root = source._root
    mirrors = getattr(root, '_orca_display_variables', None)
    if mirrors is None:
        mirrors = root._orca_display_variables = {}
    key = str(source)
    if key not in mirrors:
        target = tk.StringVar(root, tr(source.get()))
        token = source.trace_add('write', lambda *_: target.set(tr(source.get())))
        mirrors[key] = (source, target, token)
    return mirrors[key][1]


class DisplayCombobox(ttk.Combobox):
    """Show translated choices while callbacks continue to use canonical values."""

    def __init__(self, master=None, **kwargs):
        self._source = kwargs.get('textvariable')
        self._translated = os.environ.get('ORCA_LANGUAGE', '').lower().startswith('zh') and self._source is not None
        self._syncing = False
        self._choices = {}
        if self._translated:
            self._display = tk.StringVar(master, tr(self._source.get()))
            kwargs['textvariable'] = self._display
            if 'values' in kwargs:
                kwargs['values'] = self._display_choices(kwargs['values'])
        super().__init__(master, **kwargs)
        if self._translated:
            self._source_trace = self._source.trace_add('write', self._from_source)
            self._display_trace = self._display.trace_add('write', self._from_display)
            self.bind('<Destroy>', self._cleanup_language, add='+')

    def _display_choices(self, values):
        self._choices = {tr(value): value for value in values}
        return [tr(value) for value in values]

    def configure(self, cnf=None, **kwargs):
        if self._translated:
            if isinstance(cnf, dict) and 'values' in cnf:
                cnf = dict(cnf, values=self._display_choices(cnf['values']))
            if 'values' in kwargs:
                kwargs['values'] = self._display_choices(kwargs['values'])
        return super().configure(cnf, **kwargs)

    config = configure

    def _from_source(self, *_):
        if not self._syncing:
            self._syncing = True
            try:
                self._display.set(tr(self._source.get()))
            finally:
                self._syncing = False

    def _from_display(self, *_):
        if not self._syncing:
            self._syncing = True
            try:
                value = self._display.get()
                self._source.set(self._choices.get(value, value))
            finally:
                self._syncing = False

    def _cleanup_language(self, event):
        if event.widget is self:
            self._source.trace_remove('write', self._source_trace)
            self._display.trace_remove('write', self._display_trace)
