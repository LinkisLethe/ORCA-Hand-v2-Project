"""Calibration review and a compact following trace."""
from tkinter import ttk

from ..joint_jog import JOINT_LABELS
from ..legacy_control import LegacyLimits
from ..motor_poses import pose_calibration_issue, read_poses
from ..utils.ui_language import tr
from .axis_calibration import FLEXION_JOINTS, SPREAD_JOINTS, build_axis_mappings
from .demonstration import load_store
from .pose_references import FOLLOW_REFERENCE, reference_pair
from .thumb_root import ROOT_JOINTS
from .tracking import thumb_tip_angle


class CalibrationCheck(ttk.Frame):
    def __init__(self, parent, px, record_callback=None):
        super().__init__(parent, padding=px(10))
        self.record_callback = record_callback
        self.targets = {}
        self.options = []
        self.reading = False
        self.can_read = False
        self.note = ttk.Label(self, text='连接机械手后读取标定记录。', wraplength=px(680))
        self.note.pack(anchor='w', pady=(0, px(8)))
        actions = ttk.Frame(self)
        actions.pack(side='bottom', fill='x', pady=(px(6), 0))
        self.target_box = ttk.Combobox(actions, state='disabled', width=28)
        self.target_box.pack(side='left', fill='x', expand=True, padx=(0, px(8)))
        self.record_button = ttk.Button(actions, text='读取并保存', command=self.record, state='disabled')
        self.record_button.pack(side='right')
        self.feedback = ttk.Label(self, text='', wraplength=px(660))
        self.feedback.pack(side='bottom', anchor='w')
        rows = ttk.Frame(self)
        rows.pack(fill='both', expand=True)
        self.table = ttk.Treeview(rows, columns=('motor', 'joint', 'limits', 'reference', 'following'),
                                  show='headings', height=10, selectmode='browse')
        for key, label, width in (('motor', '舵机', 52), ('joint', '关节', 165), ('limits', '行程与方向', 115),
                                  ('reference', '视觉参考', 175), ('following', '实时跟随', 85)):
            self.table.heading(key, text=label)
            self.table.column(key, width=px(width), minwidth=px(44), stretch=key in ('joint', 'reference'))
        self.table.bind('<<TreeviewSelect>>', self.update_options)
        scroll = ttk.Scrollbar(rows, orient='vertical', command=self.table.yview)
        self.table.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        self.table.pack(side='left', fill='both', expand=True)

    def clear(self):
        self.table.delete(*self.table.get_children())
        self.targets.clear()
        self.update_options()
        self.note.configure(text='连接机械手后读取标定记录。')

    def update_options(self, event=None):
        selected = self.table.selection()
        motor = int(selected[0]) if selected else None
        options = self.targets.get(motor, [])
        old = self.target_box.current()
        prior = self.options[old][1] if 0 <= old < len(self.options) else None
        self.options = options
        choices = tuple(label for label, _ in options)
        if tuple(self.target_box['values']) != choices:
            self.target_box.configure(values=choices)
            if choices:
                self.target_box.current(next((i for i, (_, key) in enumerate(options) if key == prior), 0))
            else:
                self.target_box.set('')
        ready = bool(options) and self.can_read and not self.reading and self.record_callback is not None
        self.target_box.configure(state='readonly' if ready else 'disabled')
        self.record_button.configure(state='normal' if ready else 'disabled')

    def tick(self, state, message, allowed):
        finished = self.reading and state not in ('recovering', 'disconnecting')
        if finished:
            self.reading = False
            self.feedback.configure(text=tr(message))
        can_read = state == 'connected' and allowed
        if can_read != self.can_read or finished:
            self.can_read = can_read
            self.update_options()

    def record(self):
        selected, choice = self.table.selection(), self.target_box.current()
        if not self.can_read or self.reading or not selected or not 0 <= choice < len(self.options):
            return
        try:
            self.record_callback(int(selected[0]), self.options[choice][1])
            self.reading = True
            self.feedback.configure(text='正在读取位置…')
            self.update_options()
        except (RuntimeError, ValueError) as exc:
            self.feedback.configure(text=str(exc))

    def update_targets(self, hand, settings, settings_path, limits):
        follow = []
        use_flex = settings.get('finger_pose_follow') == FOLLOW_REFERENCE
        use_thumb = settings.get('thumb_root_hold') == FOLLOW_REFERENCE
        if use_flex or use_thumb:
            try:
                follow = reference_pair(hand, FOLLOW_REFERENCE)
            except (ValueError, OSError):
                pass
        named = read_poses(hand)['poses']
        targets, pending = {}, {}
        for joint, mid in hand.config.joint_to_motor_map.items():
            choices, issues = [], []
            if not limits.ready(mid):
                continue
            if (use_flex and joint in FLEXION_JOINTS) or (use_thumb and joint in ROOT_JOINTS):
                for role, label, pose in zip(('open', 'closed'), ('跟随张开', '跟随闭合'), follow):
                    row = pose['motors'].get(str(mid))
                    stale = row is None or pose_calibration_issue(hand, limits, mid, row)
                    choices.append((label + (' · 待确认' if stale else ''), ('reference', role)))
                    if stale:
                        issues.append(label)
            for pose_id, pose in named.items():
                row = pose['motors'].get(str(mid))
                if row is not None:
                    label = '动作 · ' + pose['name']
                    stale = pose_calibration_issue(hand, limits, mid, row)
                    choices.append((label + (' · 待确认' if stale else ''), ('pose', pose_id)))
                    if stale:
                        issues.append(pose['name'])
            targets[mid] = choices
            pending[mid] = issues
        self.targets = targets
        return pending

    def set_row(self, motor, values):
        iid = str(motor)
        if not self.table.exists(iid):
            self.table.insert('', 'end', iid=iid, values=values)
        elif tuple(map(str, self.table.item(iid, 'values'))) != tuple(map(str, values)):
            self.table.item(iid, values=values)

    def show_pending(self, pending):
        if not self.table.selection():
            first = next((str(mid) for mid, issues in pending.items() if issues), None)
            if first:
                self.table.selection_set(first)
                self.table.see(first)
        self.update_options()

    def show_error(self, hand, settings, settings_path, message):
        self.note.configure(text='跟随映射未就绪 · ' + message)
        try:
            limits = LegacyLimits(hand, settings_path)
            pending = self.update_targets(hand, settings, settings_path, limits)
        except (ValueError, OSError):
            return
        for joint, motor in sorted(hand.config.joint_to_motor_map.items(), key=lambda item: item[1]):
            self.set_row(motor, (
                motor, tr(JOINT_LABELS.get(joint, joint)), '已确认' if limits.ready(motor) else '待确认',
                '、'.join(pending.get(motor, ())) or '请检查映射提示', '等待'))
        self.show_pending(pending)

    def show_records(self, hand, settings, settings_path, result):
        limits, mappings, skipped = result
        axis_maps, axis_issues = build_axis_mappings(hand, settings, settings_path, limits)
        demo = load_store(settings_path)['enabled']
        pending = self.update_targets(hand, settings, settings_path, limits)
        groups = hand.config.joint_to_motor_map
        for joint, motor in sorted(groups.items(), key=lambda item: item[1]):
            following = joint in mappings
            if joint == 'wrist':
                reference = '手动控制'
            elif joint in axis_maps and (joint in (*SPREAD_JOINTS, 'thumb_abd') or settings.get('finger_pose_follow')):
                reference = '分轴标定已配对'
            elif joint in axis_issues:
                reference = ('原参考 · ' if following else '') + axis_issues[joint]
            elif joint in SPREAD_JOINTS and not following:
                reference = '待做展指／并指标定'
            elif joint in FLEXION_JOINTS and following and settings.get('finger_pose_follow'):
                reference = '张手／握拳参考'
            elif joint in ROOT_JOINTS and following and settings.get('thumb_root_hold'):
                reference = '拇指避让参考'
            elif following:
                reference = '示范映射' if demo else '限位比例'
            else:
                reference = skipped.get(joint, '暂无视觉映射')
            if pending.get(motor):
                reference += f' · {len(pending[motor])} 项待确认'
            values = (motor, tr(JOINT_LABELS.get(joint, joint)),
                      '已确认' if limits.ready(motor) else '待确认', reference,
                      '参与' if following else '跳过')
            self.set_row(motor, values)
        self.show_pending(pending)
        ready = sum(limits.ready(mid) for mid in groups.values())
        self.note.configure(text=f'行程和方向 {ready}/{len(groups)} 轴已确认 · {len(mappings)} 轴可跟随')


class JointDiagnostics(ttk.Frame):
    def __init__(self, parent, px):
        super().__init__(parent, padding=px(6))
        labels = {tr(label): joint for joint, label in JOINT_LABELS.items()}
        self.joints = labels
        self.selector = ttk.Combobox(self, values=tuple(labels), state='readonly', width=22)
        self.selector.set(tr(JOINT_LABELS['thumb_dip']))
        self.selector.pack(anchor='w')
        self.trace = ttk.Label(self, wraplength=px(680))
        self.trace.pack(anchor='w', pady=(px(4), 0))
        self.timing = ttk.Label(self, style='Muted.TLabel', wraplength=px(680))
        self.timing.pack(anchor='w')

    @staticmethod
    def _format(value, unit, digits=0):
        return '—' if value is None else f'{value:.{digits}f}{unit}'

    def show(self, frame, feedback):
        joint = self.joints.get(self.selector.get())
        row = feedback.get(joint)
        if row is None:
            value = frame.targets.get(joint) if frame is not None and frame.targets else None
            angles = f'视觉重定向角 {self._format(value, "°", 1)}'
            if joint == 'thumb_dip' and frame is not None:
                local = thumb_tip_angle(frame.world_landmarks)
                angles = f'骨架弯曲角 {self._format(local, "°", 1)} · {angles}'
            self.trace.configure(text=f'{angles} · 等待所选关节进入跟随')
            self.timing.configure(text='')
            return
        raw, accepted = row.get('visual_deg'), row.get('accepted_deg')
        filtered = self._format(row.get('filtered_deg'), '°', 1)
        units = '电机轴相对角' if row.get('filtered_motor_axis') else '控制角'
        retarget = row.get('retarget_deg')
        source = f'视觉 {self._format(raw, "°", 1)}' if retarget is None else (
            f'骨架 {self._format(raw, "°", 1)} · 重定向 {self._format(retarget, "°", 1)}'
        )
        self.trace.configure(text=(
            f'{source} · 采用 {self._format(accepted, "°", 1)} → '
            f'过滤后{units} {filtered} → 目标 {row["target_counts"]} · 实测 {row["position_counts"]} 计数'))
        reasons = []
        if row.get('missing_tip'):
            reasons.append('拇指末端骨架点无效，已暂停该轴')
        if raw is not None and accepted is not None and raw != accepted:
            reasons.append('未达到 5° 更新阈值')
        if row.get('held_for_thumb'):
            reasons.append('等待拇指避让')
        if row.get('limit_direction'):
            reasons.append('到达限位')
        if row.get('reversal_wait'):
            reasons.append('等待换向停稳')
        if row.get('collision_paused'):
            reasons.append('防碰撞暂停')
        if row.get('target_wait_ms') is not None:
            reasons.append('当前目标已等待 ' + self._format(row['target_wait_ms'], ' ms'))
        if row.get('reached_ms') is not None:
            reasons.append('上次稳定目标到位 ' + self._format(row['reached_ms'], ' ms'))
        self.timing.configure(text=' · '.join(reasons))
