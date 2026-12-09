"""Read-only calibration checks and a compact following trace."""
from tkinter import ttk

from ..joint_jog import JOINT_LABELS
from ..legacy_control import LegacyLimits
from ..utils.ui_language import tr
from .axis_calibration import FLEXION_JOINTS, SPREAD_JOINTS, build_axis_mappings
from .demonstration import load_store
from .thumb_root import ROOT_JOINTS


class CalibrationCheck(ttk.Frame):
    def __init__(self, parent, px):
        super().__init__(parent, padding=px(10))
        self.note = ttk.Label(self, text='连接机械手后读取标定记录。', wraplength=px(680))
        self.note.pack(anchor='w', pady=(0, px(8)))
        self.table = ttk.Treeview(self, columns=('motor', 'joint', 'limits', 'reference', 'following'),
                                  show='headings', height=10)
        for key, label, width in (('motor', '舵机', 52), ('joint', '关节', 165), ('limits', '行程与方向', 115),
                                  ('reference', '视觉参考', 175), ('following', '实时跟随', 85)):
            self.table.heading(key, text=label)
            self.table.column(key, width=px(width), minwidth=px(44), stretch=key in ('joint', 'reference'))
        scroll = ttk.Scrollbar(self, orient='vertical', command=self.table.yview)
        self.table.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        self.table.pack(side='left', fill='both', expand=True)

    def clear(self):
        self.table.delete(*self.table.get_children())
        self.note.configure(text='连接机械手后读取标定记录。')

    def show_error(self, hand, settings_path, message):
        self.table.delete(*self.table.get_children())
        self.note.configure(text='跟随映射未就绪 · ' + message)
        try:
            limits = LegacyLimits(hand, settings_path)
        except (ValueError, OSError):
            return
        for joint, motor in sorted(hand.config.joint_to_motor_map.items(), key=lambda item: item[1]):
            self.table.insert('', 'end', values=(
                motor, tr(JOINT_LABELS.get(joint, joint)), '已确认' if limits.ready(motor) else '待确认',
                '请检查映射提示', '跳过'))

    def show_records(self, hand, settings, settings_path, result):
        limits, mappings, skipped = result
        axis_maps, axis_issues = build_axis_mappings(hand, settings, settings_path, limits)
        demo = load_store(settings_path)['enabled']
        self.table.delete(*self.table.get_children())
        groups = hand.config.joint_to_motor_map
        for joint, motor in sorted(groups.items(), key=lambda item: item[1]):
            following = joint in mappings
            if joint == 'wrist':
                reference = '手动控制'
            elif joint in axis_maps and (joint in SPREAD_JOINTS or settings.get('finger_pose_follow')):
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
            values = (motor, tr(JOINT_LABELS.get(joint, joint)),
                      '已确认' if limits.ready(motor) else '待确认', reference,
                      '参与' if following else '跳过')
            self.table.insert('', 'end', values=values)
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
            self.trace.configure(text=f'视觉重定向角 {self._format(value, "°", 1)} · 等待所选关节进入跟随')
            self.timing.configure(text='')
            return
        raw, accepted = row.get('visual_deg'), row.get('accepted_deg')
        filtered = self._format(row.get('filtered_deg'), '°', 1)
        units = '电机轴相对角' if row.get('filtered_motor_axis') else '控制角'
        self.trace.configure(text=(
            f'视觉 {self._format(raw, "°", 1)} → 接受 {self._format(accepted, "°", 1)} → '
            f'过滤后{units} {filtered} → 目标 {row["target_counts"]} · 实测 {row["position_counts"]} 计数'))
        reasons = []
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
