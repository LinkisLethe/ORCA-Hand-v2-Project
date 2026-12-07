"""Non-modal Tk limit-debug window for live STS3215 feedback."""
import argparse
from .utils.timing import monotonic
import tkinter as tk
from tkinter import ttk

from .limit_debug import DebugSampler, LimitDebugSession
from .utils.tk_display import display_scale, enable_high_dpi


class LimitDebugWindow:
    """Mount on a Tk root/Toplevel in the main thread; share an existing STS client."""

    def __init__(self, root, session, client=None):
        self.root, self.session = root, session
        scale = display_scale(root)
        self.px = lambda value: round(value * scale)
        p = self.px
        self.sampler = DebugSampler(client, session) if client is not None else None
        self.popup = None
        self.popup_motor = None
        self._closed = False
        self._after = None
        self.enabled = tk.BooleanVar(root, value=session.enabled)
        self.status = tk.StringVar(root, value='调试已开启 · 等待反馈' if session.enabled else '调试已关闭')
        title = 'ORCA · 限位调试' + ('  [模拟演示 · 非实机]' if session.demo else '')
        root.title(title)
        root.geometry(f'{p(960)}x{p(570)}')
        root.minsize(p(820), p(500))
        style = ttk.Style(root)
        style.theme_use('clam')
        style.configure('Treeview', rowheight=p(32), font=('Microsoft YaHei UI', 10))
        style.configure('Treeview.Heading', font=('Microsoft YaHei UI', 10, 'bold'))
        outer = ttk.Frame(root, padding=p(22))
        outer.pack(fill='both', expand=True)
        header = ttk.Frame(outer)
        header.pack(fill='x')
        ttk.Label(header, text='限位观察与人工标记', font=('Microsoft YaHei UI', 18, 'bold')).pack(side='left')
        self.toggle = ttk.Checkbutton(header, text='开启调试提醒与记录', variable=self.enabled,
                                      command=self._toggle)
        self.toggle.pack(side='right')
        subtitle = ('模拟数据 · 不连接串口 · 标记保存到独立演示文件' if session.demo else
                    '仅观察和记录 · 不发送动作 · 关闭调试不影响独立负载保护')
        ttk.Label(outer, text=subtitle, foreground='#596579').pack(anchor='w', pady=(p(8), p(18)))
        columns = ('id', 'joint', 'position', 'current', 'velocity', 'state')
        self.table = ttk.Treeview(outer, columns=columns, show='headings', height=8, selectmode='browse')
        for column, label, width in zip(columns,
                ('电机 ID', '关节', '位置 / counts', '电流 / mA', '速度 / rad/s', '观察状态'),
                (70, 140, 130, 110, 130, 280)):
            self.table.heading(column, text=label)
            self.table.column(column, width=p(width), anchor='w')
        self.table.tag_configure('warning', foreground='#9a5700')
        self.table.tag_configure('fault', foreground='#b3261e')
        self.table.pack(fill='both', expand=True)
        entry_frame = ttk.Frame(outer)
        entry_frame.pack(fill='x', pady=(p(18), p(12)))
        ttk.Label(entry_frame, text='标记方向').pack(side='left')
        self.direction = ttk.Combobox(entry_frame, values=('向内', '向外', '向左', '向右', '未确定'),
                                      state='readonly', width=9)
        self.direction.set('未确定')
        self.direction.pack(side='left', padx=(p(8), p(16)))
        ttk.Label(entry_frame, text='备注').pack(side='left')
        self.note = ttk.Entry(entry_frame)
        self.note.pack(side='left', fill='x', expand=True, padx=p(8))
        self.mark_button = ttk.Button(entry_frame, text='标记选中电机：已到极限', command=self._mark_selected)
        self.mark_button.pack(side='right')
        ttk.Label(outer, textvariable=self.status, wraplength=p(870)).pack(anchor='w', pady=(p(8), p(6)))
        ttk.Label(outer, text=f'记录文件：{session.records_path}', foreground='#596579', wraplength=p(870)).pack(anchor='w')
        ttk.Label(outer, text='提醒表示接近记录端点或负载升高，不代表已验证的机械极限。',
                  foreground='#596579').pack(anchor='w', pady=(p(6), 0))
        root.protocol('WM_DELETE_WINDOW', self.close)
        if self.sampler:
            self.sampler.start()
        self.refresh()

    def _toggle(self):
        try:
            self.session.set_enabled(self.enabled.get())
        except Exception as exc:
            self.enabled.set(self.session.enabled)
            self.status.set(f'设置未保存：{exc}')
            return
        self._dismiss_popup()
        for item in self.table.get_children():
            self.table.delete(item)
        self.status.set('调试已开启 · 等待新的反馈' if self.session.enabled else
                        '调试已关闭 · 不弹窗、不记录；独立负载保护不受影响')

    def _mark_selected(self):
        selected = self.table.selection()
        if not selected:
            self.status.set('请先在表格中选中要标记的电机')
            return
        self._mark(int(selected[0]), self.direction.get(), self.note.get())

    def _mark(self, motor_id, direction, note):
        try:
            record = self.session.mark_limit(motor_id, direction, note)
            self.status.set(f'已保存：电机 {motor_id} {direction}，'
                            f'电流 {record["sample"]["current_ma"]:.1f} mA，'
                            f'近期峰值 {record["statistics"]["peak_abs_current_ma"]:.1f} mA。'
                            + ('该方向调试参考已更新。' if record['reference_updated'] else
                               f'参考未更新：{record.get("reference_update_error", "未知原因")}'))
            self._dismiss_popup()
        except Exception as exc:
            self.status.set(f'标记未保存：{exc}')

    def _dismiss_popup(self):
        if self.popup is not None:
            self.popup.destroy()
            self.popup = None
            self.popup_motor = None

    def _show_popup(self, event):
        p = self.px
        mid = event['motor_id']
        window = self.popup = tk.Toplevel(self.root)
        self.popup_motor = mid
        window.title('调试提醒 · 接近极限' + (' [模拟]' if self.session.demo else ''))
        window.geometry(f'{p(580)}x{p(390)}')
        window.transient(self.root)
        body = ttk.Frame(window, padding=p(24))
        body.pack(fill='both', expand=True)
        ttk.Label(body, text=f'电机 {mid} · 请观察是否已经到限位',
                  font=('Microsoft YaHei UI', 15, 'bold')).pack(anchor='w')
        ttk.Label(body, text='提醒原因：' + ' / '.join(event['reasons']),
                  foreground='#9a5700', wraplength=p(490)).pack(anchor='w', pady=p(10))
        references = self.session.endpoints.get(mid, {}).get('endpoints', [])
        reference_text = []
        for reference in references:
            current = reference.get('current_at_mark_ma')
            current_text = f'{current:.1f} mA' if current is not None else '电流待标记'
            source = '人工更新' if reference.get('source') == 'operator_mark' else '文本初始参考'
            reference_text.append(f'{reference["direction"]}：{reference["single_turn_angle_deg"]:.2f}° / {current_text}（{source}）')
        ttk.Label(body, text='\n'.join(reference_text), foreground='#596579').pack(anchor='w')
        self.popup_values = tk.StringVar(window)
        ttk.Label(body, textvariable=self.popup_values).pack(anchor='w', pady=p(8))
        ttk.Label(body, text='记录最新反馈及此前几秒数据，并覆盖该方向的调试参考。\n不会修改控制软限位、电流切断阈值或解除保护锁定。').pack(anchor='w')
        direction = ttk.Combobox(body, values=('向内', '向外', '向左', '向右', '未确定'),
                                 state='readonly', width=12)
        direction.set(event['sample']['near_directions'][0] if event['sample']['near_directions'] else '未确定')
        direction.pack(anchor='w', pady=p(10))
        buttons = ttk.Frame(body)
        buttons.pack(fill='x')
        ttk.Button(buttons, text='已到极限，记录当前值',
                   command=lambda: self._mark(mid, direction.get(), self.note.get())).pack(side='left')
        ttk.Button(buttons, text='暂不标记', command=self._dismiss_popup).pack(side='right')
        window.protocol('WM_DELETE_WINDOW', self._dismiss_popup)
        # Non-modal: no wait_window/grab_set; sampling and protection keep running.

    def refresh(self):
        if self._closed:
            return
        now = monotonic()
        self.mark_button.configure(state='normal' if self.session.enabled else 'disabled')
        latest = self.session.latest()
        for mid, sample in latest.items():
            stale = self.session.error or now - sample['monotonic_s'] > self.session.settings['max_sample_age_s']
            reason = ('反馈过期' if stale else sample['fault'] or
                      ('接近记录端点：' + '/'.join(sample['near_directions']) if sample['near_directions'] else
                       '电流负载预警' if sample['load_warning'] else '观察中'))
            values = (mid, self.session.endpoints.get(mid, {}).get('joint_description', '未标注'),
                      f'{sample["position_counts"]:.1f}', f'{sample["current_ma"]:.1f}',
                      f'{sample["velocity_rad_s"]:.3f}', reason)
            tags = ('fault',) if sample['fault'] else ('warning',) if reason != '观察中' else ()
            if self.table.exists(str(mid)):
                self.table.item(str(mid), values=values, tags=tags)
            else:
                self.table.insert('', 'end', iid=str(mid), values=values, tags=tags)
        if self.popup is None and self.session.enabled:
            event = self.session.pop_event()
            if event and now - event['sample']['monotonic_s'] <= self.session.settings['max_sample_age_s']:
                self._show_popup(event)
        if self.popup is not None and self.popup_motor in latest:
            sample = latest[self.popup_motor]
            age = now - sample['monotonic_s']
            self.popup_values.set(f'当前电流：{sample["current_ma"]:.1f} mA    位置：{sample["position_counts"]:.1f} counts\n'
                                  f'采样距今：{age:.2f} 秒' + ('（反馈异常）' if self.session.error else ''))
        if self.session.error:
            self.status.set(f'采样异常：{self.session.error}')
        self._after = self.root.after(100, self.refresh)

    def close(self):
        if self._closed:
            return
        self._closed = True
        if self._after:
            self.root.after_cancel(self._after)
        if self.sampler:
            self.sampler.close()
        self._dismiss_popup()
        self.root.destroy()


def main():
    from .utils.cli import add_hand_arguments, create_hand_from_args, connect_hand
    parser = argparse.ArgumentParser(description='STS3215 限位调试弹窗与人工标记')
    add_hand_arguments(parser, feedback_flag=False, mock_flag=False)
    parser.add_argument('--debug-settings', default='servo_debug.json')
    args = parser.parse_args()
    hand = create_hand_from_args(args, engage_feedback=False, engage_sensors=False)
    try:
        connect_hand(hand, interactive=False)
        client = hand.motor_client
        if client.motor_type != 'sts3215':
            parser.error('此窗口的 counts 坐标针对 STS3215；请选择对应配置')
        session = LimitDebugSession(args.debug_settings, client.motor_ids,
                                    context={'motor_type': client.motor_type,
                                             'config_path': str(hand.config.config_path),
                                             'hand_type': hand.config.type})
        enable_high_dpi()
        root = tk.Tk()
        LimitDebugWindow(root, session, client)
        root.mainloop()
    finally:
        hand.disconnect()


if __name__ == '__main__':
    main()
