"""Anatomical joint selector embedded in the control desk."""
import tkinter as tk
from tkinter import ttk

from .joint_jog import JOINT_GROUPS, JOINT_LABELS, JogWorker, wrist_bounds
from .vision.tracking import load_settings


class JointJogPage(ttk.Frame):
    def __init__(self, parent, settings_path, hand_provider, px, is_visible):
        super().__init__(parent)
        self.settings_path, self.hand_provider, self.is_visible = settings_path, hand_provider, is_visible
        self.worker = None
        self._closed = False
        self._after = None
        self._held = None
        self._release_after = None
        self._bindings = []
        self.selections = {}
        self.buttons = {}
        self.speed = tk.DoubleVar(self, 5)
        self.confirmed = tk.BooleanVar(self, False)
        self.status = tk.StringVar(self, '先连接设备，再选择要调整的关节。')
        self.selection_text = tk.StringVar(self, '尚未选择关节')
        p = px
        self.canvas = tk.Canvas(self, highlightthickness=0, background='#f2f5fa')
        scrollbar = ttk.Scrollbar(self, orient='vertical', command=self.canvas.yview)
        scrollbar.pack(side='right', fill='y')
        self.canvas.pack(side='left', fill='both', expand=True)
        self.canvas.configure(yscrollcommand=scrollbar.set)
        content = ttk.Frame(self.canvas)
        item = self.canvas.create_window((0, 0), window=content, anchor='nw')
        content.bind('<Configure>', lambda e: self.canvas.configure(scrollregion=self.canvas.bbox('all')))
        self.canvas.bind('<Configure>', lambda e: self.canvas.itemconfigure(item, width=e.width))
        cards = ttk.Frame(content)
        cards.pack(fill='x', pady=(0, p(10)))
        for col, (finger, joints) in enumerate(JOINT_GROUPS):
            if finger != '手腕':
                cards.columnconfigure(col, weight=1, uniform='finger')
            card = ttk.LabelFrame(cards, text=finger, padding=p(8))
            if finger == '手腕':
                card.grid(row=1, column=0, columnspan=5, sticky='nsew', padx=p(3), pady=(p(10), 0))
            else:
                card.grid(row=0, column=col, sticky='nsew', padx=p(3))
            for joint, name in joints:
                variable = tk.BooleanVar(self, False)
                self.selections[joint] = variable
                button = tk.Checkbutton(card, text=name, variable=variable, indicatoron=False,
                                        selectcolor='#c9ddff', relief='flat', bg='white',
                                        font=('Microsoft YaHei UI', 10), padx=p(4), pady=p(12),
                                        command=self.selection_changed)
                button.pack(fill='x', pady=p(3))
                self.buttons[joint] = button
        self.wrist_status = tk.StringVar(self, '手腕：1 号电机 · 总行程最多 180° · 端点未测量，暂不可使能')
        ttk.Label(content, textvariable=self.wrist_status, wraplength=p(620)).pack(anchor='w', pady=p(6))
        ttk.Label(content, textvariable=self.selection_text, wraplength=p(620)).pack(anchor='w', pady=p(6))
        choices = ttk.Frame(content)
        choices.pack(fill='x')
        self.all_button = ttk.Button(choices, text='全选可用关节', command=lambda: self.select_all(True))
        self.all_button.pack(side='left')
        self.none_button = ttk.Button(choices, text='清空选择', command=lambda: self.select_all(False))
        self.none_button.pack(side='left', padx=p(8))
        ttk.Label(content, text='短按左右键单步约 1°，长按连续调整；松开停止连续调整。\n'
                  '正负方向遵循手部配置中的关节坐标；侧摆关节也可单独选择。',
                  wraplength=p(620)).pack(anchor='w', pady=p(12))
        speed_row = ttk.Frame(content)
        speed_row.pack(fill='x')
        ttk.Label(speed_row, text='连续调整速度（°/s）').pack(side='left')
        self.speed_input = ttk.Spinbox(speed_row, from_=1, to=15, increment=1, width=5, textvariable=self.speed)
        self.speed_input.pack(side='left', padx=p(10))
        self.confirm_check = ttk.Checkbutton(content, text='已核对关节映射、实机标定及保护配置，允许使能所选关节',
                         variable=self.confirmed, command=self.confirmation_changed)
        self.confirm_check.pack(anchor='w', pady=p(12))
        actions = ttk.Frame(content)
        actions.pack(fill='x')
        self.arm_button = ttk.Button(actions, text='启用所选关节', command=self.arm, style='Launch.TButton')
        self.arm_button.pack(side='left')
        self.minus = ttk.Button(actions, text='←  负向', style='Launch.TButton')
        self.minus.pack(side='left', padx=p(6))
        self.plus = ttk.Button(actions, text='正向  →', style='Launch.TButton')
        self.plus.pack(side='left')
        ttk.Button(actions, text='停止 / 撤销扭矩', command=self.stop, style='Launch.TButton').pack(side='right')
        for button, sign in ((self.minus, -1), (self.plus, 1)):
            button.bind('<ButtonPress-1>', lambda event, s=sign: self.press(s))
            button.bind('<ButtonRelease-1>', lambda event: self.release())
            button.bind('<Leave>', lambda event: self.release())
        ttk.Label(content, textvariable=self.status, foreground='#235ce7', wraplength=p(620)).pack(anchor='w', pady=p(14))
        self.targets_text = tk.StringVar(self, '')
        ttk.Label(content, textvariable=self.targets_text, wraplength=p(620)).pack(anchor='w')
        self.top = self.winfo_toplevel()
        for sequence, callback in (('<KeyPress-Left>', lambda e: self.key_press(e, -1)),
                                   ('<KeyPress-Right>', lambda e: self.key_press(e, 1)),
                                   ('<KeyRelease-Left>', lambda e: self.key_release(e, -1)),
                                   ('<KeyRelease-Right>', lambda e: self.key_release(e, 1)),
                                   ('<Escape>', self.escape), ('<FocusOut>', self.focus_out),
                                   ('<MouseWheel>', self.scroll)):
            self._bindings.append((sequence, self.top.bind(sequence, callback, add='+')))
        self.refresh()

    def selected(self):
        return [joint for joint, variable in self.selections.items() if variable.get()]

    def scroll(self, event):
        if self.is_visible() and str(event.widget).startswith(str(self) + '.'):
            if event.widget.winfo_class() not in ('Spinbox', 'TSpinbox'):
                self.canvas.yview_scroll(-int(event.delta / 120), 'units')
                return 'break'

    def selection_changed(self):
        names = [JOINT_LABELS[j] for j in self.selected()]
        self.selection_text.set('已选择：' + '、'.join(names) if names else '尚未选择关节')

    def select_all(self, enabled):
        if self.worker and self.worker.engaged:
            return
        state, _, hand = self.hand_provider()
        available = set(hand.config.joint_to_motor_map) if state == 'connected' else set()
        for joint, variable in self.selections.items():
            variable.set(enabled and joint in available)
        self.selection_changed()

    def confirmation_changed(self):
        if not self.confirmed.get():
            self.stop()

    def arm(self):
        try:
            if self.worker and self.worker.engaged:
                raise ValueError('请先停止当前控制')
            if not self.confirmed.get():
                raise ValueError('请先核对配置并勾选允许使能')
            state, _, hand = self.hand_provider()
            if state != 'connected' or hand is None:
                raise ValueError('请先在“启动与连接”页连接机械手')
            if not self.selected():
                raise ValueError('请至少选择一个关节')
            self.worker = JogWorker(hand, load_settings(self.settings_path), self.selected())
            self.top.focus_set()
        except Exception as exc:
            self.status.set(str(exc))

    def press(self, sign):
        if self.worker:
            try:
                self.worker.press(sign, float(self.speed.get()))
                self.top.focus_set()
            except (ValueError, tk.TclError) as exc:
                self.status.set(str(exc))
        return 'break'

    def release(self):
        self._held = None
        if self._release_after:
            self.after_cancel(self._release_after)
            self._release_after = None
        if self.worker:
            self.worker.release()
        return 'break'

    def key_press(self, event, sign):
        if not self.is_visible() or event.widget.winfo_class() in ('Entry', 'TEntry', 'Spinbox', 'TSpinbox', 'Text'):
            return
        if self._release_after:
            self.after_cancel(self._release_after)
            self._release_after = None
        if self._held is None:
            self._held = sign
            self.press(sign)
        return 'break'

    def key_release(self, event, sign):
        if self._held == sign:
            # Merge synthetic release/press pairs generated by key auto-repeat.
            self._release_after = self.after_idle(self.release)
            return 'break'

    def escape(self, event=None):
        if self.is_visible():
            self.stop()
            return 'break'

    def focus_out(self, event=None):
        if not self._closed:
            self.after_idle(self._check_focus)

    def _check_focus(self):
        if self._closed:
            return
        focus = self.top.focus_get()
        if focus is None or focus.winfo_toplevel() != self.top:
            self.stop()

    def stop(self):
        self.release()
        self.confirmed.set(False)
        if self.worker:
            self.worker.stop()

    def release_hand(self):
        self.stop()
        if self.worker:
            self.worker.close()
            self.worker = None
        self.status.set('已停止 · 所选关节扭矩已撤销')

    def refresh(self):
        if self._closed:
            return
        state, _, hand = self.hand_provider()
        available = set(hand.config.joint_to_motor_map) if state == 'connected' else set()
        busy = self.worker is not None and self.worker.engaged
        active = False
        if self.worker:
            if self.is_visible():
                self.worker.heartbeat()
            message, active, targets = self.worker.snapshot()
            self.status.set(message)
            self.targets_text.set('目标角度：' + '；'.join(f'{JOINT_LABELS[j]} {v:.1f}°' for j, v in targets.items()))
        if state == 'connected':
            try:
                # Read on connection/config changes, not every rendering tick.
                signature = (id(hand), self.settings_path.stat().st_mtime_ns)
                if getattr(self, '_wrist_signature', None) != signature:
                    self._wrist_signature = signature
                    try:
                        low, high = wrist_bounds(load_settings(self.settings_path), hand.config.joint_to_motor_map)
                        self.wrist_status.set(f'手腕：1 号电机 · 已确认范围 {low:g}° ～ {high:g}°；使能仍需完整标定与保护')
                    except Exception as exc:
                        self.wrist_status.set(f'手腕：{exc}')
            except OSError:
                self.wrist_status.set('手腕：保护配置文件不可读取，禁止使能')
        for joint, button in self.buttons.items():
            button.configure(state='disabled' if busy or joint not in available else 'normal')
        for button in (self.all_button, self.none_button):
            button.configure(state='disabled' if busy else 'normal')
        self.arm_button.configure(state='normal' if state == 'connected' and not busy else 'disabled')
        for button in (self.minus, self.plus):
            button.configure(state='normal' if active else 'disabled')
        self._after = self.after(50, self.refresh)

    def close(self):
        self._closed = True
        if self._after:
            self.after_cancel(self._after)
        for sequence, binding in self._bindings:
            self.top.unbind(sequence, binding)
        self.release_hand()
