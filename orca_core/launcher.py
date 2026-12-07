"""Desktop home for hardware connections and read-only STS bring-up."""
import argparse
import json
import logging
from pathlib import Path
import threading
import tkinter as tk
from tkinter import filedialog, ttk

from .limit_debug import LimitDebugSession
from .limit_debug_ui import LimitDebugWindow
from .utils.tk_display import display_scale, enable_high_dpi


class ConnectionController:
    """Own one connection; worker threads never call Tk or enable motion."""

    def __init__(self, factory=None):
        if factory is None:
            from .hand_factory import load_hand
            factory = load_hand
        self.factory = factory
        self.hand = None
        self.state = 'disconnected'
        self.message = '尚未连接设备'
        self._lock = threading.Lock()
        self._disconnect_thread = None

    def snapshot(self):
        with self._lock:
            return self.state, self.message, self.hand

    def connect(self, config_path):
        with self._lock:
            if self.state not in ('disconnected', 'error'):
                return False
            self.state, self.message = 'connecting', '正在打开配置并探测电机…'
        threading.Thread(target=self._connect, args=(config_path,), daemon=True).start()
        return True

    def _connect(self, config_path):
        hand = None
        try:
            hand = self.factory(config_path=config_path or None,
                                engage_feedback=False, engage_sensors=False)
            if hand.config.type != 'right':
                raise ValueError('当前控制台仅用于右手机械手，请选择右手配置。')
            success, message = hand.connect(interactive=False)
            if not success:
                raise RuntimeError(message)
            if hand.motor_client.motor_type != 'sts3215':
                raise ValueError('当前调试窗口使用 STS3215 坐标，请选择 STS3215 手部配置。')
            with self._lock:
                if self.state != 'closed':
                    self.hand = hand
                    self.state, self.message = 'connected', f'已连接 · {len(hand.motor_client.motor_ids)} 个电机'
                    hand = None
        except Exception as exc:
            with self._lock:
                if self.state != 'closed':
                    self.state, self.message = 'error', str(exc)
        finally:
            if hand is not None:
                try:
                    hand.disconnect()
                except Exception:
                    pass

    def disconnect(self):
        with self._lock:
            if self.state != 'connected':
                return False
            hand, self.hand = self.hand, None
            self.state, self.message = 'disconnecting', '正在释放连接…'
            self._disconnect_thread = threading.Thread(target=self._disconnect, args=(hand,),
                                                       daemon=True, name='orca-disconnect')
            self._disconnect_thread.start()
        return True

    def _disconnect(self, hand):
        try:
            result = hand.disconnect()
            if isinstance(result, tuple) and not result[0]:
                raise RuntimeError(result[1])
            state, message = 'disconnected', '连接已释放'
        except Exception as exc:
            state, message = 'error', f'断开时发生错误：{exc}'
        with self._lock:
            if self.state != 'closed':
                self.state, self.message = state, message

    def close(self):
        with self._lock:
            self.state = 'closed'
            hand, self.hand = self.hand, None
            disconnect_thread = self._disconnect_thread
        try:
            if hand is not None:
                hand.disconnect()
        finally:
            # A disconnect already owns the hand outside self.hand. Wait for
            # its torque-disable/serial cleanup before the GUI process exits.
            if disconnect_thread is not None and disconnect_thread is not threading.current_thread():
                disconnect_thread.join()


def reference_session(settings_path):
    settings_path = Path(settings_path).resolve()
    settings = json.loads(settings_path.read_text(encoding='utf-8'))
    raw = json.loads((settings_path.parent / settings['limits_file']).read_text(encoding='utf-8'))
    return LimitDebugSession(settings_path, [m['id'] for m in raw['motors']])


class LauncherWindow:
    BG = '#f2f5fa'
    INK = '#14243b'
    MUTED = '#64748b'
    BLUE = '#235ce7'

    def __init__(self, root, settings_path, controller=None):
        self.root = root
        self.settings_path = Path(settings_path).resolve()
        self.controller = controller or ConnectionController()
        self.panel = None
        self.vision_page = None
        self.joint_page = None
        self._closed = False
        self._pending_debug = False
        self._after = None
        self.session = None
        self.scale = display_scale(root)
        p = self.px
        self.pages = {}
        self.nav_buttons = {}
        self.active_page = None
        self.config_path = tk.StringVar(root)
        self.debug_enabled = tk.BooleanVar(root, value=False)
        self.status = tk.StringVar(root, value='准备就绪 · 选择配置后连接设备')
        self.connection = tk.StringVar(root, value='未连接')
        self.protection = tk.StringVar(root, value='未启用 · 待实机标定')
        self.summary = tk.StringVar(root, value='正在读取限位参考…')
        self.debug_status = tk.StringVar(root)
        root.title('ORCA Core · 启动中心')
        width = min(p(1100), round(root.winfo_screenwidth() * 0.95))
        height = min(p(760), round(root.winfo_screenheight() * 0.9))
        root.geometry(f'{width}x{height}')
        root.minsize(min(p(940), width), min(p(640), height))
        root.configure(bg=self.BG)
        style = ttk.Style(root)
        style.theme_use('clam')
        root.option_add('*Font', ('Microsoft YaHei UI', 10))
        for widget_style in ('TLabel', 'TLabelframe.Label', 'TCheckbutton', 'TSpinbox', 'TCombobox'):
            style.configure(widget_style, font=('Microsoft YaHei UI', 10))
        style.configure('Launch.TButton', font=('Microsoft YaHei UI', 10), padding=(p(15), p(10)))
        style.configure('Primary.TButton', font=('Microsoft YaHei UI', 11, 'bold'),
                        padding=(p(20), p(13)), background=self.BLUE, foreground='white', borderwidth=0)
        style.map('Primary.TButton', background=[('active', '#1748c2'), ('disabled', '#aab7d4')])
        style.configure('Launch.TEntry', padding=p(8))
        style.configure('Launch.Treeview', font=('Microsoft YaHei UI', 10), rowheight=p(34),
                        background='white', fieldbackground='white', foreground=self.INK)
        style.configure('Launch.Treeview.Heading', font=('Microsoft YaHei UI', 10, 'bold'),
                        padding=(p(8), p(10)))
        sidebar = tk.Frame(root, bg='#122238', width=p(220))
        sidebar.pack(side='left', fill='y')
        sidebar.pack_propagate(False)
        tk.Label(sidebar, text='ORCA', fg='white', bg='#122238',
                 font=('Segoe UI', 30, 'bold')).pack(anchor='w', padx=p(28), pady=(p(34), 0))
        tk.Label(sidebar, text='CORE  /  CONTROL DESK', fg='#94a8c2', bg='#122238',
                 font=('Segoe UI', 8)).pack(anchor='w', padx=p(28), pady=(p(2), p(34)))
        self._nav(sidebar, 'home', '01   启动与连接', self.show_home)
        self._nav(sidebar, 'joints', '02   关节控制', self.show_joints)
        self._nav(sidebar, 'references', '03   限位参考', self.show_references)
        self._nav(sidebar, 'vision', '04   视觉跟随', self.show_vision)
        tk.Label(sidebar, text='STS3215\n位置 · 电流 · 限位', fg='#b7c6db', bg='#122238',
                 justify='left', font=('Microsoft YaHei UI', 10)).pack(side='bottom', anchor='w', padx=p(28), pady=p(30))
        tk.Label(sidebar, textvariable=self.debug_status, fg='#f1c86e', bg='#122238',
                 wraplength=p(175), justify='left', font=('Microsoft YaHei UI', 9)).pack(side='bottom', padx=p(22), pady=p(10))
        workspace = tk.Frame(root, bg=self.BG)
        workspace.pack(side='left', fill='both', expand=True, padx=p(30), pady=p(26))
        footer = tk.Frame(workspace, bg=self.BG)
        footer.pack(side='bottom', fill='x', pady=(p(16), 0))
        tk.Label(footer, textvariable=self.status, bg=self.BG, fg=self.MUTED,
                 font=('Microsoft YaHei UI', 10), wraplength=p(760), justify='left').pack(anchor='w')
        self._label(footer, '连接仅打开通信；电机不会因进入界面而使能或运动。',
                    color=self.MUTED, size=9).pack(anchor='w', pady=(p(8), 0))
        self.page_host = tk.Frame(workspace, bg=self.BG)
        self.page_host.pack(fill='both', expand=True)
        body = tk.Frame(self.page_host, bg=self.BG)
        self.pages['home'] = body
        self._label(body, '准备好，开始调试。', size=24, bold=True).pack(anchor='w')
        self._label(body, '连接 STS3215 设备，查看实时反馈、限位提醒和人工标记。',
                    color=self.MUTED).pack(anchor='w', pady=(p(7), p(20)))
        stats = tk.Frame(body, bg=self.BG)
        stats.pack(fill='x', pady=(0, p(18)))
        for index, (title, variable) in enumerate((('设备连接', self.connection), ('负载保护', self.protection), ('参考数据', self.summary))):
            card = tk.Frame(stats, bg='white', padx=p(16), pady=p(12))
            card.grid(row=0, column=index, sticky='nsew', padx=(0, p(10)) if index < 2 else 0)
            stats.columnconfigure(index, weight=1, uniform='stats')
            self._label(card, title, color=self.MUTED, bg='white', size=9).pack(anchor='w')
            tk.Label(card, textvariable=variable, bg='white', fg=self.INK,
                     font=('Microsoft YaHei UI', 11, 'bold'), wraplength=p(215), justify='left').pack(anchor='w', pady=(p(6), 0))
        content = tk.Frame(body, bg='white', padx=p(24), pady=p(20))
        content.pack(fill='both', expand=True)
        self._label(content, '连接实机', size=14, bold=True, bg='white').pack(anchor='w', pady=(0, p(12)))
        self._label(content, '读取电机位置、电流和速度，接近参考限位时提醒并支持人工标记。',
                    color=self.MUTED, bg='white').pack(anchor='w')
        self._label(content, '手部配置文件', bg='white', bold=True).pack(anchor='w', pady=(p(18), p(7)))
        paths = tk.Frame(content, bg='white')
        paths.pack(fill='x')
        self.config_entry = ttk.Entry(paths, textvariable=self.config_path, style='Launch.TEntry',
                                      font=('Microsoft YaHei UI', 10))
        self.config_entry.pack(side='left', fill='x', expand=True, padx=(0, p(8)))
        self.browse_button = ttk.Button(paths, text='选择配置…', command=self._browse, style='Launch.TButton')
        self.browse_button.pack(side='right')
        self._label(content, '选择 config.yaml；留空时使用项目自动发现。',
                    bg='white', color=self.MUTED, size=9).pack(anchor='w', pady=(p(6), p(12)))
        self.debug_check = tk.Checkbutton(content, text='开启调试弹窗与人工标记', variable=self.debug_enabled,
                                         command=self._toggle_debug, bg='white', fg=self.INK,
                                         activebackground='white', font=('Microsoft YaHei UI', 11))
        self.debug_check.pack(anchor='w')
        self._label(content, '原始文本作为初始参考，人工标记按电机和方向更新；保留历史。',
                    bg='white', color=self.MUTED, size=9).pack(anchor='w', pady=(p(4), p(15)))
        actions = tk.Frame(content, bg='white')
        actions.pack(fill='x', side='bottom')
        self.start_button = ttk.Button(actions, text='连接并打开调试  →', style='Primary.TButton', command=self.start)
        self.start_button.pack(side='left')
        self.check_button = ttk.Button(actions, text='启用条件检查', style='Launch.TButton', command=self.show_readiness)
        self.check_button.pack(side='left', padx=p(8))
        self.disconnect_button = ttk.Button(actions, text='断开设备', style='Launch.TButton', command=self.disconnect)
        self.disconnect_button.pack(side='right')
        try:
            self.session = reference_session(self.settings_path)
            self.debug_enabled.set(self.session.enabled)
            self.summary.set(f'{len(self.session.endpoints)} 个电机 · 文本参考')
        except Exception as exc:
            self.summary.set('读取失败')
            self.status.set(f'无法读取调试配置：{exc}')
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.show_home()
        self._poll()

    def px(self, value):
        return round(value * self.scale)

    def _label(self, parent, text, *, size=10, color=None, bg=None, bold=False):
        return tk.Label(parent, text=text, bg=bg or self.BG, fg=color or self.INK,
                        justify='left', font=('Microsoft YaHei UI', size, 'bold' if bold else 'normal'))

    def _nav(self, parent, key, text, command):
        button = tk.Button(parent, text=text, command=command, anchor='w', relief='flat', borderwidth=0,
                           bg='#122238', fg='#b7c6db', cursor='hand2',
                           activebackground='#203c60', activeforeground='white', padx=self.px(22), pady=self.px(14),
                           font=('Microsoft YaHei UI', 11))
        button.pack(fill='x', padx=self.px(12), pady=self.px(4))
        self.nav_buttons[key] = button

    def _show_page(self, key):
        if self.active_page == 'vision' and key != 'vision' and self.vision_page:
            self.vision_page.release_hand()
        if self.active_page == 'joints' and key != 'joints' and self.joint_page:
            self.joint_page.release_hand()
        if self.active_page is not None:
            self.pages[self.active_page].pack_forget()
        self.pages[key].pack(fill='both', expand=True)
        self.active_page = key
        for name, button in self.nav_buttons.items():
            button.configure(bg='#203c60' if name == key else '#122238',
                             fg='white' if name == key else '#b7c6db')

    def _new_page(self, key, title, description):
        if key in self.pages:
            self.pages[key].destroy()
        if self.active_page == key:
            self.active_page = None
        page = tk.Frame(self.page_host, bg=self.BG)
        self.pages[key] = page
        self._label(page, title, size=24, bold=True).pack(anchor='w')
        self._label(page, description, color=self.MUTED).pack(anchor='w', pady=(self.px(7), self.px(20)))
        self._show_page(key)
        return page

    def show_home(self):
        self._show_page('home')

    def show_readiness(self):
        from .startup_checks import check_motion_settings
        state, _, hand = self.controller.snapshot()
        rows = [('右手 STS3215 连接', state == 'connected',
                 '已连接右手 STS3215。' if state == 'connected' else '请先选择实际手部配置并连接设备。')]
        ids = None
        if state == 'connected' and hand is not None:
            ids = list(hand.motor_client.motor_ids)
            rows.append(('人工位置标定', bool(hand.is_calibrated()),
                         '需要有效的电机端点和关节传动比；“标记极限”仅更新调试参考。'))
            try:
                from .joint_jog import wrist_bounds
                from .vision.tracking import load_settings
                low, high = wrist_bounds(load_settings(self.settings_path.parent / 'vision_teleop.json'),
                                         hand.config.joint_to_motor_map)
                rows.append(('手腕范围（仅手腕操作需要）', True, f'1 号电机；关节范围 {low:g}° ～ {high:g}°'))
            except Exception as exc:
                rows.append(('手腕范围（仅手腕操作需要）', False, str(exc)))
        else:
            rows.append(('人工位置标定', False, '连接后检查已载入的标定；当前没有界面标定向导。'))
        rows.extend(check_motion_settings(self.settings_path.parent / 'vision_teleop.json', ids))
        content = '\n\n'.join(f'{"通过" if ready else "待完成"} · {name}\n{detail}' for name, ready, detail in rows)
        self._text_page('readiness', '启用条件检查', '只读取当前状态与配置；不使能、不移动、不写入标定。',
                        content + '\n\n当前仍需通过文件/API完成：手部配置、人工位置标定、保护参数和视觉零位修正。\n'
                        '格式检查通过不等于实机参数已验证。启用动作时仍会检查实时反馈、位置和故障锁定。',
                        refresh=self.show_readiness)
        ttk.Button(self.pages['readiness'], text='返回连接', command=self.show_home,
                   style='Launch.TButton').pack(anchor='w', pady=self.px(6))

    def show_joints(self):
        try:
            if self.joint_page is None:
                from .joint_jog_ui import JointJogPage
                page = self._new_page('joints', '按关节调整', '选择手指或手腕，直接进行多选微调；手腕最多活动半圈。')
                self.joint_page = JointJogPage(page, self.settings_path.parent / 'vision_teleop.json',
                                               self.controller.snapshot, self.px,
                                               lambda: self.active_page == 'joints')
                self.joint_page.pack(fill='both', expand=True)
            else:
                self._show_page('joints')
        except Exception as exc:
            self.status.set(f'关节控制页面无法打开：{exc}')

    def show_vision(self):
        try:
            if self.vision_page is None:
                from .vision.ui import VisionPage
                page = self._new_page('vision', '视觉跟随', '独立运行官方识别与 URDF 重定向，由本项目保护并控制实机。')
                self.vision_page = VisionPage(page, self.settings_path.parent / 'vision_teleop.json',
                                              self.controller.snapshot, self.px)
                self.vision_page.pack(fill='both', expand=True)
            else:
                self._show_page('vision')
        except Exception as exc:
            self.status.set(f'视觉页面无法打开：{exc}')

    def _browse(self):
        if self.controller.snapshot()[0] not in ('disconnected', 'error'):
            self.status.set('请先断开设备，再切换手部配置。')
            return
        path = filedialog.askopenfilename(parent=self.root, title='选择手部配置',
                                          filetypes=[('YAML 配置', '*.yaml *.yml'), ('全部文件', '*')])
        if path:
            self.config_path.set(path)

    def _toggle_debug(self):
        try:
            if self.panel is not None and not self.panel._closed:
                self.panel.enabled.set(self.debug_enabled.get())
                self.panel._toggle()
                self.debug_enabled.set(self.panel.session.enabled)
            elif self.session is not None:
                self.session.set_enabled(self.debug_enabled.get())
            self.status.set('调试设置已保存；独立负载保护不受影响。')
        except Exception as exc:
            self.status.set(f'设置未保存：{exc}')
            if self.session:
                self.debug_enabled.set(self.session.enabled)

    def start(self):
        if self.session is None:
            return
        if self.panel is not None and not self.panel._closed:
            self.panel.root.lift()
            self.status.set('调试窗口已打开；请先关闭它再切换会话。')
            return
        state, _, hand = self.controller.snapshot()
        if state == 'connected':
            self._open_debug(hand=hand)
            return
        path = self.config_path.get().strip()
        if path and not Path(path).is_file():
            self.status.set('配置文件不存在，请重新选择。')
            return
        self._pending_debug = self.controller.connect(path)

    def _open_debug(self, *, hand):
        child = None
        try:
            session = LimitDebugSession(self.settings_path, hand.motor_client.motor_ids,
                                        context={'source': 'launcher_hardware',
                                                 'config_path': str(hand.config.config_path)})
            child = tk.Toplevel(self.root)
            self.panel = LimitDebugWindow(child, session, hand.motor_client)
            self.status.set('实时调试已打开，仅观察反馈。')
        except Exception as exc:
            if child is not None:
                child.destroy()
            self.status.set(f'无法打开调试窗口：{exc}')

    def disconnect(self):
        if self.joint_page:
            try:
                self.joint_page.release_hand()
            except Exception as exc:
                self.status.set(str(exc))
                return
        if self.vision_page:
            try:
                self.vision_page.release_hand()
            except Exception as exc:
                self.status.set(str(exc))
                return
        if self.panel is not None and not self.panel._closed:
            self.panel.close()
        self.controller.disconnect()

    def _poll(self):
        if self._closed:
            return
        state, message, hand = self.controller.snapshot()
        names = {'disconnected': '未连接', 'connecting': '连接中…', 'connected': '已连接',
                 'disconnecting': '断开中…', 'error': '连接异常', 'closed': '已关闭'}
        self.connection.set(names[state])
        busy = state in ('connecting', 'disconnecting')
        editable = state in ('disconnected', 'error')
        self.config_entry.configure(state='normal' if editable else 'disabled')
        self.browse_button.configure(state='normal' if editable else 'disabled')
        self.start_button.configure(state='disabled' if busy or self.session is None else 'normal')
        self.disconnect_button.configure(state='normal' if state == 'connected' else 'disabled')
        if state in ('connecting', 'disconnecting', 'error'):
            self.status.set(message)
        if hand is not None:
            client = hand.motor_client
            # The status display must not block Tk behind a serial transaction.
            if client._bus_lock.acquire(blocking=False):
                try:
                    faults = client.load_faults
                    pending_off = any(not fault.torque_off_acknowledged for fault in faults.values())
                    self.protection.set(('已锁定 · 撤扭矩未确认' if pending_off else '已锁定 · 扭矩已撤销') if faults else
                                        '已启用' if client._load_started is not None else '未启用 · 待实机标定')
                finally:
                    client._bus_lock.release()
        else:
            self.protection.set('未启用 · 待实机标定')
        if self._pending_debug and state not in ('connecting', 'disconnecting'):
            self._pending_debug = False
            if state == 'connected':
                self._open_debug(hand=hand)
        if self.panel is not None and not self.panel._closed:
            self.debug_enabled.set(self.panel.session.enabled)
        if not self.debug_enabled.get():
            self.debug_status.set('调试提醒：已关闭')
        elif self.panel is None or self.panel._closed:
            self.debug_status.set('调试提醒：未运行\n请在连接页重新打开调试窗口')
        else:
            self.debug_status.set('调试提醒：采样异常' if self.panel.session.error else '调试提醒：观察窗口运行中')
        self._after = self.root.after(200, self._poll)

    def show_references(self):
        try:
            session = reference_session(self.settings_path)
            page = self._new_page('references', '限位参考', '人工标记优先，原始文本保留；此处数值用于调试提醒。')
            ttk.Button(page, text='刷新参考', command=self.show_references, style='Launch.TButton').pack(anchor='e', pady=(0, self.px(12)))
            table = tk.Frame(page, bg='white')
            table.pack(fill='both', expand=True)
            tree = ttk.Treeview(table, columns=('id', 'joint', 'direction', 'angle', 'current', 'source'),
                                show='headings', style='Launch.Treeview')
            for key, title, width in zip(tree['columns'], ('电机', '关节', '方向', '参考角度', '标记电流', '来源'), (60, 150, 70, 110, 110, 140)):
                tree.heading(key, text=title)
                tree.column(key, width=self.px(width), minwidth=self.px(width), stretch=True)
            scrollbar = ttk.Scrollbar(table, orient='vertical', command=tree.yview)
            horizontal = ttk.Scrollbar(table, orient='horizontal', command=tree.xview)
            tree.configure(yscrollcommand=scrollbar.set, xscrollcommand=horizontal.set)
            tree.grid(row=0, column=0, sticky='nsew')
            scrollbar.grid(row=0, column=1, sticky='ns')
            horizontal.grid(row=1, column=0, sticky='ew')
            table.rowconfigure(0, weight=1)
            table.columnconfigure(0, weight=1)
            self.reference_tree = tree
            for mid, entry in sorted(session.endpoints.items()):
                for endpoint in entry['endpoints']:
                    current = endpoint.get('current_at_mark_ma')
                    tree.insert('', 'end', values=(mid, entry['joint_description'], endpoint['direction'],
                                f'{endpoint["single_turn_angle_deg"]:.3f}°',
                                f'{current:.1f} mA' if current is not None else '待标记',
                                '人工更新' if endpoint.get('source') == 'operator_mark' else '文本参考'))
        except Exception as exc:
            self.status.set(f'参考读取失败：{exc}')

    def show_history(self):
        try:
            session = reference_session(self.settings_path)
            lines = session.records_path.read_text(encoding='utf-8').splitlines() if session.records_path.exists() else []
            text = []
            for line in lines[-100:]:
                item = json.loads(line)
                text.append(f'{item["marked_at"]}  |  ID {item["motor_id"]} {item["direction"]}\n'
                            f'位置 {item["sample"]["position_counts"]:.1f} counts · '
                            f'电流 {item["sample"]["current_ma"]:.1f} mA · '
                            f'近期峰值 {item["statistics"]["peak_abs_current_ma"]:.1f} mA\n'
                            f'备注：{item.get("note") or "无"}\n')
            self._text_page('history', '标记历史', '查看实机标记记录，最新的记录显示在前。',
                              f'文件：{session.records_path}\n最近 100 条，时间保留记录中的时区。\n\n' +
                              ('\n'.join(reversed(text)) if text else '还没有标记。打开调试窗口后，选择电机并点击“已到极限”。'),
                              refresh=self.show_history)
        except Exception as exc:
            self.status.set(f'历史读取失败：{exc}')

    def _text_page(self, key, title, description, content, refresh=None):
        from tkinter.scrolledtext import ScrolledText
        page = self._new_page(key, title, description)
        if refresh:
            ttk.Button(page, text='刷新记录', command=refresh, style='Launch.TButton').pack(anchor='e', pady=(0, self.px(12)))
        text = ScrolledText(page, wrap='word', font=('Microsoft YaHei UI', 11),
                            padx=self.px(20), pady=self.px(20), background='white', foreground=self.INK,
                            relief='flat', borderwidth=0, spacing1=self.px(5), spacing3=self.px(8))
        text.pack(fill='both', expand=True)
        text.insert('1.0', content)
        text.configure(state='disabled')

    def show_help(self):
        self._text_page('help', '使用说明', '连接、调试与限位标记的操作流程。',
            '1. 选择 STS3215 手部配置，点击“连接并打开调试”。连接不会使能扭矩或发送动作。\n\n'
            '2. 开启调试后，接近参考端点会弹窗。在窗口内选择电机、方向并标记“已到极限”。\n\n'
            '3. 人工标记更新该方向的调试参考；原始记录和历史保留。\n\n'
            '4. 电流保护需实机标定阈值后单独启用。“开启调试”不等于“开启负载保护”。\n\n'
            '5. 在“视觉跟随”页启动独立的官方识别与重定向，可查看右手十六个手指关节的目标角度。实机跟随需完成标定和保护配置后手动启用。离开页面会停止跟随。\n\n'
            '运动程序已占用串口时，应在该程序中共享客户端接入调试窗口，不能重复连接。\n\n'
            f'限位说明：{self.settings_path.parent / "docs" / "sts3215.md"}\n'
            f'视觉说明：{self.settings_path.parent / "docs" / "vision.md"}')

    def close(self):
        if self._closed:
            return
        self._closed = True
        if self._after:
            self.root.after_cancel(self._after)
        # One failed cleanup must not leave the other workers or the window alive.
        try:
            for component in (self.joint_page, self.vision_page, self.panel, self.controller):
                if component is not None:
                    try:
                        component.close()
                    except Exception:
                        logging.getLogger(__name__).exception('Application cleanup failed')
        finally:
            self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description='ORCA Core 桌面启动中心')
    parser.add_argument('--debug-settings', default='servo_debug.json')
    args = parser.parse_args()
    enable_high_dpi()
    root = tk.Tk()
    window = LauncherWindow(root, args.debug_settings)
    try:
        root.mainloop()
    finally:
        window.close()


if __name__ == '__main__':
    main()
