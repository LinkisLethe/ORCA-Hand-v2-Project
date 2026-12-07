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
from .utils.tk_theme import apply_theme, BG, INK, MUTED, ACCENT, FONT
from .utils.record_labels import direction_label, joint_label


class ConnectionController:
    """Own one connection; worker threads never call Tk or enable motion."""

    def __init__(self, factory=None):
        if factory is None:
            from .hand_factory import load_hand
            factory = load_hand
        self.factory = factory
        self.hand = None
        self.state = 'disconnected'
        self.message = 'No device connected'
        self._lock = threading.Lock()
        self._disconnect_thread = None

    def snapshot(self):
        with self._lock:
            return self.state, self.message, self.hand

    def connect(self, config_path):
        with self._lock:
            if self.state not in ('disconnected', 'error'):
                return False
            self.state, self.message = 'connecting', 'Loading configuration and detecting motors...'
        threading.Thread(target=self._connect, args=(config_path,), daemon=True).start()
        return True

    def _connect(self, config_path):
        hand = None
        try:
            hand = self.factory(config_path=config_path or None,
                                engage_feedback=False, engage_sensors=False)
            if hand.config.type != 'right':
                raise ValueError('This desk supports the right hand only. Select a right-hand configuration.')
            success, message = hand.connect(interactive=False)
            if not success:
                raise RuntimeError(message)
            if hand.motor_client.motor_type != 'sts3215':
                raise ValueError('Select an STS3215 hand configuration for this debug window.')
            with self._lock:
                if self.state != 'closed':
                    self.hand = hand
                    self.state, self.message = 'connected', f'Connected / {len(hand.motor_client.motor_ids)} motors'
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
            self.state, self.message = 'disconnecting', 'Releasing connection...'
            self._disconnect_thread = threading.Thread(target=self._disconnect, args=(hand,),
                                                       daemon=True, name='orca-disconnect')
            self._disconnect_thread.start()
        return True

    def _disconnect(self, hand):
        try:
            result = hand.disconnect()
            if isinstance(result, tuple) and not result[0]:
                raise RuntimeError(result[1])
            state, message = 'disconnected', 'Connection released'
        except Exception as exc:
            state, message = 'error', f'Disconnect failed: {exc}'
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
    BG, INK, MUTED, BLUE = BG, INK, MUTED, ACCENT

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
        self.status = tk.StringVar(root, value='Ready / Choose a configuration to connect')
        self.connection = tk.StringVar(root, value='Disconnected')
        self.protection = tk.StringVar(root, value='Pending calibration')
        self.summary = tk.StringVar(root, value='Loading references...')
        self.debug_status = tk.StringVar(root)
        root.title('ORCA Core / Control Desk')
        width = min(p(1180), round(root.winfo_screenwidth() * 0.95))
        height = min(p(800), round(root.winfo_screenheight() * 0.9))
        root.geometry(f'{width}x{height}')
        root.minsize(min(p(940), width), min(p(640), height))
        root.configure(bg=self.BG)
        apply_theme(root, p)
        sidebar = tk.Frame(root, bg='#122238', width=p(188))
        sidebar.pack(side='left', fill='y')
        sidebar.pack_propagate(False)
        tk.Label(sidebar, text='ORCA', fg='white', bg='#122238',
                 font=('Segoe UI', 25, 'bold')).pack(anchor='w', padx=p(28), pady=(p(34), 0))
        tk.Label(sidebar, text='CORE  /  RIGHT HAND', fg='#94a8c2', bg='#122238',
                 font=('Segoe UI', 8)).pack(anchor='w', padx=p(28), pady=(p(2), p(34)))
        self._nav(sidebar, 'home', '01   Connection', self.show_home)
        self._nav(sidebar, 'joints', '02   Joint control', self.show_joints)
        self._nav(sidebar, 'references', '03   Limit references', self.show_references)
        self._nav(sidebar, 'vision', '04   Hand tracking', self.show_vision)
        sidebar_footer = tk.Frame(sidebar, bg='#122238')
        sidebar_footer.pack(side='bottom', fill='x', padx=p(18), pady=p(24))
        self.sidebar_status_label = tk.Label(
            sidebar_footer, textvariable=self.debug_status, fg='#f1c86e', bg='#122238',
            width=1, wraplength=p(140), anchor='nw', justify='left', font=('Segoe UI', 9))
        self.sidebar_status_label.pack(fill='x', pady=(0, p(20)))
        self.sidebar_device_label = tk.Label(
            sidebar_footer, text='STS3215\nRIGHT HAND / 17 AXES', fg='#b7c6db', bg='#122238',
            width=1, wraplength=p(140), anchor='nw', justify='left', font=('Segoe UI', 9))
        self.sidebar_device_label.pack(fill='x')
        for label in (self.sidebar_status_label, self.sidebar_device_label):
            label.bind('<Configure>', self._wrap_sidebar_label)
        workspace = tk.Frame(root, bg=self.BG)
        workspace.pack(side='left', fill='both', expand=True, padx=p(24), pady=p(22))
        footer = tk.Frame(workspace, bg=self.BG)
        footer.pack(side='bottom', fill='x', pady=(p(16), 0))
        tk.Label(footer, textvariable=self.status, bg=self.BG, fg=self.MUTED,
                 font=('Segoe UI', 10), wraplength=p(760), justify='left').pack(anchor='w')
        self._label(footer, 'Connecting opens communication only. Motion requires explicit arming.',
                    color=self.MUTED, size=9).pack(anchor='w', pady=(p(8), 0))
        self.page_host = tk.Frame(workspace, bg=self.BG)
        self.page_host.pack(fill='both', expand=True)
        body = tk.Frame(self.page_host, bg=self.BG)
        self.pages['home'] = body
        self._label(body, 'Your hand. In control.', size=22, bold=True).pack(anchor='w')
        self._label(body, 'Connect your right hand to monitor feedback and prepare for controlled motion.',
                    color=self.MUTED).pack(anchor='w', pady=(p(7), p(20)))
        stats = tk.Frame(body, bg=self.BG)
        stats.pack(fill='x', pady=(0, p(18)))
        for index, (title, variable) in enumerate((('DEVICE', self.connection), ('PROTECTION', self.protection), ('REFERENCES', self.summary))):
            card = tk.Frame(stats, bg='white', padx=p(16), pady=p(12))
            card.grid(row=0, column=index, sticky='nsew', padx=(0, p(10)) if index < 2 else 0)
            stats.columnconfigure(index, weight=1, uniform='stats')
            self._label(card, title, color=self.MUTED, bg='white', size=9).pack(anchor='w')
            tk.Label(card, textvariable=variable, bg='white', fg=self.INK,
                     font=('Segoe UI', 11, 'bold'), wraplength=p(215), justify='left').pack(anchor='w', pady=(p(6), 0))
        content = tk.Frame(body, bg='white', padx=p(24), pady=p(20))
        content.pack(fill='both', expand=True)
        self._label(content, 'Connect your hardware', size=14, bold=True, bg='white').pack(anchor='w', pady=(0, p(12)))
        self._label(content, 'Read position, current and speed. Capture limits as you calibrate.',
                    color=self.MUTED, bg='white').pack(anchor='w')
        self._label(content, 'Hand configuration', bg='white', bold=True).pack(anchor='w', pady=(p(18), p(7)))
        paths = tk.Frame(content, bg='white')
        paths.pack(fill='x')
        self.config_entry = ttk.Entry(paths, textvariable=self.config_path, style='Launch.TEntry',
                                      font=('Segoe UI', 10))
        self.config_entry.pack(side='left', fill='x', expand=True, padx=(0, p(8)))
        self.browse_button = ttk.Button(paths, text='Browse...', command=self._browse, style='Launch.TButton')
        self.browse_button.pack(side='right')
        self._label(content, 'Choose config.yaml, or leave blank to use automatic discovery.',
                    bg='white', color=self.MUTED, size=9).pack(anchor='w', pady=(p(6), p(12)))
        self.debug_check = tk.Checkbutton(content, text='Enable debug alerts and manual marking', variable=self.debug_enabled,
                                         command=self._toggle_debug, bg='white', fg=self.INK,
                                         activebackground='white', font=('Segoe UI', 11))
        self.debug_check.pack(anchor='w')
        self._label(content, 'Measured marks replace references by motor and direction. History is retained.',
                    bg='white', color=self.MUTED, size=9).pack(anchor='w', pady=(p(4), p(15)))
        actions = tk.Frame(content, bg='white')
        actions.pack(fill='x', side='bottom')
        self.start_button = ttk.Button(actions, text='Connect device  →', style='Primary.TButton', command=self.start)
        self.start_button.pack(side='left')
        self.check_button = ttk.Button(actions, text='Readiness check', style='Launch.TButton', command=self.show_readiness)
        self.check_button.pack(side='left', padx=p(8))
        self.disconnect_button = ttk.Button(actions, text='Disconnect', style='Launch.TButton', command=self.disconnect)
        self.disconnect_button.pack(side='right')
        try:
            self.session = reference_session(self.settings_path)
            self.debug_enabled.set(self.session.enabled)
            self.summary.set(f'{len(self.session.endpoints)} motors / Recorded limits')
        except Exception as exc:
            self.summary.set('Load failed')
            self.status.set(f'Cannot read debug settings: {exc}')
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.show_home()
        self._poll()

    def px(self, value):
        return round(value * self.scale)

    def _wrap_sidebar_label(self, event):
        # Wrap to allocated space, rather than clipping a centered natural width.
        width = max(1, event.width - self.px(8))
        if int(event.widget.cget('wraplength')) != width:
            event.widget.configure(wraplength=width)

    def _label(self, parent, text, *, size=10, color=None, bg=None, bold=False):
        return tk.Label(parent, text=text, bg=bg or self.BG, fg=color or self.INK,
                        justify='left', wraplength=self.px(660), anchor='w',
                        font=('Segoe UI', size, 'bold' if bold else 'normal'))

    def _nav(self, parent, key, text, command):
        button = tk.Button(parent, text=text, command=command, anchor='w', relief='flat', borderwidth=0,
                           bg='#122238', fg='#b7c6db', cursor='hand2',
                           activebackground='#24445b', activeforeground='white', padx=self.px(16), pady=self.px(12),
                           font=('Segoe UI', 10))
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
            button.configure(bg='#24445b' if name == key else '#122238',
                             fg='white' if name == key else '#b7c6db')

    def _new_page(self, key, title, description):
        if key in self.pages:
            self.pages[key].destroy()
        if self.active_page == key:
            self.active_page = None
        page = tk.Frame(self.page_host, bg=self.BG)
        self.pages[key] = page
        self._label(page, title, size=22, bold=True).pack(anchor='w')
        self._label(page, description, color=self.MUTED).pack(anchor='w', pady=(self.px(7), self.px(20)))
        self._show_page(key)
        return page

    def show_home(self):
        self._show_page('home')

    def show_readiness(self):
        from .startup_checks import check_motion_settings
        state, _, hand = self.controller.snapshot()
        rows = [('Right-hand STS3215 connection', state == 'connected',
                 'Right-hand STS3215 connected.' if state == 'connected' else 'Select the hardware configuration and connect first.')]
        ids = None
        if state == 'connected' and hand is not None:
            ids = list(hand.motor_client.motor_ids)
            rows.append(('Manual position calibration', bool(hand.is_calibrated()),
                         'Valid motor endpoints and joint ratios are required. Limit marks update debug references only.'))
            try:
                from .joint_jog import wrist_bounds
                from .vision.tracking import load_settings
                low, high = wrist_bounds(load_settings(self.settings_path.parent / 'vision_teleop.json'),
                                         hand.config.joint_to_motor_map)
                rows.append(('Wrist range (wrist control only)', True, f'Motor 1; joint range {low:g}° ～ {high:g}°'))
            except Exception as exc:
                rows.append(('Wrist range (wrist control only)', False, str(exc)))
        else:
            rows.append(('Manual position calibration', False, 'Connect to check loaded calibration. Use the API to calibrate.'))
        rows.extend(check_motion_settings(self.settings_path.parent / 'vision_teleop.json', ids))
        content = '\n\n'.join(f'{"READY" if ready else "PENDING"} · {name}\n{detail}' for name, ready, detail in rows)
        self._text_page('readiness', 'Readiness check', 'Review prerequisites before motion. This check is read-only.',
                        content + '\n\nUse files or the API to configure the hand, calibration, protection and visual offsets.\n'
                        'A valid format does not verify physical measurements. Arming also checks live feedback, position and faults.',
                        refresh=self.show_readiness)
        ttk.Button(self.pages['readiness'], text='Back to connection', command=self.show_home,
                   style='Launch.TButton').pack(anchor='w', pady=self.px(6))

    def show_joints(self):
        try:
            if self.joint_page is None:
                from .joint_jog_ui import JointJogPage
                page = self._new_page('joints', 'Joint control', 'Select joints, then tap to step or hold to jog. Wrist travel is limited to 180°.')
                self.joint_page = JointJogPage(page, self.settings_path.parent / 'vision_teleop.json',
                                               self.controller.snapshot, self.px,
                                               lambda: self.active_page == 'joints')
                self.joint_page.pack(fill='both', expand=True)
            else:
                self._show_page('joints')
        except Exception as exc:
            self.status.set(f'Cannot open joint control: {exc}')

    def show_vision(self):
        try:
            if self.vision_page is None:
                from .vision.ui import VisionPage
                page = self._new_page('vision', 'Hand tracking', 'Track your right hand. Enable following when calibration and protection are ready.')
                self.vision_page = VisionPage(page, self.settings_path.parent / 'vision_teleop.json',
                                              self.controller.snapshot, self.px)
                self.vision_page.pack(fill='both', expand=True)
            else:
                self._show_page('vision')
        except Exception as exc:
            self.status.set(f'Cannot open tracking: {exc}')

    def _browse(self):
        if self.controller.snapshot()[0] not in ('disconnected', 'error'):
            self.status.set('Disconnect before switching the hand configuration.')
            return
        path = filedialog.askopenfilename(parent=self.root, title='Choose hand configuration',
                                          filetypes=[('YAML configuration', '*.yaml *.yml'), ('All files', '*')])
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
            self.status.set('Debug settings saved. Independent load protection is unchanged.')
        except Exception as exc:
            self.status.set(f'Settings not saved: {exc}')
            if self.session:
                self.debug_enabled.set(self.session.enabled)

    def start(self):
        if self.session is None:
            return
        if self.panel is not None and not self.panel._closed:
            self.panel.root.lift()
            self.status.set('Debug window is already open. Close it before switching sessions.')
            return
        state, _, hand = self.controller.snapshot()
        if state == 'connected':
            self._open_debug(hand=hand)
            return
        path = self.config_path.get().strip()
        if path and not Path(path).is_file():
            self.status.set('Configuration file does not exist; choose another file.')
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
            self.status.set('Live observation open / Feedback only')
        except Exception as exc:
            if child is not None:
                child.destroy()
            self.status.set(f'Cannot open debug window: {exc}')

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
        names = {'disconnected': 'Disconnected', 'connecting': 'Connecting...', 'connected': 'Connected',
                 'disconnecting': 'Disconnecting...', 'error': 'Connection error', 'closed': 'Closed'}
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
                    self.protection.set(('Locked / Torque release pending' if pending_off else 'Locked / Torque released') if faults else
                                        'Enabled' if client._load_started is not None else 'Pending calibration')
                finally:
                    client._bus_lock.release()
        else:
            self.protection.set('Pending calibration')
        if self._pending_debug and state not in ('connecting', 'disconnecting'):
            self._pending_debug = False
            if state == 'connected':
                self._open_debug(hand=hand)
        if self.panel is not None and not self.panel._closed:
            self.debug_enabled.set(self.panel.session.enabled)
        if not self.debug_enabled.get():
            self.debug_status.set('DEBUG / Off')
        elif self.panel is None or self.panel._closed:
            self.debug_status.set('DEBUG / Not running\nReopen debug from Connection')
        else:
            self.debug_status.set('DEBUG / Sampling error' if self.panel.session.error else 'DEBUG / Observing')
        self._after = self.root.after(200, self._poll)

    def show_references(self):
        try:
            session = reference_session(self.settings_path)
            page = self._new_page('references', 'Limit references', 'Recorded endpoints for debug alerts. Manual marks take precedence.')
            ttk.Button(page, text='Refresh', command=self.show_references, style='Launch.TButton').pack(anchor='e', pady=(0, self.px(12)))
            table = tk.Frame(page, bg='white')
            table.pack(fill='both', expand=True)
            tree = ttk.Treeview(table, columns=('id', 'joint', 'direction', 'angle', 'current', 'source'),
                                show='headings', style='Launch.Treeview')
            for key, title, width in zip(tree['columns'], ('Motor', 'Joint', 'Direction', 'Reference angle', 'Marked current', 'Source'), (60, 150, 70, 110, 110, 140)):
                tree.heading(key, text=title, anchor='center')
                tree.column(key, width=self.px(width), minwidth=self.px(width),
                            anchor='center', stretch=key not in ('id', 'direction'))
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
                    tree.insert('', 'end', values=(mid, joint_label(entry['joint_description']), direction_label(endpoint['direction']),
                                f'{endpoint["single_turn_angle_deg"]:.3f}°',
                                f'{current:.1f} mA' if current is not None else 'Not marked',
                                'Manual mark' if endpoint.get('source') == 'operator_mark' else 'Original record'))
        except Exception as exc:
            self.status.set(f'Cannot read references: {exc}')

    def show_history(self):
        try:
            session = reference_session(self.settings_path)
            lines = session.records_path.read_text(encoding='utf-8').splitlines() if session.records_path.exists() else []
            text = []
            for line in lines[-100:]:
                item = json.loads(line)
                text.append(f'{item["marked_at"]}  |  ID {item["motor_id"]} {direction_label(item["direction"])}\n'
                            f'Position {item["sample"]["position_counts"]:.1f} counts · '
                            f'Current {item["sample"]["current_ma"]:.1f} mA · '
                            f'Recent peak {item["statistics"]["peak_abs_current_ma"]:.1f} mA\n'
                            f'Note: {item.get("note") or "None"}\n')
            self._text_page('history', 'Mark history', 'Recorded hardware observations, newest first.',
                              f'File: {session.records_path}\nLatest 100 records. Timestamps retain the recorded timezone.\n\n' +
                              ('\n'.join(reversed(text)) if text else 'No marks yet. Select a motor in the debug window to record a limit.'),
                              refresh=self.show_history)
        except Exception as exc:
            self.status.set(f'Cannot read history: {exc}')

    def _text_page(self, key, title, description, content, refresh=None):
        from tkinter.scrolledtext import ScrolledText
        page = self._new_page(key, title, description)
        if refresh:
            ttk.Button(page, text='Refresh records', command=refresh, style='Launch.TButton').pack(anchor='e', pady=(0, self.px(12)))
        text = ScrolledText(page, wrap='word', font=('Segoe UI', 11),
                            padx=self.px(20), pady=self.px(20), background='white', foreground=self.INK,
                            relief='flat', borderwidth=0, spacing1=self.px(5), spacing3=self.px(8))
        text.pack(fill='both', expand=True)
        text.insert('1.0', content)
        text.configure(state='disabled')

    def show_help(self):
        self._text_page('help', 'Quick guide', 'Connection, calibration and controlled motion.',
            '1. Select an STS3215 right-hand configuration and connect. Connection alone does not enable torque.\n\n'
            '2. Open debug observation to view feedback and record measured limits. Marks update debug references only.\n\n'
            '3. Complete manual calibration, position soft limits and current protection before arming.\n\n'
            '4. Select joints to jog, or start hand tracking and explicitly enable following. Leaving either page stops control.\n\n'
            '5. Stop releases torque. Close the window or press Ctrl+C in the launching terminal to exit.\n\n'
            'Do not open the same serial port from multiple processes.\n\n'
            f'Documentation: {self.settings_path.parent / "docs"}')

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
    parser = argparse.ArgumentParser(description='ORCA Core Control Desk')
    parser.add_argument('--debug-settings', default='servo_debug.json')
    args = parser.parse_args()
    enable_high_dpi()
    root = tk.Tk()
    window = LauncherWindow(root, args.debug_settings)
    from .utils.tk_lifecycle import run_window
    run_window(root, window.close)


if __name__ == '__main__':
    main()
