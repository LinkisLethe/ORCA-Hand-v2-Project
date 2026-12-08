"""Non-modal Tk limit-debug window for live STS3215 feedback."""
from .utils.ui_language import tr, display_var, DisplayCombobox
import argparse
from .utils.timing import monotonic
import tkinter as tk
from tkinter import ttk

from .limit_debug import DebugSampler, LimitDebugSession
from .utils.tk_theme import apply_theme, BG
from .utils.record_labels import direction_label, joint_label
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
        self.status = tk.StringVar(root, value='Debug enabled / Waiting for feedback' if session.enabled else 'Debug off')
        title = 'ORCA / Limit observation' + (' [Test data]' if session.demo else '')
        root.title(tr(title))
        root.geometry(f'{p(960)}x{p(570)}')
        root.minsize(p(820), p(500))
        apply_theme(root, p)
        root.configure(bg=BG)
        outer = ttk.Frame(root, padding=p(22))
        outer.pack(fill='both', expand=True)
        header = ttk.Frame(outer)
        header.pack(fill='x')
        ttk.Label(header, text=tr('Limit observation'), font=('Segoe UI', 18, 'bold')).pack(side='left')
        self.toggle = ttk.Checkbutton(header, text=tr('Enable alerts and marking'), variable=self.enabled,
                                      command=self._toggle)
        self.toggle.pack(side='right')
        subtitle = ('Test data / No serial connection / Separate test records' if session.demo else
                    'Observe feedback and capture limits. Independent load protection remains active.')
        ttk.Label(outer, text=tr(subtitle), foreground='#596579').pack(anchor='w', pady=(p(8), p(18)))
        columns = ('id', 'joint', 'position', 'current', 'velocity', 'state')
        self.table = ttk.Treeview(outer, columns=columns, show='headings', height=8, selectmode='browse', style='Launch.Treeview')
        for column, label, width in zip(columns,
                ('Motor ID', 'Joint', 'Position / counts', 'Current / mA', 'Speed / rad/s', 'Status'),
                (70, 140, 130, 110, 130, 280)):
            self.table.heading(column, text=tr(label), anchor='center')
            self.table.column(column, width=p(width), anchor='center')
        self.table.tag_configure('warning', foreground='#9a5700')
        self.table.tag_configure('fault', foreground='#b3261e')
        self.table.pack(fill='both', expand=True)
        entry_frame = ttk.Frame(outer)
        entry_frame.pack(fill='x', pady=(p(18), p(12)))
        ttk.Label(entry_frame, text=tr('Direction')).pack(side='left')
        self.direction = DisplayCombobox(entry_frame, values=('Inward', 'Outward', 'Left', 'Right', 'Unspecified'),
                                      state='readonly', width=9)
        self.direction.set('Unspecified')
        self.direction.pack(side='left', padx=(p(8), p(16)))
        ttk.Label(entry_frame, text=tr('Note')).pack(side='left')
        self.note = ttk.Entry(entry_frame)
        self.note.pack(side='left', fill='x', expand=True, padx=p(8))
        self.mark_button = ttk.Button(entry_frame, text=tr('Mark measured limit'), command=self._mark_selected, style='Primary.TButton')
        self.mark_button.pack(side='right')
        ttk.Label(outer, textvariable=display_var(self.status), wraplength=p(870)).pack(anchor='w', pady=(p(8), p(6)))
        ttk.Label(outer, text=tr(f'Record file: {session.records_path}'), foreground='#596579', wraplength=p(870)).pack(anchor='w')
        ttk.Label(outer, text=tr('Alerts indicate proximity to recorded endpoints or rising load, not a verified mechanical stop.'),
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
            self.status.set(f'Settings not saved: {exc}')
            return
        self._dismiss_popup()
        for item in self.table.get_children():
            self.table.delete(item)
        self.status.set('Debug enabled / Waiting for fresh feedback' if self.session.enabled else
                        'Debug off / Alerts and marking disabled; load protection unchanged')

    def _mark_selected(self):
        selected = self.table.selection()
        if not selected:
            self.status.set('Select a motor in the table first')
            return
        self._mark(int(selected[0]), self.direction.get(), self.note.get())

    def _mark(self, motor_id, direction, note):
        try:
            record = self.session.mark_limit(motor_id, direction, note)
            self.status.set(f'Saved: motor {motor_id} {direction_label(direction)}, '
                            f'Current {record["sample"]["current_ma"]:.1f} mA, '
                            f'Recent peak {record["statistics"]["peak_abs_current_ma"]:.1f} mA. '
                            + ('Directional debug reference updated.' if record['reference_updated'] else
                               f'Reference unchanged: {record.get("reference_update_error", "Unknown reason")}'))
            self._dismiss_popup()
        except Exception as exc:
            self.status.set(f'Mark not saved: {exc}')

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
        window.title(tr('Debug alert / Approaching a limit' + (' [Test]' if self.session.demo else '')))
        window.geometry(f'{p(580)}x{p(390)}')
        window.transient(self.root)
        body = ttk.Frame(window, padding=p(24))
        body.pack(fill='both', expand=True)
        ttk.Label(body, text=tr(f'Motor {mid} / Check whether the limit has been reached'),
                  font=('Segoe UI', 15, 'bold')).pack(anchor='w')
        ttk.Label(body, text=tr('Reason: ' + ' / '.join(map(direction_label, event['reasons']))),
                  foreground='#9a5700', wraplength=p(490)).pack(anchor='w', pady=p(10))
        references = self.session.endpoints.get(mid, {}).get('endpoints', [])
        reference_text = []
        for reference in references:
            current = reference.get('current_at_mark_ma')
            current_text = f'{current:.1f} mA' if current is not None else 'Current not marked'
            source = 'Manual mark' if reference.get('source') == 'operator_mark' else 'Original record'
            reference_text.append(f'{direction_label(reference["direction"])}: {reference["single_turn_angle_deg"]:.2f}° / {current_text} ({source})')
        ttk.Label(body, text=tr('\n'.join(reference_text)), foreground='#596579').pack(anchor='w')
        self.popup_values = tk.StringVar(window)
        ttk.Label(body, textvariable=display_var(self.popup_values)).pack(anchor='w', pady=p(8))
        ttk.Label(body, text=tr('Save the latest feedback and recent samples to update this reference.\nSoft limits, current cutoffs and fault latches remain unchanged.')).pack(anchor='w')
        direction = DisplayCombobox(body, values=('Inward', 'Outward', 'Left', 'Right', 'Unspecified'),
                                 state='readonly', width=12)
        direction.set(direction_label(event['sample']['near_directions'][0]) if event['sample']['near_directions'] else 'Unspecified')
        direction.pack(anchor='w', pady=p(10))
        buttons = ttk.Frame(body)
        buttons.pack(fill='x')
        ttk.Button(buttons, text=tr('Confirm limit and record'),
                   command=lambda: self._mark(mid, direction.get(), self.note.get())).pack(side='left')
        ttk.Button(buttons, text=tr('Dismiss'), command=self._dismiss_popup).pack(side='right')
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
            reason = ('Stale feedback' if stale else sample['fault'] or
                      ('Near reference: ' + '/'.join(map(direction_label, sample['near_directions'])) if sample['near_directions'] else
                       'Current load warning' if sample['load_warning'] else 'Observing'))
            values = (mid, joint_label(self.session.endpoints.get(mid, {}).get('joint_description')),
                      f'{sample["position_counts"]:.1f}', f'{sample["current_ma"]:.1f}',
                      f'{sample["velocity_rad_s"]:.3f}', reason)
            tags = ('fault',) if sample['fault'] else ('warning',) if reason != 'Observing' else ()
            if self.table.exists(str(mid)):
                self.table.item(str(mid), values=tr(values), tags=tags)
            else:
                self.table.insert('', 'end', iid=str(mid), values=tr(values), tags=tags)
        if self.popup is None and self.session.enabled:
            event = self.session.pop_event()
            if event and now - event['sample']['monotonic_s'] <= self.session.settings['max_sample_age_s']:
                self._show_popup(event)
        if self.popup is not None and self.popup_motor in latest:
            sample = latest[self.popup_motor]
            age = now - sample['monotonic_s']
            self.popup_values.set(f'Current: {sample["current_ma"]:.1f} mA    Position: {sample["position_counts"]:.1f} counts\n'
                                  f'Sample age: {age:.2f} s' + (' (feedback error)' if self.session.error else ''))
        if self.session.error:
            self.status.set(f'Sampling error: {self.session.error}')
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
    parser = argparse.ArgumentParser(description='STS3215 limit alerts and manual marking')
    add_hand_arguments(parser, feedback_flag=False, mock_flag=False)
    parser.add_argument('--debug-settings', default='servo_debug.json')
    args = parser.parse_args()
    hand = create_hand_from_args(args, engage_feedback=False, engage_sensors=False)
    try:
        connect_hand(hand, interactive=False)
        client = hand.motor_client
        if client.motor_type != 'sts3215':
            parser.error('This window uses STS3215 counts; select the matching configuration')
        session = LimitDebugSession(args.debug_settings, client.motor_ids,
                                    context={'motor_type': client.motor_type,
                                             'config_path': str(hand.config.config_path),
                                             'hand_type': hand.config.type})
        enable_high_dpi()
        root = tk.Tk()
        window = LimitDebugWindow(root, session, client)
        from .utils.tk_lifecycle import run_window
        run_window(root, window.close)
    finally:
        hand.disconnect()


if __name__ == '__main__':
    main()
