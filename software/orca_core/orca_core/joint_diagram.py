"""Small native hand diagram linked to the manual joint rows."""
import tkinter as tk
from tkinter import ttk

from .joint_jog import JOINT_LABELS
from .utils.tk_theme import ACCENT, FONT, INK, LINE, MUTED, SURFACE
from .utils.ui_language import tr


class JointDiagram(ttk.Frame):
    def __init__(self, parent, px, hover):
        super().__init__(parent)
        self.hover = hover
        self.motors = {}
        self.points = {}
        self.hovered = None
        self.selected, self.active = set(), set()
        ttk.Label(self, text='Right-hand diagram', font=(FONT, 10, 'bold')).pack(anchor='w')
        self.canvas = tk.Canvas(self, height=px(154), width=px(178), background=SURFACE,
                                highlightbackground=LINE, highlightthickness=1)
        self.canvas.pack(fill='x', pady=(px(3), 0))
        self.label = ttk.Label(self, text='', style='Muted.TLabel')
        self.label.pack(fill='x')
        self.canvas.bind('<Configure>', self.draw)
        self.canvas.bind('<Motion>', self._point_at_cursor)
        self.canvas.bind('<Leave>', lambda event: self._set_hover(None))

    def set_motors(self, motors):
        if self.motors != motors:
            self.motors = motors
            self.draw()

    def draw(self, event=None):
        canvas = self.canvas
        width, height = canvas.winfo_width(), canvas.winfo_height()
        unit = min(width / 226, height / 174)
        if unit <= .02:
            return
        ox, oy = (width - 226 * unit) / 2, (height - 174 * unit) / 2
        canvas.delete('all')

        def coords(points):
            return [value for x, y in points for value in (ox + x * unit, oy + y * unit)]

        fingers = (('index', 90, 26, 48), ('middle', 116, 16, 43),
                   ('ring', 142, 24, 47), ('pinky', 168, 38, 56))
        for _, x, tip, _ in fingers:
            canvas.create_line(*coords(((x, tip), (x, 83))), fill='#dce8f0',
                               width=max(1, 17 * unit), capstyle='round')
        canvas.create_polygon(*coords(((75, 78), (172, 77), (193, 94), (184, 134),
                                       (155, 150), (115, 150), (87, 135), (74, 108))),
                              fill='#edf3f7', outline='#a7bdcb', width=max(1, unit), smooth=True)
        canvas.create_line(*coords(((32, 77), (50, 96), (70, 113), (88, 133))),
                           fill='#dce8f0', width=max(1, 19 * unit), capstyle='round', joinstyle='round')
        canvas.create_line(*coords(((134, 143), (134, 159))), fill='#dce8f0',
                           width=max(1, 23 * unit), capstyle='round')

        centers = {'thumb_dip': (32, 77), 'thumb_mcp': (50, 96), 'thumb_abd': (70, 113),
                   'thumb_cmc': (88, 133), 'wrist': (134, 156)}
        for finger, x, _, pip in fingers:
            centers.update({f'{finger}_pip': (x, pip), f'{finger}_mcp': (x, 72), f'{finger}_abd': (x, 95)})
        self.points.clear()
        for joint, (x, y) in centers.items():
            tags = ('joint-marker', joint)
            dot = canvas.create_oval(*coords(((x - 8, y - 8), (x + 8, y + 8))), width=1, tags=tags)
            label = canvas.create_text(*coords(((x, y),)), text=str(self.motors.get(joint, '')),
                                       font=(FONT, -max(8, round(9 * unit)), 'bold'), tags=tags)
            self.points[joint] = dot, label
        self._paint()

    def _point_at_cursor(self, event):
        tags = self.canvas.gettags('current')
        self._set_hover(tags[1] if 'joint-marker' in tags else None)

    def _set_hover(self, joint):
        if joint == self.hovered:
            return
        self.hovered = joint
        self._paint()
        self.hover(joint)

    def update_highlights(self, selected, active):
        self.selected, self.active = selected, active
        self._paint()

    def _paint(self):
        for joint, (dot, label) in self.points.items():
            fill, outline, ink = ('#fff3e2', '#a94713', '#813507') if joint in self.active else (
                (ACCENT, ACCENT, 'white') if joint == self.hovered else
                ('#ccebed', ACCENT, INK) if joint in self.selected else (SURFACE, '#809cad', INK))
            self.canvas.itemconfigure(dot, fill=fill, outline=outline)
            self.canvas.itemconfigure(label, fill=ink)
        joint = self.hovered or next((j for j in self.points if j in self.active), None)
        self.label.configure(text=tr(JOINT_LABELS[joint]) if joint else '')
