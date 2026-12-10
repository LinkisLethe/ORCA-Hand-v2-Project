"""Camera-only gesture labels and visual sample collection; no motor access."""
import tkinter as tk
from tkinter import ttk

from ..utils.timing import monotonic
from .gestures import BUILTIN_NAMES, classify, GestureStabilizer, load_samples, save_samples
from .gesture_learning import GestureSampler


BUILTINS = BUILTIN_NAMES


def draw_gesture(canvas, frame, match, image_size):
    """Draw in the coordinates of the letterboxed, mirrored preview."""
    canvas.delete('gesture')
    points = getattr(frame, 'image_landmarks', None)
    if points is None or image_size is None:
        return
    width, height = image_size
    left = (canvas.winfo_width() - width) / 2
    top = (canvas.winfo_height() - height) / 2
    xs = [left + min(1, max(0, p[0])) * width for p in points]
    ys = [top + min(1, max(0, p[1])) * height for p in points]
    x1, x2 = max(left, min(xs) - 8), min(left + width, max(xs) + 8)
    y1, y2 = max(top, min(ys) - 8), min(top + height, max(ys) + 8)
    color = '#35e4b0' if match else '#a6bbcd'
    canvas.create_rectangle(x1, y1, x2, y2, outline=color, width=2, tags='gesture')
    label = match.label if match else 'Unknown'
    text = canvas.create_text(x1 + 4, max(top + 4, y1 - 24), anchor='nw', text=label,
                              fill=color, font=('Segoe UI', 13, 'bold'),
                              width=max(1, width - 8), tags='gesture')
    box = canvas.bbox(text)
    if box:
        overflow = box[2] - (left + width - 3)
        if overflow > 0:
            canvas.move(text, -min(overflow, box[0] - left), 0)
        box = canvas.bbox(text)
        background = canvas.create_rectangle(box[0] - 3, box[1] - 2, box[2] + 3, box[3] + 2,
                                             fill='#14243b', outline='', tags='gesture')
        canvas.tag_lower(background, text)


class GesturePage(ttk.Frame):
    def __init__(self, parent, owner):
        super().__init__(parent)
        self.owner = owner
        self.samples = []
        self.load_error = None
        self.sampler = None
        self.stabilizer = GestureStabilizer()
        self.match = None
        self.sequence = None
        self._image = None
        self._image_size = None
        self._image_sequence = None
        self.name = tk.StringVar(self, 'Rock')
        self.status = tk.StringVar(self, 'Choose a gesture name and hold it steady for 3 seconds. Record additional samples from different angles.')
        self.result = tk.StringVar(self, 'Gesture: Unknown')
        p = owner.px
        ttk.Label(self, text='Camera gesture learning', style='CardTitle.TLabel').pack(anchor='w', pady=p(6))
        ttk.Label(self, text='Common gestures such as Rock, Paper, and Scissors are built in; custom names are also supported.\nOnly hand landmarks are captured. No robot connection is needed; recognition is for display only.',
                  wraplength=p(760)).pack(anchor='w')
        form = ttk.Frame(self)
        form.pack(fill='x', pady=p(8))
        ttk.Label(form, text='Gesture name').pack(side='left')
        self.names = ttk.Combobox(form, textvariable=self.name, values=BUILTINS, width=20)
        self.names.pack(side='left', padx=p(6))
        self.capture_button = ttk.Button(form, text='Learn gesture (3 s)', command=self.capture)
        self.capture_button.pack(side='left')
        self.cancel_button = ttk.Button(form, text='Cancel', command=self.cancel)
        self.cancel_button.pack(side='left', padx=p(6))
        ttk.Label(self, textvariable=self.result).pack(anchor='w')
        self.canvas = tk.Canvas(self, width=p(380), height=p(220), background='#14243b', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True, pady=p(8))
        ttk.Label(self, textvariable=self.status, wraplength=p(760)).pack(anchor='w')
        saved = ttk.Frame(self)
        saved.pack(fill='x', pady=p(8))
        self.records = ttk.Treeview(saved, columns=('name', 'side'), show='headings', height=3, selectmode='browse')
        self.records.heading('name', text='Learned samples (multiple samples per name)')
        self.records.heading('side', text='Hand side')
        self.records.column('side', width=p(80), stretch=False)
        self.records.pack(side='left', fill='x', expand=True)
        scroll = ttk.Scrollbar(saved, command=self.records.yview)
        self.records.configure(yscrollcommand=scroll.set)
        scroll.pack(side='left', fill='y')
        self.delete_button = ttk.Button(saved, text='Delete selected sample', command=self.delete)
        self.delete_button.pack(side='left', padx=p(6))
        ttk.Label(self, text='Unclear or ambiguous gestures appear as Unknown; results require a stable gesture.\nGesture features are saved automatically; camera photos are not stored.',
                  wraplength=p(760)).pack(anchor='w')
        self.reload_samples()

    def reload_samples(self):
        try:
            self.samples = load_samples(self.owner.settings_path)
            self.load_error = None
        except Exception as exc:
            self.samples = []
            self.load_error = f'Failed to read gesture samples: {exc}'
            self.status.set(self.load_error)
        self.refresh_records()
        self.reset()

    def refresh_records(self):
        self.records.delete(*self.records.get_children())
        for i, sample in enumerate(self.samples):
            self.records.insert('', 'end', iid=str(i), values=(sample['name'], sample['side']))
        self.names.configure(values=tuple(dict.fromkeys((*BUILTINS, *(s['name'] for s in self.samples)))))

    def reset(self):
        self.stabilizer = GestureStabilizer()
        self.sequence = None
        self.match = None
        self.result.set('Gesture: Unknown')
        self.canvas.delete('gesture')

    def capture(self):
        try:
            if self.load_error:
                raise ValueError(self.load_error)
            self.sampler = GestureSampler(self.owner.tracker.settings, monotonic(), self.name.get())
            self.status.set('Capturing hand landmarks; hold your gesture steady...')
        except Exception as exc:
            self.status.set(str(exc))

    def cancel(self):
        if self.sampler is not None:
            self.sampler = None
            self.status.set('Gesture learning cancelled')

    def pause(self):
        self.cancel()
        self.reset()
        self._image = self._image_size = self._image_sequence = None
        self.canvas.delete('all')

    def delete(self):
        try:
            if self.load_error or self.sampler is not None:
                return
            selected = self.records.selection()
            if not selected:
                return
            updated = [s for i, s in enumerate(self.samples) if i != int(selected[0])]
            save_samples(self.owner.settings_path, updated)
            self.samples = updated
            self.refresh_records()
            self.reset()
            self.status.set('Selected visual sample deleted')
        except Exception as exc:
            self.status.set(str(exc))

    def tick(self, frame):
        now = monotonic()
        settings = self.owner.tracker.settings
        fresh = (frame is not None and 0 <= now - frame.timestamp <= settings['frame_timeout_s']
                 and frame.confidence >= settings['min_confidence']
                 and getattr(frame, 'world_landmarks', None) is not None)
        if not fresh:
            self.reset()
        elif frame.sequence != self.sequence:
            self.sequence = frame.sequence
            try:
                candidates = [s for s in self.samples if s['side'].lower() == frame.side.lower()]
                raw = classify(frame.world_landmarks, frame.image_landmarks, candidates)
                self.match = self.stabilizer.update(raw, frame.timestamp)
                self.result.set('Gesture: ' + (self.match.label if self.match else 'Unknown'))
            except (ValueError, TypeError):
                self.reset()
        if self.sampler is not None:
            try:
                sample = self.sampler.add(frame, now)
                if sample is not None:
                    updated = self.samples + [sample]
                    save_samples(self.owner.settings_path, updated)
                    self.samples = updated
                    self.sampler = None
                    self.refresh_records()
                    self.reset()
                    self.status.set(f"""{sample['name']} learned. Record another sample from a different angle if needed.""")
                else:
                    self.status.set(f'Hold your gesture steady: {max(0, 3 - (now - self.sampler.started)):.1f} seconds remaining')
            except Exception as exc:
                self.sampler = None
                self.status.set(f'Learning was not saved: {exc}')
        busy = self.sampler is not None
        self.capture_button.configure(state='disabled' if busy or self.load_error else 'normal')
        self.names.configure(state='disabled' if busy else 'normal')
        self.cancel_button.configure(state='normal' if busy else 'disabled')
        self.delete_button.configure(state='disabled' if busy or self.load_error else 'normal')
        if self.owner.notebook.select() != str(self):
            return
        if frame is not None and frame.rgb is not None and frame.sequence != self._image_sequence:
            try:
                from PIL import Image, ImageTk
                image = Image.fromarray(frame.rgb)
                image.thumbnail((max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height())))
                self._image = ImageTk.PhotoImage(image, master=self)
                self._image_size = image.size
                self.canvas.delete('all')
                self.canvas.create_image(self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2, image=self._image)
                self._image_sequence = frame.sequence
            except Exception as exc:
                self.status.set(f'Preview failed: {exc}')
        if fresh and frame.sequence == self._image_sequence:
            draw_gesture(self.canvas, frame, self.match, self._image_size)
        else:
            self.canvas.delete('gesture')
