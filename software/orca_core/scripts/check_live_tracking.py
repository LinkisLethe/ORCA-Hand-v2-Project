"""Guided local camera-only test. Does not connect to a motor or serial port."""
import json
from pathlib import Path
import sys
import time
import tkinter as tk

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from PIL import Image, ImageTk
from orca_core.vision.tracking import load_settings
from orca_core.vision.upstream import create_tracker


def main():
    tracker = create_tracker(load_settings(ROOT / 'vision_teleop.json'), ROOT / 'vision_teleop.json')
    root = tk.Tk()
    root.title('ORCA camera test (no motor commands)')
    heading = tk.Label(root, text='Loading model...', font=('Microsoft YaHei', 18))
    heading.pack()
    preview = tk.Label(root)
    preview.pack()
    status = tk.Label(root, wraplength=680)
    status.pack()
    rows, saved = [], set()
    started, last = None, None
    phases = ['Palm toward the camera; show your entire right hand', 'Back of hand toward the camera; show your entire right hand',
              'Back of hand toward camera; slowly open and close your hand', 'Remove your hand for 5 seconds, then return it to the frame']
    def tick():
        nonlocal started, last
        frame, message = tracker.snapshot()
        status.config(text=message)
        if frame is not None and frame.sequence != last:
            last = frame.sequence
            now = time.perf_counter()
            if started is None:
                started = now
            elapsed = now - started
            phase = min(3, int(elapsed / 15))
            heading.config(text=f'{phases[phase]}({max(0, 15 - elapsed % 15):.0f} seconds left)')
            age = now - frame.timestamp
            rows.append(dict(elapsed=elapsed, phase=phase, valid=frame.targets is not None,
                             age_ms=age * 1000, message=message, targets=frame.targets))
            if frame.rgb is not None:
                im = Image.fromarray(frame.rgb)
                preview.image = ImageTk.PhotoImage(im)
                preview.config(image=preview.image)
                if phase not in saved and elapsed % 15 > 8 and frame.targets:
                    im.save(ROOT / '.cache' / f'live_tracking_phase_{phase}.png')
                    saved.add(phase)
            if elapsed >= 60:
                root.destroy()
                return
        root.after(30, tick)
    try:
        tracker.start()
        root.after(30, tick)
        root.mainloop()
    finally:
        tracker.stop()
        path = ROOT / '.cache/live_tracking_report.json'
        path.write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding='utf-8')
        for phase, label in enumerate(phases):
            sample = [r for r in rows if r['phase'] == phase]
            valid = [r for r in sample if r['valid']]
            print(label, 'valid', len(valid), '/', len(sample),
                  'mean_age_ms', round(sum(r['age_ms'] for r in sample) / max(1, len(sample))), flush=True)
        print(path, flush=True)


if __name__ == '__main__':
    main()
