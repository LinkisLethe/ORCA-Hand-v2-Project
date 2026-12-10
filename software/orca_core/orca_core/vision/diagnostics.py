"""Bounded asynchronous motion diagnostics; disk I/O never blocks control."""
import json
import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path
import queue
import threading

from ..commissioning import write_json_atomic


class FollowDiagnostics:
    def __init__(self, path):
        self.path = Path(path)
        self._queue = queue.Queue(maxsize=32)
        self._closed = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name='follow-diagnostics')
        self._thread.start()

    def submit(self, record):
        if self._closed.is_set():
            return
        try:
            self._queue.put_nowait(record)
        except queue.Full:
            try:
                self._queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self._queue.put_nowait(record)
            except queue.Full:
                pass

    def _run(self):
        handler = None
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            handler = RotatingFileHandler(self.path.with_name('vision_follow_history.jsonl'),
                                          maxBytes=5_000_000, backupCount=1, encoding='utf-8', delay=True)
            while not self._closed.is_set() or not self._queue.empty():
                try:
                    record = self._queue.get(timeout=.1)
                except queue.Empty:
                    continue
                try:
                    payload = json.dumps(record, ensure_ascii=False, allow_nan=False)
                    handler.emit(logging.LogRecord('follow', logging.INFO, '', 0, payload, (), None))
                    write_json_atomic(self.path, record)
                except (OSError, ValueError):
                    pass
        except OSError:
            pass
        finally:
            if handler is not None:
                handler.close()

    def close(self):
        self._closed.set()
        self._thread.join(timeout=2)
