"""Read-only OS port inventory, independent of the Tk and motor threads."""
import queue
import threading


class SerialPortMonitor:
    def __init__(self, enumerate_ports=None, interval=.5):
        if enumerate_ports is None:
            from serial.tools.list_ports import comports
            enumerate_ports = comports
        self._enumerate = enumerate_ports
        self._interval = interval
        self._stop = threading.Event()
        self._events = queue.Queue()
        self._thread = threading.Thread(target=self._run, daemon=True, name='orca-usb-monitor')
        self._thread.start()

    def _run(self):
        previous = None
        while not self._stop.is_set():
            try:
                ports = frozenset(port.device.upper() for port in self._enumerate())
            except OSError:
                # Inventory failure is not evidence of physical removal.
                pass
            else:
                if ports != previous:
                    self._events.put(ports)
                    previous = ports
            self._stop.wait(self._interval)

    def drain(self):
        events = []
        while True:
            try:
                events.append(self._events.get_nowait())
            except queue.Empty:
                return events

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1)
