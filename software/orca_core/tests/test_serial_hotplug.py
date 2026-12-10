import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from tests.test_launcher import launcher, fake_hand
from tests.test_limit_debug import settings_path
from orca_core.launcher import ConnectionController
from orca_core.serial_hotplug import SerialPortMonitor
from orca_core.vision.ui import VisionPage


class Inventory:
    def __init__(self):
        self.events = []

    def drain(self):
        events, self.events = self.events, []
        return events

    def close(self):
        pass


def inventory(launcher, *ports):
    if launcher._port_monitor is None:
        launcher._port_monitor = Inventory()
    launcher._port_monitor.events.append(frozenset(ports))
    launcher._poll_hotplug()


def run_scheduled_connection(launcher):
    assert launcher._auto_connect_after is not None
    launcher.root.after_cancel(launcher._auto_connect_after)
    launcher._auto_connect()
    launcher.controller._connect_thread.join(3)
    launcher._poll()
    assert launcher.controller.snapshot()[0] == 'connected'


def test_repeated_unplug_replug_reconnects_with_changed_com_port(launcher):
    launcher._hotplug_waiting = True
    inventory(launcher)
    hands = []
    for port in ('COM3', 'COM8', 'COM3'):
        hand = fake_hand()
        hand.motor_client.port_name = port
        hands.append(hand)
        launcher.controller.factory = Mock(return_value=hand)
        inventory(launcher, port)
        run_scheduled_connection(launcher)
        # Unplug cannot acknowledge torque release, but the old client closes.
        hand.disconnect.return_value = (False, 'cable absent / port closed')
        inventory(launcher)
        launcher.controller._disconnect_thread.join(3)
        assert launcher.controller.snapshot()[2] is None
        assert launcher.controller.can_retry_connection()
        hand.disconnect.assert_called_once()
    assert len({id(h) for h in hands}) == 3


def test_manual_disconnect_waits_for_next_physical_insertion(launcher):
    hand = fake_hand()
    hand.motor_client.port_name = 'COM3'
    launcher.controller.hand, launcher.controller.state = hand, 'connected'
    inventory(launcher, 'COM3')
    launcher.disconnect()
    launcher.controller._disconnect_thread.join(3)
    launcher._poll_hotplug()
    assert launcher._auto_connect_after is None
    inventory(launcher)
    inventory(launcher, 'COM3')
    assert launcher._auto_connect_after is not None


def test_usb_removal_cancels_pose_recovery_even_when_hand_is_owned_by_worker(launcher):
    launcher.controller.connection_port = 'COM3'
    launcher.controller.state = 'recovering'
    launcher.controller.hand = None
    inventory(launcher, 'COM3')
    inventory(launcher)
    assert launcher.controller._recovery_cancel.is_set()
    assert launcher.controller.snapshot()[0] == 'disconnecting'


def test_retryable_connection_failure_does_not_stop_after_five_attempts(launcher):
    launcher._serial_ports = frozenset({'COM3'})
    launcher.controller.state = 'error'
    launcher.controller._connect_retryable = True
    launcher._auto_connect_attempts = 8
    launcher._auto_connect_active = launcher._pending_connection = True
    launcher._poll()
    assert launcher._auto_connect_after is not None


def test_removal_before_recovery_publishes_its_port_is_detected_on_next_poll(launcher):
    inventory(launcher)
    launcher.controller.connection_port = 'COM3'
    launcher.controller.state = 'recovering'
    launcher._poll_hotplug()  # No new inventory event is required.
    assert launcher.controller._recovery_cancel.is_set()
    assert launcher.controller.snapshot()[0] == 'disconnecting'


def test_nontransport_fault_is_not_retried_on_unrelated_usb_insertion(launcher):
    launcher.controller.state = 'error'
    launcher.controller._connect_retryable = False
    inventory(launcher)
    inventory(launcher, 'COM8')
    assert launcher._auto_connect_after is None


def test_reconnect_waits_until_old_client_cleanup_finishes():
    entered, release = threading.Event(), threading.Event()
    hand = fake_hand()
    def disconnect():
        entered.set()
        assert release.wait(3)
        return True, 'closed'
    hand.disconnect.side_effect = disconnect
    controller = ConnectionController(Mock(return_value=fake_hand()))
    controller.hand, controller.state = hand, 'connected'
    try:
        controller.disconnect(device_removed=True)
        assert entered.wait(1)
        assert not controller.connect('')
        controller.factory.assert_not_called()
    finally:
        release.set()
        controller.close()


def test_inventory_error_does_not_emit_a_fake_removal():
    monitor = SerialPortMonitor.__new__(SerialPortMonitor)
    import queue
    monitor._events = queue.Queue()
    monitor._interval = 0
    done = [False]
    samples = iter([[SimpleNamespace(device='com3')], OSError('busy'), [], [SimpleNamespace(device='COM8')]])
    def enumerate_ports():
        sample = next(samples)
        if isinstance(sample, Exception):
            raise sample
        if sample and sample[0].device == 'COM8':
            done[0] = True
        return sample
    monitor._enumerate = enumerate_ports
    monitor._stop = SimpleNamespace(is_set=lambda: done[0], wait=lambda delay: None)
    monitor._run()
    assert monitor.drain() == [frozenset({'COM3'}), frozenset(), frozenset({'COM8'})]


@pytest.mark.parametrize('alive', [False, True])
def test_unplug_retires_follow_worker_only_after_it_has_stopped(alive):
    worker = SimpleNamespace(close=Mock(side_effect=RuntimeError('cable removed')),
                             _thread=SimpleNamespace(is_alive=lambda: alive), fault=None)
    page = SimpleNamespace(pause=Mock(), follower=worker, _follow_fault=None, follow_status=Mock())
    if alive:
        with pytest.raises(RuntimeError, match='cable removed'):
            VisionPage.release_hand(page, device_removed=True)
        assert page.follower is worker
    else:
        VisionPage.release_hand(page, device_removed=True)
        assert page.follower is None
    assert page._follow_fault == 'cable removed'
