"""Short clicks survive key-up without queuing motion after a stop."""
import threading
import time

import pytest

from orca_core.joint_jog import JogWorker
from orca_core.utils.timing import monotonic
from tests.test_vision import hand, settings


def wait_until(predicate, timeout=2):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.005)
    assert predicate()


@pytest.fixture
def worker(hand, settings):
    value = JogWorker(hand, settings, ['index_mcp'])
    wait_until(lambda: value.snapshot()[1])
    # A reentrant lock lets tests group public input calls before the worker
    # can observe them, reproducing a click between two control-loop ticks.
    value._lock = threading.RLock()
    yield value
    value.close()


@pytest.mark.parametrize('direction,target', [(1, 21), (-1, 19)])
def test_fast_click_executes_one_step_without_cancelling_it_on_release(worker, hand, direction, target):
    with worker._lock:
        worker.press(direction, 5)
        worker.release()
    wait_until(lambda: len(hand.commands) == 1)
    assert hand.commands == [{'index_mcp': target}]
    time.sleep(0.1)
    assert len(hand.commands) == 1


def test_unprocessed_clicks_coalesce_instead_of_replaying_a_backlog(worker, hand):
    with worker._lock:
        for _ in range(20):
            worker.press(1, 5)
            worker.release()
        worker.press(-1, 5)
        worker.release()
    wait_until(lambda: len(hand.commands) == 1)
    assert hand.commands == [{'index_mcp': 19}]
    time.sleep(0.1)
    assert len(hand.commands) == 1


@pytest.mark.parametrize('reason', ['stop', 'heartbeat'])
def test_stop_or_heartbeat_expiry_discards_unprocessed_step(worker, hand, reason):
    with worker._lock:
        worker.press(1, 5)
        worker.release()
        if reason == 'stop':
            worker.stop()
        else:
            worker._heartbeat = monotonic() - 1
    wait_until(lambda: not worker.engaged)
    assert hand.commands == []
    assert worker._pending_step is None
    assert not hand.motor_client._torque_enabled[2]
    worker.heartbeat()
    worker.press(1, 5)
    time.sleep(0.05)
    assert hand.commands == []


def test_close_discards_a_pending_step(worker, hand):
    with worker._lock:
        worker.press(1, 5)
        worker.release()
        worker.stop()  # close begins with this same cancellation
    worker.close()
    assert hand.commands == []
    assert not hand.motor_client._torque_enabled[2]
