"""Direction-change settling uses synthetic feedback, never motor hardware."""
import pytest

from orca_core.legacy_control import LegacyLimits
from orca_core.vision.reversal import ReversalGate


def test_first_start_and_continued_direction_need_no_delay():
    gate = ReversalGate()
    assert gate.ready('index_pip', -1, 1, False, 350, 0)
    assert gate.ready('index_pip', -1, -1, True, 349, 0.01)


def test_residual_motion_requires_a_new_stationary_window():
    gate = ReversalGate()
    assert not gate.ready('ring_pip', -1, 1, True, 349, 0)
    assert not gate.ready('ring_pip', -1, 1, True, 353, 0.02)
    assert not gate.ready('ring_pip', -1, 1, True, 354, 0.10)
    assert gate.ready('ring_pip', -1, 1, True, 353, 0.13)


def test_slow_sliding_cannot_pass_by_using_small_per_frame_deltas():
    gate = ReversalGate()
    for i in range(15):
        assert not gate.ready('index_mcp', 1, -1, True, 300 + i, i * 0.025)
    # The last reset was at count 312, time .3; no further drift now.
    assert gate.ready('index_mcp', 1, -1, True, 314, .41)


def test_request_back_in_original_direction_cancels_reversal_wait():
    gate = ReversalGate()
    assert not gate.ready('index_pip', -1, 1, True, 350, 0)
    assert gate.ready('index_pip', 1, 1, True, 351, .05)
    assert not gate.ready('index_pip', -1, 1, True, 352, .2)
    assert not gate.ready('index_pip', -1, 1, True, 352, .25)
    assert gate.ready('index_pip', -1, 1, True, 352, .31)


def test_reverse_after_deadband_stop_still_waits_and_reset_discards_old_window():
    gate = ReversalGate()
    # The caller keeps has_started=True when an earlier command reached its
    # target; there need not be an active nonzero command right now.
    assert not gate.ready('thumb_cmc', 1, -1, True, 700, 0)
    gate.reset('thumb_cmc')
    assert not gate.ready('thumb_cmc', 1, -1, True, 700, .2)
    assert gate.ready('thumb_cmc', 1, -1, True, 701, .31)


def test_wrapped_raw_counts_use_the_continuous_confirmed_arc_coordinate():
    gate = ReversalGate()
    arc = (3900, 500)
    for counts, now in ((4095, 0), (0, .05)):
        offset = LegacyLimits.position_offset(counts, arc)
        assert not gate.ready('middle_pip', -1, 1, True, offset, now)
    offset = LegacyLimits.position_offset(1, arc)
    assert gate.ready('middle_pip', -1, 1, True, offset, .11)


def test_joint_windows_are_independent():
    gate = ReversalGate()
    assert not gate.ready('a', -1, 1, True, 100, 0)
    assert not gate.ready('b', -1, 1, True, 200, .05)
    assert gate.ready('a', -1, 1, True, 100, .11)
    assert not gate.ready('b', -1, 1, True, 201, .11)


@pytest.mark.parametrize('offset,now', [(float('nan'), 0), (100, float('inf'))])
def test_invalid_feedback_or_time_cannot_allow_motion(offset, now):
    with pytest.raises(ValueError, match='finite'):
        ReversalGate().ready('a', -1, 1, True, offset, now)
