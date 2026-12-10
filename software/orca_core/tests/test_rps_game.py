"""Fair choices, capture windows and exactly-once scoring without hardware."""
from unittest.mock import Mock

import pytest

from orca_core.vision.rps_game import CHOICES, RPSGame, winner


@pytest.mark.parametrize(('player', 'robot', 'result'), [
    ('Rock', 'Rock', 'draw'), ('Rock', 'Paper', 'robot'), ('Rock', 'Scissors', 'player'),
    ('Paper', 'Rock', 'player'), ('Paper', 'Paper', 'draw'), ('Paper', 'Scissors', 'robot'),
    ('Scissors', 'Rock', 'robot'), ('Scissors', 'Paper', 'player'), ('Scissors', 'Scissors', 'draw'),
])
def test_all_outcomes(player, robot, result):
    assert winner(player, robot) == result


def test_robot_commits_before_observation_and_issues_one_move():
    choose = Mock(return_value='Scissors')
    game = RPSGame(choose)
    game.start(100)
    choose.assert_called_once_with(CHOICES)
    assert game.robot == 'Scissors' and game.human is None
    assert game.phase == 'countdown'
    assert game.update(102, 'Paper', 102) is None
    assert game.update(103.2, 'Rock', 103.1) == 'Scissors'
    assert game.phase == 'moving' and game.human == 'Rock'
    assert game.update(103.3, 'Paper', 103.3) is None
    assert game.human == 'Rock' and game.robot == 'Scissors'
    assert game.scores == dict(player=0, robot=0, draw=0)
    assert game.complete(True) == 'player'
    assert game.phase == 'result' and game.outcome == 'player'
    assert game.complete(True) is None
    assert game.update(105, 'Paper', 105) is None
    assert game.scores == dict(player=1, robot=0, draw=0)
    choose.assert_called_once()


@pytest.mark.parametrize(('now', 'label', 'observed_at'), [
    (102.9, 'Rock', 102.9),  # Countdown.
    (103.2, 'Rock', 102.9),  # Late delivery of a countdown frame.
    (104, 'Paper', 103.49),  # Stale.
    (104, 'Scissors', 104.01),  # Future capture time.
    (104, 'Rock', None), (104, 'Rock', float('nan')),
    (104, 'Point', 104), (104, 'Unknown', 104), (104, None, 104),
    (104, 'rock', 104),  # Caller must supply the canonical classifier label.
])
def test_invalid_observations_do_not_lock_or_score(now, label, observed_at):
    game = RPSGame(lambda _: 'Paper')
    game.start(100)
    assert game.update(now, label, observed_at) is None
    assert game.human is None
    assert game.phase in ('countdown', 'waiting')
    assert not any(game.scores.values())
    assert game.complete(True) is None


def test_countdown_transition_requires_post_countdown_frame():
    game = RPSGame(lambda _: 'Rock')
    game.start(20)
    assert game.update(23) is None
    assert game.phase == 'waiting'
    assert game.update(23, 'Paper', 23) == 'Rock'


def test_timeout_cannot_accept_old_or_late_result():
    game = RPSGame(lambda _: 'Rock')
    game.start(10)
    assert game.reveal_at == 13 and game.deadline == 18
    assert game.update(18, 'Paper', 17.9) is None
    assert game.phase == 'cancelled' and game.human is None
    assert game.update(18.1, 'Paper', 18.1) is None
    assert game.complete(True) is None
    assert not any(game.scores.values())


@pytest.mark.parametrize('phase', ['countdown', 'waiting', 'moving'])
def test_cancellation_and_restart_have_no_late_scoring(phase):
    choose = Mock(side_effect=['Rock', 'Scissors'])
    game = RPSGame(choose)
    game.start(0)
    if phase in ('waiting', 'moving'):
        game.update(3)
    if phase == 'moving':
        game.update(3.1, 'Paper', 3.1)
    game.cancel('User stopped')
    assert game.phase == 'cancelled' and game.message == 'User stopped'
    assert game.complete(True) is None
    assert not any(game.scores.values())
    game.start(10)
    assert game.phase == 'countdown' and game.human is None
    assert game.robot == 'Scissors'
    assert choose.call_count == 2


@pytest.mark.parametrize('phase', ['countdown', 'waiting', 'moving'])
def test_restart_active_round_rejected_before_new_random_choice(phase):
    choose = Mock(return_value='Rock')
    game = RPSGame(choose)
    game.start(0)
    if phase in ('waiting', 'moving'):
        game.update(3)
    if phase == 'moving':
        game.update(3.1, 'Paper', 3.1)
    with pytest.raises(ValueError, match='current round'):
        game.start(4)
    assert game.phase == phase
    choose.assert_called_once()


def test_failed_motion_and_late_success_never_count():
    game = RPSGame(lambda _: 'Scissors')
    game.start(0)
    game.update(3.2, 'Rock', 3.2)
    assert game.complete(False, 'Motor did not reach target') is None
    assert game.phase == 'cancelled' and game.message == 'Motor did not reach target'
    assert game.complete(True) is None
    assert not any(game.scores.values())


def test_scores_accumulate_across_rounds_and_reset_independently():
    game = RPSGame(lambda _: 'Rock')
    for start, label in [(0, 'Paper'), (10, 'Scissors'), (20, 'Rock')]:
        game.start(start)
        game.update(start + 3.1, label, start + 3.1)
        game.complete(True)
    assert game.scores == dict(player=1, robot=1, draw=1)
    game.cancel()  # A finished result is retained when stopping/leaving.
    assert game.phase == 'result' and game.outcome == 'draw'
    game.reset_scores()
    assert game.scores == dict(player=0, robot=0, draw=0)
    assert game.complete(True) is None


def test_invalid_clock_or_choice_cannot_start_or_complete_round():
    game = RPSGame(lambda _: 'Unknown')
    with pytest.raises(ValueError, match='Invalid robot move'):
        game.start(0)
    assert game.phase == 'idle'
    game = RPSGame(lambda _: 'Rock')
    for bad in (float('nan'), float('inf'), None, True):
        with pytest.raises(ValueError, match='Invalid round start time'):
            game.start(bad)
    game.start(0)
    assert game.update(float('nan')) is None
    assert game.phase == 'cancelled'
    assert not any(game.scores.values())


@pytest.mark.parametrize('robot', CHOICES)
@pytest.mark.parametrize('human', CHOICES)
@pytest.mark.parametrize('robot_finishes_first', [False, True])
def test_early_random_throw_and_player_capture_are_independent(robot, human, robot_finishes_first):
    choose = Mock(return_value=robot)
    game = RPSGame(choose)
    game.start(100)
    assert game.take_robot_move(101.9) is None
    assert game.take_robot_move(102) == robot
    assert game.human is None
    assert game.take_robot_move(102.1) is None
    if robot_finishes_first:
        assert game.complete(True) is None
        assert game.complete(True) is None
        assert sum(game.scores.values()) == 0
    assert game.update(102.5, human, 102.5) is None
    assert game.human is None
    assert game.update(103.3, human, 103.3) == robot
    if not robot_finishes_first:
        assert sum(game.scores.values()) == 0
        game.complete(True)
    assert game.outcome == winner(human, robot)
    assert game.scores[game.outcome] == 1 and sum(game.scores.values()) == 1
    game.complete(True)
    assert sum(game.scores.values()) == 1
    choose.assert_called_once_with(CHOICES)
