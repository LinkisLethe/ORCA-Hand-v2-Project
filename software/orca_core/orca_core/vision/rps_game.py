"""Rock-paper-scissors rounds, independent of camera, UI and motor control.

The robot commits to a random choice before observing the player's gesture.
The caller supplies stable camera labels and confirms successful pose execution;
only that confirmation scores a round.
"""
import math
import secrets


CHOICES = ('Rock', 'Paper', 'Scissors')
COUNTDOWN_SECONDS = 3.0
CAPTURE_SECONDS = 5.0
MAX_OBSERVATION_AGE = 0.5
_ACTIVE = frozenset(('countdown', 'waiting', 'moving'))
_BEATS = {'Rock': 'Scissors', 'Paper': 'Rock', 'Scissors': 'Paper'}


def winner(player, robot):
    """Return ``player``, ``robot`` or ``draw`` for two canonical labels."""
    if player not in CHOICES or robot not in CHOICES:
        raise ValueError('只支持 Rock、Paper 和 Scissors')
    if player == robot:
        return 'draw'
    return 'player' if _BEATS[player] == robot else 'robot'


def _valid_time(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class RPSGame:
    """One-shot round state machine; time is injected for deterministic tests."""
    countdown_seconds = COUNTDOWN_SECONDS
    capture_seconds = CAPTURE_SECONDS

    def __init__(self, choose=None):
        self._choose = choose if choose is not None else secrets.choice
        self.phase = 'idle'
        self.robot = self.human = self.outcome = None
        self.started = self.reveal_at = self.deadline = None
        self._move_sent = self._move_done = False
        self.message = '点击“开始一局”，倒计时结束后对着镜头亮出你的手势。'
        self.scores = {'player': 0, 'robot': 0, 'draw': 0}

    def start(self, now):
        if self.phase in _ACTIVE:
            raise ValueError('请先完成或停止当前对局')
        if not _valid_time(now):
            raise ValueError('对局开始时间无效')
        # Commit before any human observation, including when motion starts early.
        robot = self._choose(CHOICES)
        if robot not in CHOICES:
            raise ValueError('灵巧手出招无效')
        self.robot = robot
        self._move_sent = self._move_done = False
        self.human = self.outcome = None
        self.started = now
        self.reveal_at = now + self.countdown_seconds
        self.deadline = self.reveal_at + self.capture_seconds
        self.phase = 'countdown'
        self.message = '准备出拳…'

    def take_robot_move(self, now):
        """Dispatch the committed random move once, independently of the camera."""
        if (self.phase not in ('countdown', 'waiting') or self._move_sent or not _valid_time(now)
                or not self.reveal_at - 1 <= now < self.deadline):
            return None
        self._move_sent = True
        return self.robot

    def update(self, now, label=None, observed_at=None):
        """Return the robot's move once, when a stable fresh gesture is locked.

        The caller only supplies labels already stabilized across camera frames.
        Labels observed during the countdown never count, even if delivered late.
        """
        if self.phase not in ('countdown', 'waiting'):
            return None
        if not _valid_time(now):
            self.cancel('对局计时无效，请重新开始')
            return None
        if now < self.reveal_at:
            return None
        if now >= self.deadline:
            self.cancel('未在规定时间内识别到稳定的石头、剪刀或布，本局不计分。')
            return None
        self.phase = 'waiting'
        self.message = '请亮出石头、剪刀或布，保持手别晃。'
        if (label not in CHOICES or not _valid_time(observed_at)
                or observed_at < self.reveal_at
                or not 0 <= now - observed_at <= MAX_OBSERVATION_AGE):
            return None
        self.human = label
        self.phase = 'moving'
        self.message = '看清了！机械手正在出招…'
        if self._move_done:
            self.complete(True)
        return self.robot

    def complete(self, success, message=''):
        """Score only a completed physical move, and never score it twice."""
        if self.phase not in _ACTIVE:
            return None
        if self.phase != 'moving' and not self._move_sent:
            return None
        if success is not True:
            self.cancel(message or '灵巧手未完成出招，本局不计分。')
            return None
        self._move_done = True
        if self.human is None:
            return None
        self.outcome = winner(self.human, self.robot)
        self.scores[self.outcome] += 1
        self.phase = 'result'
        self.message = message or {'player': '你赢了！', 'robot': '灵巧手赢了！', 'draw': '平局！'}[self.outcome]
        return self.outcome

    def cancel(self, message=''):
        # Stopping after a finished result must not rewrite the already-scored
        # outcome. Cancelling an unfinished round never modifies the scores.
        if self.phase == 'result':
            return
        self.phase = 'cancelled'
        self.outcome = None
        self.message = message or '本局已停止，不计分。'

    def reset_scores(self):
        for key in self.scores:
            self.scores[key] = 0
