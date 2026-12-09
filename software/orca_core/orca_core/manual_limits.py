"""Circular manual limits selected by observed positive movement direction."""
from dataclasses import dataclass
import json
from pathlib import Path


ENDPOINT_MARGIN_COUNTS = 20


def direction_path(hand):
    return Path(hand.config.calibration_path).with_name('manual_directions.json')


def read_directions(hand):
    path = direction_path(hand)
    return json.loads(path.read_text(encoding='utf-8')) if path.exists() else {}


@dataclass(frozen=True)
class ManualArc:
    endpoints: tuple
    positive: str | None = None
    margin: int = ENDPOINT_MARGIN_COUNTS

    @property
    def start_and_span(self):
        if self.positive is None:
            return None
        positive = next(count for name, count in self.endpoints if name == self.positive)
        negative = next(count for name, count in self.endpoints if name != self.positive)
        return negative, (positive - negative) % 4096

    def contains(self, count, tolerance=0):
        arc = self.start_and_span
        if arc is None:
            return True
        start, span = arc
        offset = (count - start) % 4096
        return offset <= span + tolerance or offset >= 4096 - tolerance

    def distance(self, count, sign):
        arc = self.start_and_span
        if arc is None:
            # A single-step direction probe must not cross either known stop.
            # This does not persist or infer which physical arc is correct.
            return min(((endpoint - count) * sign) % 4096 for _, endpoint in self.endpoints)
        start, span = arc
        offset = (count - start) % 4096
        return span - offset if sign > 0 else offset

    def allows(self, origin, target, tolerance=0):
        if not self.contains(origin, tolerance) or not self.contains(target % 4096, tolerance):
            return False
        delta = (target - origin + 2048) % 4096 - 2048
        if abs(delta) <= tolerance:
            return True
        distance = self.distance(origin, 1 if delta > 0 else -1)
        return abs(delta) <= distance - self.margin + tolerance


def arc_for(hand, motor, endpoints):
    points = tuple((point['direction'], int(point['position_counts'])) for point in endpoints.values())
    if len(points) != 2 or len({name for name, _ in points}) != 2:
        raise ValueError(f'Motor {motor}: two distinct endpoint directions are required')
    entry = read_directions(hand).get(str(motor))
    positive = None
    if entry and entry.get('endpoints') == {name: count for name, count in points}:
        positive = entry.get('positive_direction')
        if positive not in {name for name, _ in points}:
            raise ValueError(f'Motor {motor}: invalid saved movement direction')
    return ManualArc(points, positive)


def confirm_direction(hand, motor, endpoints, positive):
    points = {point['direction']: int(point['position_counts']) for point in endpoints.values()}
    if len(points) != 2 or positive not in points:
        raise ValueError('Choose the actual movement direction observed with the right arrow')
    data = read_directions(hand)
    data[str(motor)] = dict(positive_direction=positive, endpoints=points)
    path = direction_path(hand)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(data, indent=2) + '\n', encoding='utf-8')
    temporary.replace(path)
