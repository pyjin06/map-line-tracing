"""Common 1 ms inputs and, where the input has a clear side, response windows."""

from dataclasses import dataclass
from itertools import groupby

from scenarios import DIRECT_PWM, LEAVE_STRIPE, SCENARIOS, samples

FINISH_CASES = ("false_finish", "wide_false_finish", "straight_lookalike", "finish")
TURN_MASKS = {4: "L", 14: "L", 12: "L", 8: "L", 2: "R", 7: "R", 3: "R", 1: "R"}
SWEEPS = {
    "sweep_inner_left": 4, "sweep_inner_right": 2,
    "sweep_outer_left": 8, "sweep_outer_right": 1,
}


@dataclass(frozen=True)
class Cue:
    start: int
    duration: int
    raw: int

    @property
    def side(self):
        return TURN_MASKS[self.raw]

    @property
    def kind(self):
        return "inner" if self.raw in (2, 4) else "outer"


def cues_for(rows):
    ms = 0
    cues = []
    for raw, group in groupby(rows, key=lambda row: row[0]):
        duration = sum(1 for _ in group)
        if raw in TURN_MASKS:
            cues.append(Cue(ms, duration, raw))
        ms += duration
    return cues


def sensor_rows(segments):
    return [(raw, 0, 0, 0, 0) for ticks, raw in segments for _ in range(ticks)]


def safety_commands():
    """Test explicit coasting and canceled reversals on both motor sides."""
    rows = []
    expected = {}

    def checked_hold(pwm, applied):
        for command in applied:
            expected[len(rows)] = command
            rows.append(pwm)

    for sign in (1, -1):
        original = (sign * 250, -sign * 250)
        opposite = tuple(-pwm for pwm in original)
        for coast_ms in range(13):
            rows.extend([original] * 16)
            checked_hold((0, 0), [(0, 0)] * coast_ms)
            remaining = max(0, 10 - coast_ms)
            checked_hold(opposite, [(0, 0)] * remaining + [opposite] * (16 - remaining))

        for cancel_after_ms in range(1, 10):
            rows.extend([original] * 16)
            checked_hold(opposite, [(0, 0)] * cancel_after_ms)
            checked_hold(original, [original])
            checked_hold(opposite, [(0, 0)] * 10 + [opposite] * 2)

    return rows, expected


def fixtures():
    steering = {name: list(samples(name)) for name in SCENARIOS if name not in FINISH_CASES}
    for name, raw in SWEEPS.items():
        # The center interval restores both outputs before the next pulse.
        pulses = [(ticks, mask) for duration in range(1, 51)
                  for ticks, mask in ((duration, raw), (25, 6))]
        steering[name] = sensor_rows(LEAVE_STRIPE + pulses)

    rapid = [(d, raw) for d, cycles in ((1, 8), (2, 6), (4, 5), (6, 4))
             for _ in range(cycles) for raw in (4, 2)]
    steering["rapid_inner"] = sensor_rows(LEAVE_STRIPE + rapid + [(25, 6)])
    steering["center_then_opposite"] = sensor_rows(
        LEAVE_STRIPE + [(24, 12), (1, 6), (24, 3), (25, 6),
                        (24, 1), (1, 6), (24, 8), (25, 6)]
    )
    s_bend = [(4, 4), (14, 12), (10, 8), (2, 6), (4, 2), (14, 3), (10, 1), (2, 6)]
    steering["s_series"] = sensor_rows(LEAVE_STRIPE + s_bend * 3 + [(32, 6)])

    commands, safety_expected = safety_commands()
    direct = {"direct_pwm": DIRECT_PWM, "direct_safety": commands}
    finish = {name: list(samples(name)) for name in FINISH_CASES}
    return steering, direct, finish, safety_expected
