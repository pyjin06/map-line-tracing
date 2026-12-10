"""Labeled, open-loop IR fixtures. Durations are evidence coverage, not track timings."""

from dataclasses import dataclass, field

PHASES = ("DEPART", "BOTTOM_LEFTS", "LOWER_U", "LOWER_EXIT", "MID_STRAIGHT",
          "UPPER_ENTRY", "UPPER_U", "TOP_LEFTS", "HOME_STRAIGHT", "SENSOR_ONLY")
U_STAGES = ("NONE", "ENTRY", "TURN", "REACQUIRE", "EXIT")
FAULTS = ("OK", "CONFLICT", "NO_LINE", "STALLED")


@dataclass
class Fixture:
    rows: list = field(default_factory=list)
    spans: list = field(default_factory=list)
    scale: float = 1.0

    def add(self, label, duration, ir, side=0, checkpoint=""):
        start = len(self.rows)
        self.rows.extend([(ir, 0, 0, 0, 0)] * max(1, round(duration * self.scale)))
        self.spans.append((label, start, len(self.rows), side, checkpoint))
        return self

    def find(self, label):
        return next((start, end) for name, start, end, _, _ in self.spans if name == label)


def full_course(scale=1.0, variant="normal"):
    f = Fixture(scale=scale)
    f.add("departure_stripe", 24, 15)
    f.add("start_straight", 155, 6)
    f.add("instant_left", 2, 12)
    f.add("straight_after_blip", 38, 6, checkpoint="DEPART")
    f.add("bottom_left", 39, 12, -1, "BOTTOM_LEFTS")
    f.add("bottom_between", 24, 6)
    f.add("bottom_left_again", 37, 8, -1, "BOTTOM_LEFTS")
    f.add("lower_approach", 27, 6)
    if variant == "wrong_order":
        # An earlier unexpected right is handled in the separate conflict fixture.
        f.add("missing_lower", 100, 0, checkpoint="SENSOR_ONLY")
    else:
        f.add("lower_entry", 18, 2, 1)
        f.add("lower_right", 53, 3, 1, "LOWER_U")
        f.add("lower_split", 9, 10, 1)
        f.add("lower_right_again", 33, 1, 1)
        f.add("lower_center", 36, 6)
        f.add("lower_left_exit", 36, 12, -1, "LOWER_EXIT")
        f.add("middle_straight", 120, 6, checkpoint="MID_STRAIGHT")
    if variant != "missed_upper_entry":
        f.add("upper_left_shoulder", 40, 12, -1, "UPPER_ENTRY" if variant != "wrong_order" else "")
    f.add("upper_approach", 28, 6)
    f.add("upper_entry", 18, 2, 1)
    f.add("upper_right", 54, 3, 1,
          "SENSOR_ONLY" if variant in ("wrong_order", "missed_upper_entry") else "UPPER_U")
    f.add("upper_center_blip", 1, 6)
    f.add("upper_neighbor", 2, 13, 1)
    f.add("upper_split_9", 3, 9, 1)
    f.add("upper_split_5", 3, 5, 1)
    f.add("upper_split_10", 3, 10, 1)
    f.add("upper_gap", 100 if variant == "long_gap" else 4, 0, 1,
          "SENSOR_ONLY" if variant == "long_gap" else "")
    f.add("upper_right_return", 36, 1, 1)
    if variant == "short_black":
        f.add("upper_false_black", 1, 15)
        f.add("upper_right_after_black", 24, 3, 1)
    if variant == "lookalike":
        f.add("upper_false_approach", 100, 6)
        f.add("upper_false_black", 15, 15)
    f.add("upper_center", 8 if variant == "quick_exit" else 35, 6)
    f.add("top_left", 37, 8, -1, "TOP_LEFTS" if variant not in
          ("wrong_order", "missed_upper_entry", "long_gap") else "")
    f.add("top_short_straight", 28, 6)
    f.add("top_left_again", 35, 12, -1)
    f.add("home", 152, 6, checkpoint="SENSOR_ONLY" if variant in
          ("wrong_order", "missed_upper_entry", "long_gap") else "HOME_STRAIGHT")
    f.add("finish_stripe", 14, 15)
    f.add("after_finish", 30, 6)
    return f


def course_fixtures():
    normal = full_course()
    encoder_bad = Fixture(
        rows=[(raw, (idx * 4001) & 65535, (idx * 917) & 65535,
               65535 if idx % 2 else 1, 0) for idx, (raw, *_) in enumerate(normal.rows)],
        spans=normal.spans,
    )
    return {
        "normal": normal, "faster": full_course(.68), "slower": full_course(1.65),
        "quick_exit": full_course(variant="quick_exit"),
        "long_gap": full_course(variant="long_gap"),
        "incidental_black": full_course(variant="short_black"),
        "upper_lookalike": full_course(variant="lookalike"),
        "missed_lower": full_course(variant="wrong_order"),
        "missed_upper_entry": full_course(variant="missed_upper_entry"),
        "wrong_first_turn": Fixture().add("depart", 190, 6).add("unexpected_right", 40, 3, 1, "SENSOR_ONLY")
            .add("return_to_sensor", 80, 12, -1, "SENSOR_ONLY").add("center", 100, 6)
            .add("finish_stripe", 14, 15),
        "stalled_phase": Fixture().add("depart_no_landmark", 4825, 6, checkpoint="SENSOR_ONLY"),
        "unrecognized_finish": Fixture().add("depart", 210, 6).add("finish_stripe", 14, 15),
        "encoder_bad": encoder_bad,
    }
