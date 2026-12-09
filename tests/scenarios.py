"""Each (duration, IR mask) pair contributes that many 1 ms samples."""

LEAVE_STRIPE = [(24, 15), (176, 6)]

SCENARIOS = {
    "straight": LEAVE_STRIPE + [(120, 6)],
    "deviation": LEAVE_STRIPE + [(1, 4), (20, 6), (1, 2), (30, 6)],
    "corner": LEAVE_STRIPE + [(8, 4), (12, 14), (24, 12), (8, 4), (40, 6)],
    "sharp": LEAVE_STRIPE + [(8, 7), (36, 1), (12, 0), (14, 3), (45, 6)],
    "s_bend": LEAVE_STRIPE + [(12, 12), (24, 8), (5, 6), (12, 3), (24, 1), (40, 6)],
    "adjacent": LEAVE_STRIPE + [(15, 12), (8, 5), (8, 13), (8, 9), (30, 6),
                               (15, 3), (8, 10), (8, 11), (30, 6)],
    "lost": LEAVE_STRIPE + [(35, 0), (25, 6), (20, 12), (75, 0), (8, 4), (50, 6)],
    "false_finish": LEAVE_STRIPE + [(25, 12), (1, 15), (40, 6)],
    "wide_false_finish": LEAVE_STRIPE + [(25, 12), (18, 15), (60, 6)],
    "straight_lookalike": LEAVE_STRIPE + [(5, 15), (50, 6)],
    "finish": LEAVE_STRIPE + [(10, 15), (40, 6)],
    "course_landmarks": LEAVE_STRIPE + [(100, 6), (16, 12), (965, 6),
                                        (16, 3), (4, 6), (5, 9), (45, 6)],
    "relay_deadline": LEAVE_STRIPE + [(5000, 6), (12, 12), (45, 6)],
    "encoder_samples": LEAVE_STRIPE + [(8, 7), (36, 1), (12, 0), (14, 3), (45, 6)],
}

# Each list index is one millisecond. Zero followed by reversal separates the
# two historical safe_side() implementations. The last block tests cancellation.
DIRECT_PWM = (
    [(250, 250)] * 5 + [(-250, 250)] * 15 + [(0, 250)] * 2
    + [(250, 250)] * 15 + [(-250, 250)] + [(250, 250)] * 15
)


def samples(name):
    ms = 0
    left = right = 0
    for duration, raw in SCENARIOS[name]:
        for _ in range(duration):
            if name == "encoder_samples":
                # Scripted counter transitions, including 16-bit wrap on the
                # right. Never derived from PWM or a vehicle motion model.
                left += 3
                right += 1 if 208 <= ms < 244 else -3
            yield raw, left & 65535, right & 65535, left & 65535, right & 65535
            ms += 1
