"""Track truth for scoring only. It has no route into the C controller."""

import math

from track import zone

OFF_MS = 80
WRONG_MS = 35
CHECKPOINTS = 24


class Evaluation:
    def __init__(self, track):
        self.track = track
        self.length = track.line.length
        self.progress = self.farthest = self.distance = self.projected = 0.0
        self.anchor = None
        self.travel_since = 0.0
        self.last_improvement = 0.0
        self.improvement_s = 0.0
        self.off_at = self.wrong_at = None
        self.first_departure = self.first_wrong = None
        self.lap_at = self.call_at = None
        self.call_class = ""
        self.call_segment = ""
        self.checkpoints = 0
        self.in_finish = self.on_race = False
        self.speeds = {}

    def observe(self, ms, point, probes, heading, velocity, finish_called=False):
        x, y = point
        if self.anchor is not None:
            self.travel_since += math.hypot(x - self.anchor[0], y - self.anchor[1])
        self.anchor = point
        self.projected, self.distance = self.track.line.project(x, y)
        self.on_race = self.track.race.hit(x, y) or any(self.track.race.hit(*p) for p in probes)
        self.in_finish = self.track.finish.hit(x, y)
        delta = (self.projected - self.progress + self.length / 2) % self.length - self.length / 2
        near = self.on_race and self.distance <= self.track.start.tape_px
        step_bound = min(50, 4 + 2.7 * self.travel_since)
        if near and abs(delta) <= step_bound:
            self.progress += delta
            self.travel_since = 0
            if self.progress > self.improvement_s + 1:
                self.last_improvement = ms
                self.improvement_s = self.progress
            self.farthest = max(self.farthest, self.progress)
            self.checkpoints = max(self.checkpoints, min(CHECKPOINTS - 1,
                                    int(self.farthest * CHECKPOINTS / self.length)))

        location = (ms, x, y, zone(max(0, self.progress), self.length))
        if not self.on_race:
            if self.off_at is None:
                self.off_at = location
            if self.first_departure is None and ms - self.off_at[0] >= OFF_MS:
                self.first_departure = self.off_at
        else:
            self.off_at = None
        if near and abs(delta) > 110:
            if self.wrong_at is None:
                self.wrong_at = location
            if self.first_wrong is None and ms - self.wrong_at[0] >= WRONG_MS:
                self.first_wrong = self.wrong_at
        else:
            self.wrong_at = None

        # The physical finish is a forward stripe entry after ordered
        # progress. Its acceptance starts at the painted stripe, not its axis.
        forward = math.cos(heading - self.track.start.heading_rad) * velocity > 0
        finish_approach = (self.checkpoints == CHECKPOINTS - 1 and
                           self.progress >= self.length - 2 * self.track.start.tape_px)
        if self.lap_at is None and finish_approach and self.on_race and self.in_finish and forward:
            self.lap_at = ms
        if finish_called and self.call_at is None:
            self.call_at = ms
            self.call_segment = location[3]
            if not finish_approach:
                self.call_class = "early"
            elif not self.in_finish and not any(self.track.finish.hit(*p) for p in probes):
                self.call_class = "off_stripe"
            else:
                self.call_class = "on_finish"

        segment = zone(max(0, self.progress), self.length)
        count, total, peak = self.speeds.get(segment, (0, 0, 0))
        self.speeds[segment] = count + 1, total + abs(velocity), max(peak, abs(velocity))

    @property
    def valid_lap(self):
        return self.lap_at is not None and all(
            item is None or item[0] > self.lap_at for item in (self.first_departure, self.first_wrong))


class ReversalAudit:
    def __init__(self):
        self.signs = [0] * 4
        self.off_since = [None] * 4
        self.minimum = None
        self.violations = 0
        self.count = 0

    def remember(self, tick, channels):
        for i, output in enumerate(channels):
            sign = (output > 0) - (output < 0)
            old = self.signs[i]
            if not sign:
                if old and self.off_since[i] is None:
                    self.off_since[i] = tick
                continue
            if old and old != sign:
                off = tick - self.off_since[i] if self.off_since[i] is not None else 0
                self.minimum = off if self.minimum is None else min(self.minimum, off)
                self.violations += off < 10
                self.count += 1
            self.signs[i] = sign
            self.off_since[i] = None
