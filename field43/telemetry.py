"""Read Save-T37 CSV without modifying its two stored record streams."""

import csv
from dataclasses import dataclass
import hashlib
from itertools import groupby
from pathlib import Path
import re
import struct


COLUMNS = ("ms kind mode ir req_left req_right applied_left applied_right tim2 tim3 tim4 tim5 stage action "
           "encoder_intervened finish_called flags stop_reason boot_id run_id uptime_ms reset_flags sample_drops event_drops peak_cycles").split()
PACKED = "ms req_left req_right applied_left applied_right tim2 tim3 tim4 tim5 ir stage action flags".split()
MOTION = tuple(k for k in PACKED[1:] if k != "flags")
METADATA = "mode boot_id run_id reset_flags sample_drops event_drops peak_cycles".split()
METERS = dict(PWM200=(200, 200), PWM300=(300, 300), PWM399=(399, 399), ARC_LEFT=(200, 300), ARC_RIGHT=(300, 200))
NATIVE = re.compile(r"([0-9a-fA-F]{24})-(\d+)-(\d+)-([0-9a-fA-F]{64})\.csv$", re.I)
LIMITS = {**dict.fromkeys(("req_left", "req_right", "applied_left", "applied_right"), (-399, 399)),
          **dict.fromkeys(("tim2", "tim3", "tim4", "tim5"), (0, 65535)),
          **dict.fromkeys(("stage", "action", "flags"), (0, 255)), "ir": (0, 15),
          **dict.fromkeys(("encoder_intervened", "finish_called"), (0, 1))}


@dataclass
class Log:
    path: Path
    samples: list
    events: list
    motion: list
    issues: list
    conflicts: list
    digest: str
    metadata: dict
    native_name_verified: bool

    @property
    def key(self):
        return f"{self.metadata.get('boot_id')}:{self.metadata.get('run_id')}:{self.digest}"

    @property
    def usable(self):
        return bool(self.motion) and not any(i["severity"] == "error" for i in self.issues)

    def merged(self):
        # Immutable views of both event and regular sample rows at each instant.
        ordered = sorted(self.samples + self.events, key=lambda r: r["ms"])
        return {t: tuple(group) for t, group in groupby(ordered, key=lambda r: r["ms"])}


def read_log(path):
    path = Path(path)
    issues, conflicts = [], []
    streams = {"sample": [], "event": []}

    def flag(code, detail, severity="warning"):
        issues.append(dict(code=code, detail=detail, severity=severity))

    with path.open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f, strict=True)
        header = reader.fieldnames or []
        if not set(COLUMNS) <= set(header) or len(header) != len(set(header)):
            raise ValueError("CSV에 Save-T37 헤더가 없거나 중복 열이 있습니다")
        try:
            for row in reader:
                line = reader.line_num
                try:
                    if None in row or any(row[k] is None for k in COLUMNS):
                        raise ValueError("column count")
                    parsed = {}
                    for key in COLUMNS:
                        val = row[key].strip()
                        if key in ("kind", "mode", "stop_reason"):
                            parsed[key] = val
                        elif key == "uptime_ms" and not val:
                            parsed[key] = None
                        else:
                            parsed[key] = int(val, 0) if val.lower().startswith("0x") else int(val)
                            lo, hi = LIMITS.get(key, (0, 2**32 - 1))
                            if not lo <= parsed[key] <= hi:
                                raise ValueError(f"{key} outside range")
                    if parsed["kind"] not in streams or not parsed["mode"]:
                        raise ValueError("unknown kind or empty mode")
                except (ValueError, TypeError) as ex:
                    flag("damaged_row", f"row {line}: {ex}", "error")
                    continue
                parsed["line"] = line
                streams[parsed["kind"]].append(parsed)
        except csv.Error as ex:
            flag("csv_syntax", str(ex), "error")
    samples, events = streams.values()
    all_rows = samples + events
    metadata = {k: all_rows[0][k] for k in METADATA} if all_rows else {}
    if not all_rows:
        flag("empty", "No trace rows", "error")
    for k in METADATA:
        if any(r[k] != metadata[k] for r in all_rows):
            flag("mixed_metadata", k, "error")
    for kind, rows in streams.items():
        for a, b in zip(rows, rows[1:]):
            dt = b["ms"] - a["ms"]
            if dt < 0:
                flag("timestamp_reversed", f"{kind}: rows {a['line']}, {b['line']}", "error")
            elif kind == "sample" and dt > 10:
                flag("regular_gap", f"{a['ms']}–{b['ms']}ms ({dt}ms)")
            elif kind == "sample" and 0 < dt < 10:
                flag("irregular_sample", f"{a['ms']}–{b['ms']}ms ({dt}ms)")
    if not samples:
        flag("no_regular_samples", "Event stream does not provide regular motion")
    elif samples[0]["ms"] > 10:
        flag("missing_start", f"First regular sample at {samples[0]['ms']}ms")
    if len(samples) > 1900 or len(events) > 320:
        flag("capacity", f"{len(samples)} samples, {len(events)} events", "error")
    if len(samples) >= 1900 or metadata.get("sample_drops", 0):
        flag("sample_limit", "19s regular window or dropped regular rows")
    if metadata.get("event_drops", 0):
        flag("event_drops", str(metadata["event_drops"]))
    stop = [r for r in events if r["flags"] & 4]
    if len(stop) != 1 or stop[0] is not events[-1] or not stop[0]["stop_reason"]:
        flag("stop_event_missing_or_invalid", f"{len(stop)} stop events")
    if stop and samples and stop[-1]["ms"] < samples[-1]["ms"]:
        flag("samples_after_stop", f"Stop at {stop[-1]['ms']}ms", "error")
    for r in all_rows:
        if (bool(r["flags"] & 2) != bool(r["finish_called"]) or bool(r["flags"] & 8) != bool(r["encoder_intervened"])
                or bool(r["flags"] & 4) != bool(r["stop_reason"])):
            flag("inconsistent_flags", f"row {r['line']}", "error")
    metadata["stop_reason"] = stop[-1]["stop_reason"] if stop else None
    raw = b"".join(struct.pack("<Ihhhh4H4B", *(r[k] for k in PACKED)) for r in all_rows)
    digest = hashlib.sha256(raw).hexdigest()
    native = NATIVE.fullmatch(path.name)
    verified = bool(native and all_rows and digest == native[4].lower() and
                    int(native[2]) == metadata["boot_id"] and int(native[3]) == metadata["run_id"])
    if native and not verified:
        flag("native_identity_mismatch", "Filename device/boot/run/payload identity does not match CSV", "error")
    metadata["device"] = native[1].lower() if verified else None
    result = Log(path, samples, events, [], issues, conflicts, digest, metadata, verified)
    for t, rows in result.merged().items():
        regular = [r for r in rows if r["kind"] == "sample"]
        if len(rows) > 1:
            distinct = {k: sorted({r[k] for r in rows}) for k in MOTION if len({r[k] for r in rows}) > 1}
            if distinct:
                conflicts.append(dict(ms=t, lines=[r["line"] for r in rows], differences=distinct))
            if len(regular) > 1:
                flag("duplicate_regular", f"{t}ms: {[r['line'] for r in regular]}")
        # Event rows never replace the regular sample. Conflicting regular rows are omitted.
        if regular and len({tuple(r[k] for k in MOTION) for r in regular}) == 1:
            result.motion.append(regular[0])
    return result
