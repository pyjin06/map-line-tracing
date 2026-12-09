"""Exercise the integrated firmware's settings through GPIO and through the control loop."""

from itertools import product

from high_speed_cases import sensor_rows
from high_speed_report import reversal_events
from run import check_equal, replay
from scenarios import LEAVE_STRIPE

SPEEDS = (399, 385, 370)
FIRM_MASKS = (1, 3, 8, 12)
TRIM_PWM = 14
COLORS = (20, 8, 24, 12, 16, 28)
SETTINGS_KEYS = ("mode", "speed_pwm", "trim", "guard")
FINISH_TIMES = {
    "finish": (200, 202),
    "false_finish": (225, None),
    "wide_false_finish": (225, None),
    "straight_lookalike": (200, 202),
    "interrupted_stripe": (200, 209),
}


def setting_args(mode, speed=0, trim=0, guard=0):
    return "--settings", f"{mode},{speed},{trim},{guard}"


def verify_grid(executable, modes, finish_inputs):
    # Each IR mask has a contiguous run. The sweep suite supplies the
    # threshold boundary assertions; this signal tests speed/trim/guard independence.
    masks = (6, 4, 8, 12, 14, 13, 5, 9, 10, 6, 2, 1, 3, 7, 11, 0, 6)
    signal = sensor_rows(LEAVE_STRIPE + [(20, mask) for mask in masks])
    base = [replay(executable, signal, host_args=setting_args(mode)) for mode in range(len(modes))]
    finish_inputs = {**finish_inputs, "interrupted_stripe":
                     sensor_rows(LEAVE_STRIPE + [(1, 15), (6, 6), (8, 15), (20, 6)])}
    grid_rows, finish_rows = [], []

    for mode, speed, trim, guard in product(range(len(modes)), range(len(SPEEDS)), (0, 1), (0, 1)):
        label, cap = modes[mode], SPEEDS[speed]
        settings = (mode, cap, trim, guard)
        options = setting_args(mode, speed, trim, guard)
        rows = replay(executable, signal, host_args=options)
        check_equal({tuple(r[f"run_{key}"] for key in SETTINGS_KEYS) for r in rows},
                    {settings}, f"{settings} latched")
        check_equal(rows[-1]["finish_calls"], 0, f"{settings} no stripe after startup")
        for row, original in zip(rows, base[mode]):
            forward = cap - TRIM_PWM if trim and row["ir"] in FIRM_MASKS else cap
            expected = tuple(forward if original[key] == 399 else original[key] for key in ("req_l", "req_r"))
            check_equal((row["req_l"], row["req_r"]), expected, f"{settings} PWM at {row['ms']}ms")

        unsafe = sum(e["violation"] for e in reversal_events(label, "grid", rows))
        if mode != 0:
            check_equal(unsafe, 0, f"{settings} grid motor safety")
        settings_row = {"mode": label, "forward_pwm": cap, "corner_trim": trim,
                        "finish_guard": guard}
        grid_rows.append({**settings_row, "samples": len(rows), "corner_outer_pwm": cap - trim * TRIM_PWM,
                          "strong_inner_pwm": min(min(r["req_l"], r["req_r"]) for r in rows),
                          "unsafe_reversals": unsafe})

        for name, inputs in finish_inputs.items():
            trace = replay(executable, inputs, host_args=options)
            expected_finish = FINISH_TIMES[name][guard]
            first_call = next((r["ms"] for r in trace if r["finish_calls"]), None)
            check_equal(first_call, expected_finish, f"{settings}/{name} finish call")
            check_equal(trace[-1]["finish_calls"], int(expected_finish is not None), f"{settings}/{name} latch")
            if first_call is not None:
                check_equal({(r["left12"], r["left34"], r["right12"], r["right34"])
                             for r in trace[first_call:]}, {(0, 0, 0, 0)}, f"{settings}/{name} stop")
            if mode != 0:
                check_equal(sum(e["violation"] for e in reversal_events(label, name, trace)), 0,
                            f"{settings}/{name} motor safety")
            finish_rows.append({**settings_row, "case": name, "finish_ms": first_call,
                                "finish_calls": trace[-1]["finish_calls"]})
    return grid_rows, finish_rows


def verify_panel(executable):
    rows, checkpoints, locked_intervals = [], [], []
    settings = (1, 399, 0, 0)

    def hold(duration, keys=0, run=0):
        start = len(rows)
        rows.extend([(6, 0, 0, 0, 0, run, keys)] * duration)
        return start

    def expect(ms, label, config, led=None):
        checkpoints.append((ms, label, config, led))

    def action(keys, duration, new_settings):
        nonlocal settings
        hold(duration, keys)
        release = hold(41)
        expect(release - 1, "no apply while held", settings)
        expect(release + 39, "release must debounce", settings)
        settings = new_settings
        expect(release + 40, "apply once on release", settings, COLORS[settings[0]])
        return release + 40

    def display_from(epoch, speed_count, guard, trim):
        hold(2650)
        for i, phase in enumerate((1000, 1240, 1480, 1720), 1):
            expect(epoch + phase, "white speed pulse", settings, 28 if i <= speed_count else 0)
            expect(epoch + phase + 100, "speed gap", settings, 0)
        expect(epoch + 2000, "finish color", settings, 8 if guard else 4)
        expect(epoch + 2400, "corner trim color", settings, 24 if trim else 16)

    hold(70, keys=2)  # held at boot
    hold(65)
    expect(len(rows) - 1, "held boot key discarded", settings)
    hold(12, keys=1)
    hold(65)
    expect(len(rows) - 1, "sub-debounce press ignored", settings)
    hold(45, keys=1)
    hold(8, keys=3)
    hold(60, keys=2)
    hold(65)
    expect(len(rows) - 1, "two-key gesture discarded", settings)

    for next_mode in (2, 3, 4, 5, 0, 1):
        action(1, 799 if next_mode == 2 else 55, (next_mode, 399, 0, 0))

    for speed_count, pwm in ((2, 385), (3, 370), (1, 399)):
        display_from(action(2, 55, (1, pwm, 0, 0)), speed_count, 0, 0)

    display_from(action(1, 800, (1, 399, 1, 0)), 1, 0, 1)
    display_from(action(2, 1200, (1, 399, 1, 1)), 1, 1, 1)
    action(1, 800, (1, 399, 0, 1))
    action(2, 800, (1, 399, 0, 0))

    hold(55, keys=1)  # race begins before the pending key is released
    run_start = hold(900, keys=1, run=1)
    hold(100, run=1)
    hold(900, keys=2, run=1)
    hold(80, keys=2)
    hold(60)
    locked_intervals.append((run_start, len(rows), settings))
    expect(len(rows) - 1, "race-held key discarded on stop", settings, None)

    action(2, 65, (1, 385, 0, 0))
    run_with_new_speed = hold(65, run=1)
    trace = replay(executable, rows, panel=True)
    for ms, label, expected, led in checkpoints:
        check_equal(tuple(trace[ms][key] for key in SETTINGS_KEYS), expected, f"{label} at {ms} ms")
        if led is not None:
            check_equal(trace[ms]["led"], led, f"{label} LED at {ms} ms")
    for start, end, expected in locked_intervals:
        check_equal({tuple(r[key] for key in SETTINGS_KEYS) for r in trace[start:end]}, {expected},
                    "settings locked throughout run and stop release")
    for start, pwm in ((run_start, 399), (run_with_new_speed, 385)):
        row = trace[start]
        check_equal((row["run_speed_pwm"], row["req_l"], row["req_r"]), (pwm, pwm, pwm),
                    f"run snapshots selected settings at {start}ms")
    return [{**r, "timer_input": stimulus[5], "key_mask": stimulus[6]}
            for r, stimulus in zip(trace, rows)], len(checkpoints)
