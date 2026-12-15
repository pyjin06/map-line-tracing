"""Compile original firmware sections for the host and replay 1 ms inputs."""

import argparse
import csv
import io
import json
import os
from pathlib import Path
import re
import shutil
import subprocess

from scenarios import DIRECT_PWM, SCENARIOS, samples

TESTS = Path(__file__).resolve().parent
CORE = TESTS.parent
OUTPUT = TESTS / "out"
BRANCHES = {
    22: ("22-drive-lab", {"purple": "FIELD_MAX_21"}),
    23: ("23-purple-finish", {"relay": "FIELD_PURPLE_RELAY", "purple": "FIELD_MAX_21"}),
    24: ("24-dual-corner", {"sensor": "FIELD_SENSOR", "course": "FIELD_COURSE"}),
    25: ("25-run-trace", {"sensor": "FIELD_SENSOR", "course": "FIELD_COURSE"}),
    26: ("26-purple-trace", {"purple": "FIELD_MAX_21"}),
    27: ("27-encoder-turn", {"encoder": "FIELD_ENCODER_TURN", "purple": "FIELD_MAX_21"}),
    28: ("28-purple-finish-guard", {"guard399": "FIELD_STRIPE_GUARD",
                                  "guard390": "FIELD_STRIPE_390", "purple": "FIELD_MAX_21"}),
}


def git(*args):
    return subprocess.check_output(["git", *args], cwd=CORE)


def branch_commit(suffix):
    for prefix in ("refs/heads/pyj-exp/", "refs/remotes/origin/pyj-exp/"):
        result = subprocess.run(["git", "rev-parse", "--verify", prefix + suffix],
                                cwd=CORE, capture_output=True, text=True)
        if result.returncode == 0:
            return result.stdout.strip()
    raise ValueError(f"Missing Git ref pyj-exp/{suffix}; fetch its branch first.")


def source_bytes(commit, path):
    return (CORE / path).read_bytes() if commit is None else git("show", f"{commit}:{path}")


def source(commit, path):
    return source_bytes(commit, path).decode("utf-8-sig").replace("\r\n", "\n")


def section(main, name):
    begin = f"/* USER CODE BEGIN {name} */"
    end = f"/* USER CODE END {name} */"
    if main.count(begin) != 1 or main.count(end) != 1:
        raise ValueError(f"Expected one CubeMX section {name}")
    offset = main.index(begin) + len(begin)
    return main[offset:main.index(end)], main.count("\n", 0, offset) + 1


def wrap_block(body, line_number):
    return f'#line {line_number} "Src/main.c"\n{body}\n'


def extract(commit, folder, mode, *, control_transform=None, main_override=None):
    main = source(commit, "Src/main.c") if main_override is None else main_override
    includes, line = section(main, "Includes")
    includes = re.sub(r'^#include "race_timer\.h"[^\n]*', "", includes, flags=re.M)
    for header in re.findall(r'^#include "([^"]+)"', includes, flags=re.M):
        (folder / header).write_bytes(source_bytes(commit, f"Inc/{header}"))
    code = ['#include "mock_hal.h"\n', wrap_block(includes, line)]
    for name in ("PD", "PV", "0"):
        body, line = section(main, name)
        if name == "0":
            signature = ("static void drive(int left, int right) {" if mode is None else
                         "static void drive_internal(int left, int right, int corner_side) {")
            if mode is None and signature not in body:
                signature = "static void drive(int left, int right, uint8_t raw) {"
            if body.count(signature) != 1:
                raise ValueError(f"Expected one drive entry point {signature} to observe")
            body = body.replace(signature, signature + " observe_drive_request(left, right);")
            if control_transform is not None:
                body = control_transform(body)
        code.append(wrap_block(body, line))
    locals_body, line = section(main, "1")
    code.append(wrap_block(locals_body, line))
    init, line = section(main, "2")
    code.extend(("static void host_init(void) {\n", wrap_block(init, line), "}\n"))
    loop, line = section(main, "3")
    # CubeMX puts the closing brace of while(1) at the end of section 3.
    # Substitute a one-iteration wrapper to preserve every original continue.
    if not loop.rstrip().endswith("}"):
        raise ValueError("Firmware loop closing brace not found")
    selector = "#define TRIAL_HOST 1\n" if mode is None else f"#define HOST_MODE {mode}\n"
    if mode is None and '#include "course_trial.h"' in includes:
        selector += "#define COURSE_TRIAL_HOST 1\n"
    if any(f'#include "field{n}.h"' in includes for n in (33,34,35)):
        selector += "#define FIELD33_HOST 1\n"
    if '#include "field34.h"' in includes:
        selector += "#define FIELD34_HOST 1\n"
    if '#include "field35.h"' in includes:
        selector += "#define FIELD35_HOST 1\n"
    if '#include "safe05_33.h"' in includes:
        selector += "#define SAFE33_HOST 1\n"
    code.extend(("static void host_step(void) { do {\n", wrap_block(loop, line), "while (0); }\n", selector))
    (folder / "firmware.inc").write_text("".join(code), encoding="utf-8")


def compiler():
    if shutil.which("cl"):
        return "cl", None
    for candidate in ("clang", "gcc"):
        if shutil.which(candidate):
            return candidate, None
    if os.name == "nt":
        installer = Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)"))
        vswhere = installer / "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
        if vswhere.exists():
            found = subprocess.check_output([
                str(vswhere), "-latest", "-products", "*", "-requires",
                "Microsoft.VisualStudio.Component.VC.Tools.x86.x64", "-property",
                "installationPath",
            ], text=True).strip()
            script = Path(found) / "VC/Auxiliary/Build/vcvars64.bat"
            if found and script.is_file():
                environment = subprocess.check_output(f'call "{script}" >nul && set',
                                                      shell=True, text=True, errors="replace")
                env = dict(line.split("=", 1) for line in environment.splitlines()
                           if "=" in line and not line.startswith("="))
                path = next(value for key, value in env.items() if key.upper() == "PATH")
                executable = shutil.which("cl", path=path)
                if executable:
                    return executable, env
    raise ValueError("C compiler required: install Visual Studio C++ Build Tools, Clang or GCC.")


def build(commit, label, mode, toolchain, *, output=OUTPUT, control_transform=None):
    folder = output / "build" / label
    folder.mkdir(parents=True, exist_ok=True)
    extract(commit, folder, mode, control_transform=control_transform)
    tool, env = toolchain
    executable = folder / ("host.exe" if os.name == "nt" else "host")
    if Path(tool).stem.lower() == "cl":
        command = [tool, "/nologo", "/std:c11", "/utf-8", f"/I{folder}", f"/I{TESTS}",
                   str(TESTS / "host.c"), f"/Fe:{executable}"]
    else:
        command = [tool, "-std=gnu11", "-I", str(folder), "-I", str(TESTS),
                   str(TESTS / "host.c"), "-o", str(executable)]
    subprocess.run(command, cwd=folder, env=env, check=True)
    return executable


def replay(executable, rows, direct=False, *, host_args=(), panel=False):
    rows = list(rows)
    command = [str(executable), *host_args]
    if direct:
        command.append("--drive")
    if panel:
        command.append("--panel")
    result = subprocess.run(command, input="".join(" ".join(map(str, row)) + "\n" for row in rows),
                            text=True, capture_output=True)
    if result.returncode:
        raise ValueError(f"{executable}: exit {result.returncode} {result.stderr}")
    data = [{key: int(value) for key, value in row.items()}
            for row in csv.DictReader(io.StringIO(result.stdout))]
    if len(data) != len(rows) or any(row["ms"] != ms for ms, row in enumerate(data)):
        raise ValueError("Host produced a different number of samples than requested")
    if not direct and any(tuple(row[key] for key in ("ir", "enc2", "enc3", "enc4", "enc5"))
                          != original[:5] for row, original in zip(data, rows)):
        raise ValueError("Host did not receive the requested IR and counter inputs")
    return data


def read_inputs(path):
    fields = ["ir", "enc2", "enc3", "enc4", "enc5"]
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        if not reader.fieldnames or "ir" not in reader.fieldnames:
            raise ValueError("Input CSV must have an ir column")
        for ms, row in enumerate(reader):
            if "ms" in row and int(row["ms"]) != ms:
                raise ValueError(f"Expected contiguous 1 ms input, found ms={row['ms']} at row {ms}")
            if not row.get("ir"):
                raise ValueError(f"Missing IR mask at ms={ms}")
            sample = tuple(int(row[field], 0) if row.get(field) else 0 for field in fields)
            if not 0 <= sample[0] <= 15 or any(not 0 <= value <= 65535 for value in sample[1:]):
                raise ValueError(f"IR mask or encoder counter out of range at ms={ms}")
            yield sample


def check_equal(actual, expected, description):
    if actual != expected:
        raise ValueError(f"{description}: expected {expected}, received {actual}")


def check_baseline(data):
    straight = data["straight"]
    check_equal({(r["req_l"], r["req_r"], r["left12"], r["right12"]) for r in straight},
                {(399, 399, 399, 399)}, "22 purple straight, including departure stripe")
    check_equal(straight[-1]["finish_calls"], 0, "22 departure stripe")
    corner = data["corner"]
    check_equal([corner[ms]["left12"] for ms in range(199, 212)],
                [399] + [0] * 10 + [-399] * 2, "22 forward-to-reverse blanking")
    check_equal(corner[200]["req_l"], -399, "22 requests reverse immediately")
    check_equal(corner[200]["right12"], 399, "22 keeps the outer side driven")
    for case, finish in (("false_finish", 225), ("finish", 200)):
        rows = data[case]
        check_equal([r["ms"] for r in rows if r["finish_calls"] and
                     (r["ms"] == 0 or not rows[r["ms"] - 1]["finish_calls"])],
                    [finish], f"22 {case} first finish call")
        check_equal({(r["left12"], r["right12"], r["finish_calls"]) for r in rows[finish:]},
                    {(0, 0, 1)}, f"22 {case} stop and latch")
    check_equal(data["direct_pwm"][22]["left12"], 250, "22 reversal after explicit zero")


def check_comparison(previous, label, data):
    reference = previous.get("22-purple")
    if reference and label in ("23-purple", "26-purple", "27-purple", "28-purple"):
        for name in SCENARIOS:
            check_equal(data[name] == reference[name], True, f"{label} vs 22-purple, {name}")
    if reference and label == "23-relay":
        row = data["relay_deadline"][5200]
        check_equal((row["req_l"], row["req_r"]), (100, 399), "23 relay after deadline")
    if label in ("24-sensor", "24-course", "25-sensor", "25-course"):
        check_equal([r["left12"] for r in data["direct_pwm"][20:31]], [0] * 10 + [250],
                    f"{label} retains polarity through explicit zero")
        check_equal(data["course_landmarks"][300]["req_l"],
                    -200 if label.endswith("course") else -320, f"{label} map cue")
    if label == "27-encoder":
        check_equal(data["sharp"][200]["req_r"], 145, "27 stationary counters")
        check_equal(data["encoder_samples"][200]["req_r"], 113, "27 scripted encoder feedback")
    if label.startswith("28-guard"):
        for name in ("false_finish", "wide_false_finish"):
            check_equal(data[name][-1]["finish_calls"], 0, f"{label} rejects {name}")
        first_finish = next((r["ms"] for r in data["finish"] if r["finish_calls"]), None)
        check_equal(first_finish, 202, f"{label} requires sustained stripe")
        check_equal(data["straight_lookalike"][202]["finish_calls"], 1,
                    f"{label} cannot distinguish a stripe-shaped IR lookalike")
        if label == "28-guard390":
            check_equal((data["sharp"][220]["left12"], data["sharp"][220]["right12"]),
                        (390, -399), "28 guard390 keeps reverse PWM")


def write_trace(folder, name, rows):
    with (folder / f"{name}.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--branches", type=int, nargs="+", choices=BRANCHES,
                        default=list(BRANCHES), help="22 for the baseline alone")
    parser.add_argument("--input", type=Path, help="extra scenario CSV, one row per millisecond")
    args = parser.parse_args()
    fixtures = {name: list(samples(name)) for name in SCENARIOS}
    if args.input:
        fixtures["custom"] = list(read_inputs(args.input))
        if not fixtures["custom"]:
            parser.error("Input CSV has no samples")
    toolchain = compiler()
    runs = {}
    manifest = {}
    for number in sorted(set(args.branches)):
        suffix, modes = BRANCHES[number]
        commit = branch_commit(suffix)
        for short, mode in modes.items():
            label = f"{number}-{short}"
            executable = build(commit, label, mode, toolchain)
            data = {name: replay(executable, rows) for name, rows in fixtures.items()}
            data["direct_pwm"] = replay(executable, DIRECT_PWM, direct=True)
            if label == "22-purple":
                check_baseline(data)
            check_comparison(runs, label, data)
            folder = OUTPUT / "traces" / label
            folder.mkdir(parents=True, exist_ok=True)
            for name, rows in data.items():
                write_trace(folder, name, rows)
            runs[label] = data
            manifest[label] = {"branch": f"pyj-exp/{suffix}", "commit": commit, "mode": mode}
            print(f"{label:<14} {commit[:7]}  {len(data)} scenarios complete", flush=True)
    (OUTPUT / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    from report import generate_report
    generate_report(OUTPUT, runs)
    print(OUTPUT / "report.html")


if __name__ == "__main__":
    main()
