"""Compare the integrated 56 output with the requested original firmware modes."""

from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from run import CORE, TESTS, compiler, extract, source_bytes


REFERENCES = {
    "44": "2bd8d888027050a0ab120007862718c7ecae21c7",
    "48": "b3087cb83949444868fbf49d51df3cd0e425d1bc",
    "46": "4bd23fdf17a03170666063136c03877cb8f23253",
    "47": "ea40cbe8cb8d453ed0b7d7fdf12e9a821f12a571",
    "50": "f7325794ecaad72afa86db4baecbc1a7f819d4fe",
    "53": "b20e26516ae52da6537daeb04c7db2d77e9495b7",
}
MODES = (("44", 0), ("48", 3), ("48", 4), ("46", 1),
         ("47", 2), ("50", 2), ("53", 1))


def capture_output_entry(reference, body):
    signature = {
        None: "static void drive_outputs56(WheelDrive48 request, bool independent, uint8_t raw) {",
        "48": "static void drive_wheels48(WheelDrive48 request) {",
        "53": "static void drive(int left, int right, uint8_t raw) {",
    }.get(reference, "static void drive(int left, int right) {")
    if body.count(signature) != 1:
        raise ValueError(f"Expected one PWM entry point: {signature}")
    args = ", ".join(f"request.pwm[{i}]" for i in range(4)) if reference in (None, "48") else (
        "left, left, right, right"
    )
    return body.replace(signature, signature + f" capture_requests56({args});")


def build(folder, toolchain, reference=None):
    folder.mkdir()
    commit = REFERENCES[reference] if reference else None
    extract(commit, folder, None, control_transform=lambda body: capture_output_entry(reference, body))
    if reference == "46":
        for name in ("speed45.h", "upper_turn44.h"):
            (folder / name).write_bytes(source_bytes(commit, f"Inc/{name}"))
    telemetry = folder / "telemetry37.c"
    telemetry.write_bytes(source_bytes(commit, "Src/telemetry37.c"))
    tool, env = toolchain
    output = folder / "check.exe"
    includes = [folder, TESTS, CORE / "Inc"]
    inputs = [TESTS / "verify_aggressive_race56.c", telemetry]
    define = f"REFERENCE_{reference}" if reference else "TEST_56"
    if Path(tool).stem.lower() == "cl":
        args = ["/nologo", "/std:c11", "/utf-8", f"/D{define}",
                *(f"/I{path}" for path in includes), *inputs, f"/Fe:{output}"]
    else:
        args = ["-std=c11", f"-D{define}", *(f"-I{path}" for path in includes),
                *inputs, "-o", output]
    subprocess.run([tool, *args], cwd=folder, env=env, check=True)
    return output


def trace(exe, mode):
    return subprocess.check_output([exe, str(mode)]).splitlines()


def motor_rows(trace_rows):
    return [row.split(b",", 8)[:8] for row in trace_rows]


def main():
    toolchain = compiler()
    with TemporaryDirectory(prefix="race56-check-") as temp:
        root = Path(temp)
        updated = build(root / "56", toolchain)
        references = {name: build(root / name, toolchain, name) for name in REFERENCES}
        baseline = motor_rows(trace(updated, 0))
        for mode, (name, original) in enumerate(MODES):
            expected = trace(references[name], original)
            observed = trace(updated, mode)
            if observed != expected:
                i = next((i for i, (a, b) in enumerate(zip(expected, observed)) if a != b),
                         min(len(expected), len(observed)))
                raise AssertionError(f"Mode {mode} differs at sample {i}: "
                                     f"{expected[i:i+1]} vs {observed[i:i+1]}")
            changes = sum(a != b for a, b in zip(motor_rows(observed), baseline))
            if mode and not changes:
                raise AssertionError(f"Mode {mode} was not exercised")
            print(f"56 mode {mode} matches {name}-{original}: {len(observed)} fixed samples; "
                  f"{changes} PWM rows differ from mode 0.", flush=True)
        subprocess.run([updated], check=True)


if __name__ == "__main__":
    main()
