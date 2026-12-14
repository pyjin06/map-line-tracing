"""Run fixed, host-side checks against the original 44 firmware loop."""

from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from run import CORE, TESTS, compiler, extract, source_bytes


BASE = "2bd8d888027050a0ab120007862718c7ecae21c7"


def build(folder, toolchain, commit):
    folder.mkdir()
    extract(commit, folder, None)
    telemetry = folder / "telemetry37.c"
    telemetry.write_bytes(source_bytes(commit, "Src/telemetry37.c"))
    tool, env = toolchain
    output = folder / "check.exe"
    includes = [folder, TESTS, CORE / "Inc"]
    inputs = [TESTS / "verify_final_speed45.c", telemetry]
    if Path(tool).stem.lower() == "cl":
        args = ["/nologo", "/std:c11", "/utf-8",
                *(["/DREFERENCE44"] if commit else []),
                *(f"/I{path}" for path in includes), *inputs, f"/Fe:{output}"]
    else:
        args = ["-std=c11", *(["-DREFERENCE44"] if commit else []),
                *(f"-I{path}" for path in includes), *inputs, "-o", output]
    subprocess.run([tool, *args], cwd=folder, env=env, check=True)
    return output


def main():
    toolchain = compiler()
    with TemporaryDirectory(prefix="bc399-check-") as temp:
        root = Path(temp)
        reference = build(root / "44", toolchain, BASE)
        updated = build(root / "45", toolchain, None)
        racing_line = (CORE / "Inc/racing_line46.h").is_file()
        flags = ["parity", "cyan"] if racing_line else ["parity"]
        a = subprocess.check_output([reference, *flags]).splitlines()
        b = subprocess.check_output([updated, *flags]).splitlines()
        if a != b:
            idx = next((i for i, (x, y) in enumerate(zip(a, b)) if x != y), min(len(a), len(b)))
            raise AssertionError(f"BC399 parity failed at sample {idx}: {a[idx:idx+1]} vs {b[idx:idx+1]}")
        modes = "46 mode 0" if racing_line else "45 modes 0 and 1"
        print(f"44 reference matches {modes}: {len(b)} fixed IR samples.", flush=True)
        subprocess.run([updated], check=True)


if __name__ == "__main__":
    main()
