"""Check 57's actual output against 55 mode 3 and exercise every new profile."""

from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from run import CORE, TESTS, compiler, extract, source_bytes


BASE = "432345597c7e94205453d06f5f0b4dfdcc95725c"


def build(folder, toolchain, commit):
    folder.mkdir()
    extract(commit, folder, None)
    telemetry = folder / "telemetry37.c"
    telemetry.write_bytes(source_bytes(commit, "Src/telemetry37.c"))
    tool, env = toolchain
    output = folder / "check.exe"
    includes = [folder, TESTS, CORE / "Inc"]
    inputs = [TESTS / "verify_reverse57.c", telemetry]
    if Path(tool).stem.lower() == "cl":
        args = ["/nologo", "/std:c11", "/utf-8", *(["/DREFERENCE55"] if commit else []),
                *(f"/I{path}" for path in includes), *inputs, f"/Fe:{output}"]
    else:
        args = ["-std=c11", *(["-DREFERENCE55"] if commit else []),
                *(f"-I{path}" for path in includes), *inputs, "-o", output]
    subprocess.run([tool, *args], cwd=folder, env=env, check=True)
    return output


def main():
    toolchain = compiler()
    with TemporaryDirectory(prefix="race57-check-") as temp:
        root = Path(temp)
        reference = build(root / "55", toolchain, BASE)
        updated = build(root / "57", toolchain, None)
        a = subprocess.check_output([reference, "parity"]).splitlines()
        b = subprocess.check_output([updated, "parity"]).splitlines()
        if a != b:
            i = next((i for i, (x, y) in enumerate(zip(a, b)) if x != y), min(len(a), len(b)))
            raise AssertionError(f"57 mode 0 differs from 55 mode 3 at sample {i}: "
                                 f"{a[i:i+1]} vs {b[i:i+1]}")
        print(f"57 mode 0 matches 55 mode 3: {len(b)} requested/applied PWM samples.", flush=True)
        subprocess.run([updated], check=True)


if __name__ == "__main__":
    main()
