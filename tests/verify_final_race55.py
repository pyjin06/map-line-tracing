"""Compare the actual 55 firmware loop to 44, 45 and 46 on fixed IR inputs."""

from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from run import CORE, TESTS, compiler, extract, source_bytes


REFERENCES = {
    "44": "2bd8d888027050a0ab120007862718c7ecae21c7",
    "45": "535f5f2aa52c7c3de92a5b21792e65e050978d8b",
    "46": "4bd23fdf17a03170666063136c03877cb8f23253",
}
MODES = (("44", 0), ("46", 4), ("45", 3), ("45", 6),
         ("46", 3), ("45", 9), ("45", 10), ("46", 2))


def build(folder, toolchain, reference=None):
    folder.mkdir()
    commit = REFERENCES[reference] if reference else None
    extract(commit, folder, None)
    # 45/46 update_turn44 has the extra min_ms argument. Keep its original include tree.
    if reference in ("45", "46"):
        for name in ("speed45.h", "upper_turn44.h"):
            (folder / name).write_bytes(source_bytes(commit, f"Inc/{name}"))
    telemetry = folder / "telemetry37.c"
    telemetry.write_bytes(source_bytes(commit, "Src/telemetry37.c"))

    tool, env = toolchain
    output = folder / "check.exe"
    includes = [folder, TESTS, CORE / "Inc"]
    inputs = [TESTS / "verify_final_race55.c", telemetry]
    defines = ["REFERENCE44" if reference == "44" else "REFERENCE_CANDIDATE"] if reference else []
    if Path(tool).stem.lower() == "cl":
        args = ["/nologo", "/std:c11", "/utf-8", *(f"/D{name}" for name in defines),
                *(f"/I{path}" for path in includes), *inputs, f"/Fe:{output}"]
    else:
        args = ["-std=c11", *(f"-D{name}" for name in defines),
                *(f"-I{path}" for path in includes), *inputs, "-o", output]
    subprocess.run([tool, *args], cwd=folder, env=env, check=True)
    return output


def trace(exe, mode):
    return subprocess.check_output([exe, str(mode)]).splitlines()


def main():
    toolchain = compiler()
    with TemporaryDirectory(prefix="race55-check-") as temp:
        root = Path(temp)
        updated = build(root / "55", toolchain)
        references = {name: build(root / name, toolchain, name) for name in REFERENCES}
        baseline = trace(updated, 0)
        for mode, (name, original) in enumerate(MODES):
            expected = trace(references[name], original)
            observed = trace(updated, mode)
            if observed != expected:
                i = next((i for i, (a, b) in enumerate(zip(expected, observed)) if a != b),
                         min(len(expected), len(observed)))
                raise AssertionError(f"Mode {mode} differs at sample {i}: "
                                     f"{expected[i:i+1]} vs {observed[i:i+1]}")
            changed = sum(a.split(b",", 2)[:2] != b.split(b",", 2)[:2]
                          for a, b in zip(observed, baseline))
            if mode and not changed:
                raise AssertionError(f"The test did not exercise mode {mode}")
            print(f"55 mode {mode} matches {name}-{original}: {len(observed)} fixed samples, "
                  f"{changed} request changes vs mode 0.", flush=True)
        subprocess.run([updated], check=True)


if __name__ == "__main__":
    main()
