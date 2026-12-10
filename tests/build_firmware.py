"""Build the STM32F103ZE Release configuration in a fresh local output folder."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
from io import BytesIO
from pathlib import Path
import re
import shutil
import subprocess
import sys
from zipfile import ZipFile

from run import CORE, OUTPUT, git

HAL_SOURCES = ("hal", "hal_cortex", "hal_dma", "hal_exti", "hal_flash", "hal_flash_ex", "hal_gpio",
               "hal_i2c", "hal_pwr", "hal_rcc", "hal_rcc_ex", "hal_tim", "hal_tim_ex", "hal_uart")


def tool(name, toolchain):
    executable = shutil.which(name, path=str(toolchain)) if toolchain else shutil.which(name)
    if not executable:
        raise ValueError(f"Cannot find {name}; pass --toolchain <CubeIDE ARM tools/bin>")
    return executable


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolchain", type=Path, help="directory containing arm-none-eabi-gcc")
    parser.add_argument("--project", type=Path, default=CORE.parent,
                        help="CubeIDE project with Drivers, linker script and Lib/librace_timer.a")
    parser.add_argument("--commit", help="build Core sources from a Git commit without switching branches")
    parser.add_argument("--label", default="firmware", help="folder name under tests/out")
    parser.add_argument("--safe05", action="store_true", help="build the independent branch 33 SAFE05 image")
    args = parser.parse_args()
    if args.safe05 and not args.commit:
        parser.error("--safe05 requires --commit HEAD or another explicit revision")
    if not re.fullmatch(r"[a-zA-Z0-9_-]+", args.label):
        parser.error("--label must be a folder name using letters, digits, _ or -")
    gcc, objcopy, size = [tool(f"arm-none-eabi-{name}", args.toolchain)
                          for name in ("gcc", "objcopy", "size")]
    project = args.project.resolve()
    out = OUTPUT / args.label
    out.mkdir(parents=True, exist_ok=True)
    core = CORE
    commit = None
    if args.commit:
        commit = git("rev-parse", "--verify", f"{args.commit}^{{commit}}").decode().strip()
        core = (out / commit / "Core").resolve()
        with ZipFile(BytesIO(git("archive", "--format=zip", commit, "Inc", "Src", "Startup"))) as archive:
            for member in archive.infolist():
                if member.is_dir():
                    continue
                target = (core / member.filename).resolve()
                if not target.is_relative_to(core):
                    raise ValueError("Source path leaves build folder")
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(archive.read(member))
    main_hash = None
    if args.safe05:
        sys.path.insert(0, str(CORE / "simulator"))
        from safe05_source import SAFE05_MAIN
        main = core / "Src/main.c"
        main.write_bytes(git("show", f"{commit}:{SAFE05_MAIN}"))
        main_hash = hashlib.sha256(main.read_bytes()).hexdigest()
    hal = project / "Drivers/STM32F1xx_HAL_Driver"
    cmsis = project / "Drivers/CMSIS"
    includes = (core / "Inc", hal / "Inc", hal / "Inc/Legacy", cmsis / "Include",
                cmsis / "Device/ST/STM32F1xx/Include")
    sources = (sorted((core / "Src").glob("*.c")) + sorted((core / "Startup").glob("*.s"))
               + [hal / "Src" / f"stm32f1xx_{name}.c" for name in HAL_SOURCES])
    archive = project / "Lib/librace_timer.a"
    linker_script = project / "STM32F103ZETX_FLASH.ld"
    for path in (archive, linker_script, *includes, *sources):
        if not path.exists():
            raise FileNotFoundError(path)

    log = [f"Core source commit: {commit}" if commit else "Core source: working tree"]
    if main_hash:
        log.append(f"SAFE05 main.c SHA256: {main_hash}")

    def invoke(command):
        return subprocess.run([str(arg) for arg in command], cwd=out, capture_output=True,
                              text=True, errors="replace")

    def record(label, result):
        output = result.stdout + result.stderr
        for path, name in ((str(core), "source/Core"), (str(out), "out"),
                           (str(CORE), "Core"), (str(project), "project")):
            output = re.sub(re.escape(path), name, output, flags=re.I)
        log.append(f"{label}\n{output.rstrip()}\n")
        if result.returncode:
            (out / "build.log").write_text("\n".join(log), encoding="utf-8")
            raise RuntimeError(f"{label} failed:\n{output}")

    cpu = ["-mcpu=cortex-m3", "-mfloat-abi=soft", "-mthumb"]
    flags = [*cpu, "-DUSE_HAL_DRIVER", "-DSTM32F103xE", "-Os", "-ffunction-sections",
             "-fdata-sections", "-Wall", "--specs=nano.specs",
             *(item for path in includes for item in ("-I", path))]
    objects = [out / f"{src.stem}.o" for src in sources]

    def compile_unit(pair):
        src, obj = pair
        language = ["-x", "assembler-with-cpp"] if src.suffix == ".s" else ["-std=gnu11"]
        return invoke([gcc, *flags, *language, "-c", src, "-o", obj])

    record("GNU toolchain", invoke([gcc, "--version"]))
    with ThreadPoolExecutor(max_workers=6) as pool:
        for src, result in zip(sources, pool.map(compile_unit, zip(sources, objects))):
            record(f"Compile {src.name}", result)
    elf = out / "LED_test.elf"
    ihex = out / "LED_test.hex"
    record("Link", invoke([gcc, *cpu, "--specs=nano.specs", "--specs=nosys.specs", "-static",
                           "-T", linker_script, "-Wl,--gc-sections,-Map=LED_test.map",
                           "-o", elf, *objects, "-Wl,--start-group", archive, "-lc", "-lm",
                           "-Wl,--end-group"]))
    record("Intel HEX", invoke([objcopy, "-O", "ihex", elf, ihex]))
    record("Section sizes", invoke([size, elf]))
    log.append(f"TA RaceTimer archive SHA256: {hashlib.sha256(archive.read_bytes()).hexdigest()}")
    warnings = sum("warning:" in line.lower() for item in log for line in item.splitlines())
    log.append(f"Build completed: {len(sources)} translation units, {warnings} warning(s).")
    (out / "build.log").write_text("\n".join(log) + "\n", encoding="utf-8")
    print("\n".join(log[-4:]))
    print(ihex.relative_to(CORE))


if __name__ == "__main__":
    main()
