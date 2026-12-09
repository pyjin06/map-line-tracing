"""Build the STM32F103ZE Release configuration in a fresh local output folder."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
from pathlib import Path
import re
import shutil
import subprocess

from run import CORE, OUTPUT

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
    args = parser.parse_args()
    gcc, objcopy, size = [tool(f"arm-none-eabi-{name}", args.toolchain)
                          for name in ("gcc", "objcopy", "size")]
    project = args.project.resolve()
    out = OUTPUT / "firmware"
    out.mkdir(parents=True, exist_ok=True)
    hal = project / "Drivers/STM32F1xx_HAL_Driver"
    cmsis = project / "Drivers/CMSIS"
    includes = (CORE / "Inc", hal / "Inc", hal / "Inc/Legacy", cmsis / "Include",
                cmsis / "Device/ST/STM32F1xx/Include")
    sources = (sorted((CORE / "Src").glob("*.c")) + sorted((CORE / "Startup").glob("*.s"))
               + [hal / "Src" / f"stm32f1xx_{name}.c" for name in HAL_SOURCES])
    archive = project / "Lib/librace_timer.a"
    linker_script = project / "STM32F103ZETX_FLASH.ld"
    for path in (archive, linker_script, *includes, *sources):
        if not path.exists():
            raise FileNotFoundError(path)

    log = []

    def invoke(command):
        return subprocess.run([str(arg) for arg in command], cwd=out, capture_output=True,
                              text=True, errors="replace")

    def record(label, result):
        output = result.stdout + result.stderr
        for path, name in ((str(CORE), "Core"), (str(project), "project"), (str(out), "out")):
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
