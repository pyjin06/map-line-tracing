"""Read the archived 37 firmware's live Trace37 buffers using SWD Hot Plug."""

import argparse
import base64
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parent.parent
MANIFEST = ROOT / "results/telemetry37/hex_manifest.json"
SRAM = 0x20000000
FLASH = 0x08000000
TRACE = struct.Struct("<Ihhhh4H4B")
ROW_COUNTS = {"samples": 1900, "events": 320}
STATUS_SIZES = {
    "recording": 1, "mode": 1, "stop_reason": 1, "sample_count": 2, "event_count": 2,
    "run": 4, "boot_id": 4, "duration": 4, "reset_flags": 4, "started": 4,
    "sample_drops": 4, "event_drops": 4, "peak_cycles": 4, "uid": 12,
}


class CaptureError(Exception):
    pass


def require(test, message):
    if not test:
        raise CaptureError(message)


@dataclass(frozen=True)
class Symbol:
    address: int
    size: int

    @property
    def end(self):
        return self.address + self.size


def block(data, offset, size):
    require(0 <= offset <= len(data) and 0 <= size <= len(data) - offset,
            "ELF 파일 범위 오류 또는 불완전한 읽기.")
    return data[offset:offset + size]


def elf_layout(data, expected):
    require(data[:7] == b"\x7fELF\x01\x01\x01", "32비트 리틀엔디언 ELF가 필요합니다.")
    header = struct.unpack("<16sHHIIIIIHHHHHH", block(data, 0, 52))
    _, kind, machine, _, _, phoff, shoff, _, _, phsize, phnum, shsize, shnum, names = header
    require((kind, machine, phsize, shsize) == (2, 40, 32, 40) and names < shnum,
            "STM32 실행 ELF 형식이 일치하지 않습니다.")
    phdrs = struct.iter_unpack("<8I", block(data, phoff, phnum * phsize))
    flash = {}
    for ptype, offset, _, address, size, _, _, _ in phdrs:
        if ptype == 1 and size:
            require(FLASH <= address < address + size <= FLASH + 512 * 1024,
                    "ELF의 프로그램 주소가 STM32F103ZE Flash 범위를 벗어났습니다.")
            segment = block(data, offset, size)
            require(all(address + i not in flash for i in range(size)), "겹치는 ELF 프로그램 구간입니다.")
            flash.update((address + i, b) for i, b in enumerate(segment))

    sections = list(struct.iter_unpack("<10I", block(data, shoff, shnum * shsize)))
    name_table = block(data, sections[names][4], sections[names][5])

    def string_at(strings, offset):
        end = strings.find(b"\0", offset)
        require(0 <= offset <= end < len(strings), "ELF 문자열 범위 오류.")
        return strings[offset:end]

    tables = [s for s in sections if s[1] == 2]
    require(len(tables) == 1 and tables[0][6] < len(sections) and tables[0][9] == 16,
            "ELF 심볼 테이블이 없거나 손상됐습니다.")
    symtab = tables[0]
    string_section = sections[symtab[6]]
    strings = block(data, string_section[4], string_section[5])
    require(symtab[5] % 16 == 0, "ELF 심볼 테이블 길이가 올바르지 않습니다.")
    entries = struct.iter_unpack("<IIIBBH", block(data, symtab[4], symtab[5]))
    wanted = {name.encode(): name for name in expected}
    symbols = {}
    for offset, address, size, info, _, index in entries:
        name = wanted.get(string_at(strings, offset))
        if name is None or (info & 15) != 1:
            continue
        require(index < len(sections) and name not in symbols, f"잘못되거나 중복된 ELF 심볼: {name}")
        section = sections[index]
        valid = (section[1] == 8 and string_at(name_table, section[0]) == b".bss" and
                 SRAM <= section[3] <= address < address + size <= section[3] + section[5] <= SRAM + 65536)
        require(valid and size == expected[name] and address % min(size, 4) == 0,
                f"잘못된 RAM 주소 또는 심볼 크기: {name}")
        symbols[name] = Symbol(address, size)
    require(symbols.keys() == expected.keys(), "필수 Trace37 심볼이 ELF에 없습니다.")
    ordered = sorted(symbols.values(), key=lambda s: s.address)
    require(all(a.end <= b.address for a, b in zip(ordered, ordered[1:])), "RAM 심볼이 겹칩니다.")
    return symbols, flash


def check_map(text, symbols):
    for name, symbol in symbols.items():
        hits = re.findall(rf"^ +\.bss\.{re.escape(name)}\s+(0x[\da-fA-F]+)\s+(0x[\da-fA-F]+)", text, re.M)
        require(len(hits) == 1 and tuple(int(v, 16) for v in hits[0]) == (symbol.address, symbol.size),
                f"ELF/MAP 주소 또는 크기 불일치: {name}")


def intel_hex(data):
    flash = {}
    base = None
    done = False
    for line in data.decode("ascii").splitlines():
        require(line.startswith(":") and not done, "잘못된 Intel HEX 레코드.")
        record = bytes.fromhex(line[1:])
        require(len(record) >= 5 and record[0] + 5 == len(record) and not sum(record) % 256,
                "Intel HEX 레코드 체크섬 오류.")
        count, high, low, kind = record[:4]
        if kind == 4 and count == 2:
            base = int.from_bytes(record[4:6], "big") << 16
        elif kind == 0 and base is not None:
            address = base + (high << 8) + low
            for i, value in enumerate(record[4:-1]):
                key = address + i
                require(FLASH <= key < FLASH + 512 * 1024 and key not in flash, "HEX Flash 주소 오류.")
                flash[key] = value
        elif kind == 1 and count == 0:
            done = True
        else:
            require(kind == 5 and count == 4, "지원하지 않는 37번 HEX 레코드.")
    require(done and flash, "완전한 37번 HEX가 필요합니다.")
    return flash


def load_artifacts(manifest_path=MANIFEST, root=ROOT):
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    hexfile = root / manifest["hex"]["path"]
    elf, mapfile = (hexfile.with_suffix(s) for s in (".elf", ".map"))
    require(all(p.is_file() for p in (hexfile, elf, mapfile)),
            "37번 HEX/ELF/MAP을 찾지 못했습니다. 기존 firmware37 빌드 폴더를 확인하세요.")
    data = hexfile.read_bytes()
    require(hashlib.sha256(data).hexdigest() == manifest["hex"]["sha256"], "로컬 37번 HEX 해시 불일치.")
    expected = {**STATUS_SIZES, **{name: n * TRACE.size for name, n in ROW_COUNTS.items()}}
    symbols, flash = elf_layout(elf.read_bytes(), expected)
    check_map(mapfile.read_text(encoding="utf-8-sig", errors="replace"), symbols)
    require(flash == intel_hex(data), "펌웨어 불일치: 로컬 ELF와 37번 HEX의 Flash 내용이 다릅니다.")
    length = int(manifest["hex"]["last_flash_address"], 16) - FLASH + 1
    require(flash.keys() == set(range(FLASH, FLASH + length)), "37번 Flash 검증 범위가 다릅니다.")
    return symbols, bytes(flash[i] for i in range(FLASH, FLASH + length))


def find_cli(override=None):
    if override:
        require(Path(override).is_file(), "지정한 STM32CubeProgrammer CLI가 없습니다.")
        return Path(override).resolve()
    exe = "STM32_Programmer_CLI.exe"
    found = shutil.which(exe)
    if found:
        return Path(found)
    roots = []
    if os.name == "nt":
        import ctypes
        import winreg

        for hive in (winreg.HKEY_LOCAL_MACHINE, winreg.HKEY_CURRENT_USER):
            for prefix in ("SOFTWARE", r"SOFTWARE\WOW6432Node"):
                key = prefix + r"\Microsoft\Windows\CurrentVersion\Uninstall"
                try:
                    with winreg.OpenKey(hive, key) as parent:
                        for i in range(winreg.QueryInfoKey(parent)[0]):
                            try:
                                with winreg.OpenKey(parent, winreg.EnumKey(parent, i)) as entry:
                                    name = winreg.QueryValueEx(entry, "DisplayName")[0]
                                    if "stm32cubeprogrammer" in name.lower():
                                        roots.append(Path(winreg.QueryValueEx(entry, "InstallLocation")[0]))
                            except OSError:
                                continue
                except OSError:
                    continue
        for letter in "ABCDEFGHIJKLMNOPQRSTUVWXYZ":
            drive = f"{letter}:\\"
            if ctypes.windll.kernel32.GetDriveTypeW(drive) == 3:
                roots.extend(Path(drive).glob("STM32CubeProgrammer*"))
    for key in ("ProgramFiles", "ProgramFiles(x86)", "LOCALAPPDATA"):
        if (value := os.getenv(key)):
            path = Path(value)
            for parent in (path, path / "STMicroelectronics", path / "STMicroelectronics/STM32Cube"):
                roots.extend(parent.glob("STM32CubeProgrammer*"))
    for root in roots:
        for path in (root / "bin" / exe, root / exe):
            if path.is_file():
                return path.resolve()
    raise CaptureError("STM32CubeProgrammer CLI를 찾지 못했습니다. 설치 또는 -CliPath를 확인하세요.")


def cli_command(executable, *args):
    return subprocess.run([str(executable), *args], capture_output=True, text=True,
                          errors="replace", timeout=20, check=False)


def select_probe(cli, serial=None, runner=cli_command):
    result = runner(cli, "-l", "st-link-only")
    report = result.stdout + result.stderr
    if re.search(r"No ST[- ]?Link detected|No debug probe detected", report, re.I):
        raise CaptureError("ST-LINK 미연결. PC에 ST-LINK를 연결한 뒤 다시 실행하세요.")
    require(result.returncode == 0, "ST-LINK 목록을 읽지 못했습니다. CubeProgrammer를 닫고 다시 실행하세요.")
    probes = list(dict.fromkeys(s.upper() for s in re.findall(
        r"^\s*(?:ST[- ]?LINK\s+)?(?:SN|Serial\s+number)\s*:\s*([0-9A-F]+)\s*$", report, re.I | re.M)))
    require(probes, "ST-LINK 목록에서 시리얼을 확인하지 못했습니다. CLI 버전과 연결을 확인하세요.")
    if serial:
        require(serial.upper() in probes, "선택한 ST-LINK가 연결되어 있지 않습니다.")
        return serial.upper()
    require(len(probes) == 1, "ST-LINK가 여러 개입니다. 대상 한 개만 연결하거나 -ProbeSerial을 지정하세요.")
    return probes[0]


class HotPlugReader:
    def __init__(self, cli, probe, folder, runner=cli_command):
        self.cli = cli
        self.probe = probe
        self.folder = folder
        self.runner = runner
        self.index = 0

    def __call__(self, address, size):
        require(address % 4 == size % 4 == 0 and size > 0 and
                (SRAM <= address < address + size <= SRAM + 65536 or
                 FLASH <= address < address + size <= FLASH + 512 * 1024),
                "허용 범위를 벗어난 SWD 읽기 주소.")
        require(re.fullmatch(r"[0-9A-F]+", self.probe), "잘못된 ST-LINK 시리얼.")
        self.index += 1
        path = self.folder / f"read-{self.index}.bin"
        result = self.runner(self.cli, "-c", "port=SWD", "mode=HOTPLUG", f"sn={self.probe}",
                             "-u", f"0x{address:08X}", str(size), str(path))
        report = result.stdout + result.stderr
        if re.search(r"No ST[- ]?Link detected|No debug probe detected", report, re.I):
            raise CaptureError("ST-LINK 연결이 끊겼습니다. 다시 연결하고 재실행하세요.")
        require(result.returncode == 0 and not re.search(r"(?im)^\s*Error\s*:", report),
                "MCU 연결 또는 Hot Plug 읽기 실패. 전원·SWD 연결과 포트 점유를 확인하세요.")
        require(path.is_file() and path.stat().st_size == size,
                "불완전한 메모리 읽기. 케이블 연결을 확인하고 재실행하세요.")
        return path.read_bytes()


def metadata(symbols, data, start):
    raw = {}
    for name in STATUS_SIZES:
        symbol = symbols[name]
        value = block(data, symbol.address - start, symbol.size)
        raw[name] = value.hex() if name == "uid" else int.from_bytes(value, "little")
    return raw


def check_state(state):
    require(state["recording"] in (0, 1), "손상된 녹화 상태.")
    require(not state["recording"], "주행 진행 중. 정차한 뒤 다시 실행하세요.")
    if not state["stop_reason"] and (not state["run"] or not state["sample_count"]):
        raise CaptureError("저장된 주행 없음. 전원을 켠 채 완료된 주행을 확보하세요.")
    if not state["stop_reason"]:
        raise CaptureError("아직 완료 표시가 없는 주행입니다. 정차한 뒤 다시 실행하세요.")
    require(state["stop_reason"] in (1, 2, 3, 4) and state["run"] and state["boot_id"] and
            int(state["uid"], 16) not in (0, (1 << 96) - 1), "손상된 주행 식별자 또는 종료 상태.")
    require(state["mode"] in (*range(10), *range(128, 133)), "지원하지 않는 주행 모드 값.")
    for bank, count, drops in (("samples", "sample_count", "sample_drops"), ("events", "event_count", "event_drops")):
        require(0 < state[count] <= ROW_COUNTS[bank] and (not state[drops] or state[count] == ROW_COUNTS[bank]),
                f"잘못된 {bank} 기록 개수 또는 넘침 값.")


def check_rows(rows, state, periodic):
    previous = -10 if periodic else 0
    final = None
    for row in TRACE.iter_unpack(rows):
        ms, ir, flags = row[0], row[9], row[12]
        require(previous + (10 if periodic else 0) <= ms <= state["duration"] and
                ir <= 15 and flags < 64 and all(-399 <= v <= 399 for v in row[1:5]),
                "불완전하거나 손상된 Trace37 행.")
        previous, final = ms, row
    if not periodic:
        require(final is not None and final[0] == state["duration"] and final[3:5] == (0, 0) and
                final[-1] & 4 and bool(final[-1] & 2) == (state["stop_reason"] == 1),
                "마지막 정지 이벤트가 올바르지 않습니다.")


def capture(read, symbols, flash, progress=lambda _: None):
    def verify_firmware():
        require(read(FLASH, len(flash)) == flash, "펌웨어 불일치: 실제 MCU Flash가 기존 37번 HEX와 다릅니다.")

    def exact(address, size):
        data = read(address, size)
        require(len(data) == size, "불완전한 메모리 읽기.")
        return data

    def read_state():
        return metadata(symbols, exact(start, end - start), start)

    verify_firmware()
    start = min(symbols[name].address for name in STATUS_SIZES) & ~3
    end = (max(symbols[name].end for name in STATUS_SIZES) + 3) & ~3
    state = read_state()
    check_state(state)
    progress("RAM 추출 중. 차량 전원을 유지하세요.")
    sizes = {"samples": state["sample_count"] * TRACE.size, "events": state["event_count"] * TRACE.size}
    limit = max(symbols[name].address + size for name, size in sizes.items())

    def snapshot():
        raw = exact(start, limit - start)
        require(metadata(symbols, raw, start) == state, "RAM 추출 중 주행 또는 STM32가 바뀌었습니다.")
        return [block(raw, symbols[name].address - start, size) for name, size in sizes.items()]

    regular, events = snapshot()
    require(snapshot() == [regular, events], "RAM 로그의 두 읽기가 일치하지 않습니다.")
    require(read_state() == state, "RAM 추출 중 주행 또는 STM32가 바뀌었습니다.")
    verify_firmware()
    check_rows(regular, state, True)
    check_rows(events, state, False)
    info = dict(Device=state["uid"], Boot=state["boot_id"], Run=state["run"],
                Duration=state["duration"], Samples=state["sample_count"], Events=state["event_count"],
                SampleDrops=state["sample_drops"], EventDrops=state["event_drops"], Mode=state["mode"],
                Stop=state["stop_reason"], PeakCycles=state["peak_cycles"], Reset=f"0x{state['reset_flags']:08X}")
    return info, regular + events


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cli")
    parser.add_argument("--probe")
    args = parser.parse_args()

    def emit(**event):
        print(json.dumps(event, ensure_ascii=True), flush=True)

    try:
        cli = find_cli(args.cli)
        probe = select_probe(cli, args.probe)
        symbols, flash = load_artifacts()
        emit(status="ST-LINK 연결 확인. Hot Plug로 펌웨어를 대조합니다.")
        with tempfile.TemporaryDirectory(prefix="trace37-swd-") as folder:
            info, data = capture(HotPlugReader(cli, probe, Path(folder)), symbols, flash,
                                 progress=lambda message: emit(status=message))
        emit(info=info, payload=base64.b64encode(data).decode("ascii"))
    except subprocess.TimeoutExpired:
        emit(error="MCU 연결 또는 Hot Plug 읽기 시간이 초과됐습니다. 전원과 SWD를 확인하세요.")
        return 1
    except (CaptureError, OSError, ValueError, struct.error) as error:
        emit(error=str(error))
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
