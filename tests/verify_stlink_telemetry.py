"""Use the running C host writer, existing STM32 ELF/MAP and a mock CubeProgrammer."""

import base64
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace


ROOT = Path(__file__).resolve().parents[1]
sys.dont_write_bytecode = True
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "simulator")]
import stlink_telemetry as swd
from controller34 import ENC34_HEADERS, build_controller
from verify37 import bench


WORK = ROOT / "tests/out/stlink37-check"
PROBE = "1234ABCD"


def from_wire(line):
    return bytes.fromhex(line.split()[2])


def image(fixture, symbols):
    status = from_wire(fixture["S"])
    values = {
        "uid": status[:12], "boot_id": status[12:16], "reset_flags": status[20:24],
        "run": status[24:28], "duration": status[28:32], "sample_count": status[32:34],
        "event_count": status[34:36], "sample_drops": status[36:40], "event_drops": status[40:44],
        "mode": status[44:45], "stop_reason": status[45:46], "recording": status[46:47],
        "peak_cycles": status[64:68], "started": (2010).to_bytes(4, "little"),
    }
    frames = (from_wire(fixture[name]) for name in sorted(
        (n for n in fixture if n.startswith("READ")), key=lambda n: int(n.split()[2])))
    payload = b"".join(frame[12:] for frame in frames)
    split = int.from_bytes(values["sample_count"], "little") * swd.TRACE.size
    values.update(samples=payload[:split], events=payload[split:])
    ram = bytearray(65536)
    for name, raw in values.items():
        address = symbols[name].address - swd.SRAM
        assert len(raw) <= symbols[name].size
        ram[address:address + len(raw)] = raw
    return ram, payload


class MockCli:
    def __init__(self, flash, memory, perturb=None):
        self.flash = flash
        self.memory = memory
        self.perturb = perturb
        self.reads = 0

    def __call__(self, cli, *args):
        if args == ("-l", "st-link-only"):
            return SimpleNamespace(stdout=f"ST-LINK SN : {PROBE}\r\n", stderr="", returncode=0)
        assert args[:5] == ("-c", "port=SWD", "mode=HOTPLUG", f"sn={PROBE}", "-u")
        assert len(args) == 8
        address, size, path = int(args[5], 16), int(args[6]), Path(args[7])
        source, origin = (self.memory, swd.SRAM) if address >= swd.SRAM else (self.flash, swd.FLASH)
        data = bytes(source[address-origin:address-origin+size])
        self.reads += 1
        if self.perturb:
            data = self.perturb(self.reads, address, data)
            if data is None:
                return SimpleNamespace(stdout="No ST-Link detected!", stderr="", returncode=1)
        assert not path.exists()
        path.write_bytes(data)
        return SimpleNamespace(stdout="", stderr="", returncode=0)


def expect_failure(test, message):
    try:
        test()
    except swd.CaptureError as error:
        assert message in str(error), str(error)
    else:
        raise AssertionError(f"Expected failure: {message}")


def main():
    WORK.mkdir(parents=True, exist_ok=True)
    symbols, flash = swd.load_artifacts()
    headers = (*ENC34_HEADERS, "field34.h", "steering35.h", "tuning35.h")
    libs = build_controller(WORK, None, "37", headers, tuner=False, adapter_name="controller37_host.c")
    fixture = bench(libs)
    ram, payload = image(fixture, symbols)
    count = 0

    # Unique directories let the fake CLI enforce that no old dumps are reused.
    with TemporaryDirectory(dir=WORK) as scratch:
        sessions = Path(scratch)

        def reader(mock):
            nonlocal count
            count += 1
            folder = sessions / str(count)
            folder.mkdir()
            probe = swd.select_probe("mock", runner=mock)
            return swd.HotPlugReader("mock", probe, folder, runner=mock)

        def grab(mock):
            return swd.capture(reader(mock), symbols, flash)

        def corrupted(name, value, original=ram):
            result = bytearray(original)
            symbol = symbols[name]
            start = symbol.address - swd.SRAM
            result[start:start + symbol.size] = value.to_bytes(symbol.size, "little")
            return result

        info, raw = grab(MockCli(flash, ram))
        assert raw == payload
        active = MockCli(flash, corrupted("recording", 1))
        expect_failure(lambda: grab(active), "주행 진행 중")
        assert active.reads == 2
        empty = MockCli(flash, corrupted("run", 0, corrupted("stop_reason", 0)))
        expect_failure(lambda: grab(empty), "저장된 주행 없음")
        assert empty.reads == 2
        expect_failure(lambda: grab(MockCli(flash, corrupted("sample_count", 1901))), "기록 개수")
        bad_flash = bytes([flash[0] ^ 1]) + flash[1:]
        mismatch = MockCli(bad_flash, ram)
        expect_failure(lambda: grab(mismatch), "펌웨어 불일치")
        assert mismatch.reads == 1
        expect_failure(lambda: grab(MockCli(flash, ram, lambda n, a, d: bad_flash if n==6 else d)), "펌웨어 불일치")
        expect_failure(lambda: grab(MockCli(flash, ram, lambda n, a, d: d[:-1] if n==3 else d)), "불완전한 메모리")
        interrupted = MockCli(flash, ram, lambda n, a, d: None if n==3 else d)
        expect_failure(lambda: grab(interrupted), "연결이 끊겼습니다")
        assert interrupted.reads == 3 and grab(MockCli(flash, ram)) == (info, raw)

        def switched_boot(n, address, data):
            if n < 4:
                return data
            shift = symbols["boot_id"].address - address
            return data[:shift] + struct.pack("<I", 2) + data[shift+4:]

        expect_failure(lambda: grab(MockCli(flash, ram, switched_boot)), "STM32가 바뀌었습니다")
        expect_failure(lambda: grab(MockCli(flash, ram, lambda n, a, d: d[:-1]+bytes([d[-1]^1]) if n==4 else d)),
                       "두 읽기가 일치하지")
        bad_stop = bytearray(ram)
        index = symbols["events"].address - swd.SRAM + info["Events"] * swd.TRACE.size - 1
        bad_stop[index] &= ~4
        expect_failure(lambda: grab(MockCli(flash, bad_stop)), "마지막 정지 이벤트")
        expect_failure(lambda: reader(MockCli(flash, ram))(swd.SRAM + 65536, 24), "범위를 벗어난")
        default_map = ROOT / "tests/out/firmware37/LED_test.map"
        text = default_map.read_text(encoding="utf-8-sig")
        address = f'0x{symbols["samples"].address:08x}'
        assert address in text
        expect_failure(lambda: swd.check_map(text.replace(address, "0x21000000"), symbols), "ELF/MAP")

    uart_path, swd_path = WORK/"uart.json", WORK/"swd.json"
    uart_path.write_text(json.dumps(fixture), encoding="utf-8")
    swd_path.write_text(json.dumps(dict(info=info, payload=base64.b64encode(raw).decode())), encoding="utf-8")
    check = subprocess.run(["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                            str(ROOT/"tests/verify_telemetry_receiver.ps1"), str(uart_path), str(swd_path)],
                           capture_output=True, text=True, errors="replace")
    if check.returncode:
        raise RuntimeError(check.stdout + check.stderr)
    print(check.stdout)
    digest = re.search(r"CSV SHA-256 ([\dA-Fa-f]{64})", check.stdout)
    assert digest is not None
    evidence = dict(flash_bytes_checked=len(flash), actual_elf_map_symbols=len(symbols),
                    row_size=swd.TRACE.size, samples=info["Samples"], events=info["Events"],
                    run_identification_sha256=hashlib.sha256(raw).hexdigest(),
                    csv_sha256=digest[1].lower(),
                    csv_identical=True, deduplication=True, wrong_address_rejected=True,
                    wrong_firmware_rejected=True, invalid_counts_rejected=True, active_run_rejected=True,
                    no_run_rejected=True, partial_read_rejected=True, terminal_event_checked=True,
                    inconsistent_ram_rejected=True, interrupted_swd_and_retry=True,
                    reboot_or_target_change_rejected=True, physical_target_tested=False)
    (WORK/"verification.json").write_text(json.dumps(evidence, indent=2)+"\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
