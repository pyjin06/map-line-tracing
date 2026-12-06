"""펌웨어 UART CSV를 주행 방식과 X 좌표별로 집계한다."""

import argparse
import io
import sys
from collections import defaultdict
from pathlib import Path
from statistics import median
from typing import NamedTuple


HEADER = "run,method,x,result,lap_ms,reverse_ms,no_line_ms,exit_corrections"


class Trial(NamedTuple):
    run: int
    method: int
    x: int
    result: str
    lap_ms: int
    reverse_ms: int
    no_line_ms: int
    exit_corrections: int


def read_trials(path):
    seen = {}
    header_seen = False
    data = path.read_bytes()
    encoding = "utf-16" if data.startswith((b"\xff\xfe", b"\xfe\xff")) else "utf-8-sig"
    with io.StringIO(data.decode(encoding), newline=None) as stream:
        for number, line in enumerate(stream, 1):
            line = line.strip().strip("?").strip()
            if not line:
                continue
            if line == HEADER:
                header_seen = True
                continue
            fields = [item.strip() for item in line.split(",")]
            location = f"{path}:{number}"
            if HEADER.startswith(line) or (header_seen and fields[0].isdigit() and len(fields) < 8):
                print(f"{location} 전송이 끊긴 행을 제외했습니다.", file=sys.stderr)
                continue
            if not header_seen:
                raise ValueError(f"{location} CSV 헤더가 필요합니다.\n{HEADER}")
            try:
                run, method, x, result, lap, reverse, no_line, corrections = fields
                row = Trial(int(run), int(method), int(x), result, int(lap),
                            int(reverse), int(no_line), int(corrections))
                if (row.run < 1 or row.method not in (10, 11, 13) or row.x not in (-1, 0, 1)
                        or row.result not in ("stripe", "interrupted")
                        or min(row[4:]) < 0 or max(row.reverse_ms, row.no_line_ms) > row.lap_ms):
                    raise ValueError
            except ValueError:
                if len(fields) == 8 and fields[-1] == "" and all(fields[:-1]):
                    print(f"{location} 전송이 끊긴 행을 제외했습니다.", file=sys.stderr)
                    continue
                raise ValueError(f"{location} 잘못된 기록입니다. {line}") from None
            if row.run in seen and seen[row.run] != row:
                raise ValueError(f"{location} run {row.run}의 내용이 앞선 기록과 다릅니다. "
                                 "보드 전원을 다시 켠 주행은 별도 CSV 파일에 저장하세요.")
            seen[row.run] = row
    return seen.values()


def main():
    parser = argparse.ArgumentParser(
        description="주행 방식과 X 좌표별 결승선 검출 횟수와 시간을 계산합니다.",
        epilog="부팅 한 번당 CSV 하나를 사용하세요. 같은 부팅에서 받은 기록은 한 파일에 합치세요.")
    parser.add_argument("files", metavar="CSV", type=Path, nargs="+")
    args = parser.parse_args()
    groups = defaultdict(list)
    try:
        if len({path.resolve() for path in args.files}) != len(args.files):
            raise ValueError("같은 파일을 두 번 지정했습니다.")
        if len(args.files) > 1:
            print("각 파일을 별도 부팅으로 셉니다. 같은 부팅의 중복 캡처는 한 파일에만 넣으세요.",
                  file=sys.stderr)
        for path in args.files:
            for row in read_trials(path):
                groups[row.method, row.x].append(row)
        if not groups:
            raise ValueError("집계할 주행 기록이 없습니다.")
    except (OSError, ValueError) as exc:
        parser.exit(1, f"오류: {exc}\n")

    print("방식\tX\t결승선 검출/기록 시도\t중앙값(초)\t최단(초)\t라인 미검출 중앙값(ms)\t13번 보정 작동/완주")
    for (method, x), rows in sorted(groups.items()):
        finished = [row for row in rows if row.result == "stripe"]
        stats = ["-", "-", "-"]
        if finished:
            laps = [row.lap_ms for row in finished]
            stats = [f"{median(laps)/1000:.3f}", f"{min(laps)/1000:.3f}",
                     f"{median(row.no_line_ms for row in finished):g}"]
        corrected = sum(row.exit_corrections > 0 for row in finished)
        correction_rate = f"{corrected}/{len(finished)}" if method == 13 and finished else "-"
        print(method, x, f"{len(finished)}/{len(rows)}", *stats, correction_rate, sep="\t")
    print("시간 통계는 결승선을 검출한 주행의 펌웨어 로그 기준입니다. 공식 기록은 OLED에서 확인하세요.")


if __name__ == "__main__":
    main()
