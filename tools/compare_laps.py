"""Summarize CSV captures from the 09 telemetry firmware. Python 3.8+."""

import argparse
import csv
import io
from dataclasses import dataclass, field
from pathlib import Path


SECTORS = (
    "출발 → 하단 첫 좌회전",
    "하단 첫 좌회전 → 하단 안쪽 우회전",
    "하단 안쪽 우회전 → 다음 좌회전",
    "중간 구간 → 상단 안쪽 우회전",
    "상단 안쪽 우회전 → 마지막 좌회전",
    "마지막 좌회전 → 결승",
    "구간 미확인",
)
UNKNOWN = len(SECTORS) - 1


@dataclass
class Lap:
    number: int
    result: str
    learned_start: int
    learned_end: int
    elapsed: int
    sectors: dict = field(default_factory=dict)

    def label(self):
        return f"#{self.number} (학습 {self.learned_start}→{self.learned_end})"


def read_laps(path):
    data = path.read_bytes()
    encoding = "utf-16" if data.startswith((b"\xff\xfe", b"\xfe\xff")) else "utf-8-sig"
    laps = {}
    fragments = 0
    for line, fields in enumerate(csv.reader(io.StringIO(data.decode(encoding))), 1):
        if not fields or not fields[0].strip().isdigit():
            continue  # Terminal prompts, blank lines and repeated CSV headers.
        if len(fields) < 9 or not fields[-1].strip():
            fragments += 1  # A new KEY1 start can interrupt the previous UART dump.
            continue
        try:
            number, result, start, end, elapsed, sector, duration, reverse, lost = fields
            number, start, end, elapsed, sector, duration, reverse, lost = map(
                int, (number, start, end, elapsed, sector, duration, reverse, lost)
            )
        except ValueError as exc:
            raise ValueError(f"{path.name} {line}행이 잘렸거나 형식이 다릅니다. 대기 중 ?로 다시 저장하세요.") from exc
        if (result not in ("stripe", "interrupted") or number < 1 or start not in (0, 1)
                or end not in (0, 1) or sector not in range(len(SECTORS))
                or not (0 <= reverse <= duration <= elapsed and 0 <= lost <= duration)):
            raise ValueError(f"{path.name} {line}행에 범위를 벗어난 주행 값이 있습니다.")

        if number not in laps:
            laps[number] = Lap(number, result, start, end, elapsed)
        lap = laps[number]
        values = (duration, reverse, lost)
        if ((result, start, end, elapsed) != (lap.result, lap.learned_start, lap.learned_end, lap.elapsed)
                or lap.sectors.get(sector, values) != values):
            raise ValueError(f"{path.name}의 #{number} 기록이 충돌합니다. 보드 리셋 전후를 별도 파일로 저장하세요.")
        lap.sectors[sector] = values  # '?' can replay the same rows.

    if fragments:
        print(f"{path.name}에서 잘린 CSV 행 {fragments}개를 건너뛰었습니다.")
    finished = {}
    for number, lap in sorted(laps.items()):
        if lap.result != "stripe" or len(lap.sectors) != len(SECTORS):
            print(f"{path.name} #{number} 제외 (중단 또는 구간 행 누락)")
            continue
        if sum(row[0] for row in lap.sectors.values()) != lap.elapsed:
            raise ValueError(f"{path.name} #{number}의 구간 합계와 주행 시간이 다릅니다.")
        finished[number] = lap
    if not finished:
        raise ValueError(f"{path.name}에 완전한 결승 표식 기록이 없습니다.")
    return finished


def show(first, second=None):
    if second is None:
        print(f"{first.label()}  주행 {first.elapsed} ms")
        print("구간   시간(ms)   역방향(ms)   흰색(ms)")
        for i, name in enumerate(SECTORS):
            duration, reverse, lost = first.sectors[i]
            print(f"{i:>2} {duration:>10} {reverse:>11} {lost:>10}   {name}")
        return

    print(f"기준 {first.label()} → 비교 {second.label()}   (단위 ms, 차이 = 비교 - 기준)")
    print(f"주행 {first.elapsed} → {second.elapsed}  ({second.elapsed-first.elapsed:+d})")
    print("구간    기준    비교    시간차    역방향차    흰색차")
    for i, name in enumerate(SECTORS):
        a, b = first.sectors[i], second.sectors[i]
        print(f"{i:2d} {a[0]:7d} {b[0]:7d} {b[0]-a[0]:+9d} {b[1]-a[1]:+10d} {b[2]-a[2]:+9d}   {name}")
    if first.sectors[UNKNOWN][0] or second.sectors[UNKNOWN][0] or any(
        bool(first.sectors[i][0]) != bool(second.sectors[i][0]) for i in range(UNKNOWN)
    ):
        print("구간 미확인 시간이나 한쪽에만 잡힌 구간이 있습니다. 구간별 차이를 해석할 때 영상을 함께 보세요.")


def main():
    parser = argparse.ArgumentParser(description="09 주행 CSV의 시간과 구간별 차이를 표시합니다.")
    parser.add_argument("first", type=Path, help="기준 CSV 또는 두 시도를 담은 CSV")
    parser.add_argument("second", nargs="?", type=Path, help="다른 부팅이나 다른 날의 비교 CSV")
    parser.add_argument("--runs", nargs=2, type=int, metavar=("BASE", "TRIAL"), help="비교할 시도 번호")
    args = parser.parse_args()
    try:
        first = read_laps(args.first)
        second = read_laps(args.second) if args.second else first
        if args.second:
            print(f"기준 파일 {args.first.name} → 비교 파일 {args.second.name}")
        if args.runs:
            base, trial = args.runs
            if base not in first or trial not in second:
                parser.error("지정한 시도 번호에 완전한 결승 표식 기록이 없습니다.")
            show(first[base], second[trial])
        elif args.second:
            show(first[max(first)], second[max(second)])
        else:
            show(*list(first.values())[-2:])
    except (OSError, ValueError, csv.Error) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
