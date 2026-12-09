"""Collect checked reports, fixtures and trace data without compiler output."""

from html.parser import HTMLParser
import json
from pathlib import Path
import re
from urllib.parse import unquote, urlsplit
from xml.etree import ElementTree

from high_speed_cases import fixtures
from high_speed_report import write_csv
from integrated import MODES
from run import CORE, OUTPUT

PUBLISHED = CORE / "results/monday"
CORE_REPORTS = ("summary.csv", "response.csv", "reversals.csv", "finish.csv", "manifest.json", "report.html")
SETTING_REPORTS = ("settings.csv", "finish_variants.csv", "panel_trace.csv")


class ReportPaths(HTMLParser):
    def __init__(self):
        super().__init__()
        self.links = []
        self.anchors = set()

    def handle_starttag(self, tag, attributes):
        for key, value in attributes:
            if key == "id":
                self.anchors.add(value)
            if (tag, key) in (("a", "href"), ("img", "src")):
                self.links.append(value)


def verify_report(folder):
    page = ReportPaths()
    page.feed((folder / "report.html").read_text(encoding="utf-8"))
    for link in page.links:
        url = urlsplit(link)
        assert not (url.scheme or url.netloc or url.path.startswith(("/", "\\"))), link
        if not url.path:
            assert url.fragment in page.anchors, link
            continue
        target = (folder / unquote(url.path)).resolve()
        assert target.is_relative_to(folder.resolve()) and target.is_file(), link
        if target.suffix == ".svg":
            assert ElementTree.parse(target).getroot().tag.endswith("}svg"), target
    return len(page.links)


def copy_results(run_name, case_names):
    source = OUTPUT / run_name
    destination = PUBLISHED / run_name
    fixed = CORE_REPORTS + (SETTING_REPORTS if run_name == "integrated" else ())
    paths = [Path(name) for name in fixed]
    paths += sorted(p.relative_to(source) for p in (source / "graphs").glob("*.svg"))
    paths += [Path("traces") / mode / f"{case}.csv" for mode in MODES for case in case_names]
    for path in paths:
        target = destination / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text((source / path).read_text(encoding="utf-8"), encoding="utf-8", newline="\n")
    print(f"{run_name}: {len(paths)} files, {verify_report(destination)} report references verified")


def input_csv(steering, direct, finish):
    destination = PUBLISHED / "inputs"
    destination.mkdir(parents=True, exist_ok=True)
    for case, rows in {**steering, **finish}.items():
        fields = ("ir", "enc2", "enc3", "enc4", "enc5")
        write_csv(destination / f"{case}.csv",
                  ({"ms": ms, **dict(zip(fields, row))} for ms, row in enumerate(rows)))
    for case, rows in direct.items():
        write_csv(destination / f"{case}.csv",
                  ({"ms": ms, "request_left": left, "request_right": right}
                   for ms, (left, right) in enumerate(rows)))


def main():
    steering, direct, finish, _ = fixtures()
    manifest = json.loads((OUTPUT / "integrated/manifest.json").read_text(encoding="utf-8"))
    if not manifest["firmware_commit"]:
        raise ValueError("Rerun tests/integrated.py --commit <source commit> before publishing.")
    case_names = (*steering, *direct, *finish)
    for run_name in ("combined", "integrated"):
        copy_results(run_name, case_names)
    input_csv(steering, direct, finish)

    build_log = (OUTPUT / "firmware/build.log").read_text(encoding="utf-8")
    if "Build completed:" not in build_log:
        raise ValueError("Firmware build log has no successful completion line")
    if re.search(r"(?i)\b[A-Z]:[\\/]|\\\\[^\s\\]+\\", build_log):
        raise ValueError("Local absolute path in build log")
    (PUBLISHED / "build.log").write_text(build_log, encoding="utf-8", newline="\n")
    forbidden = {".exe", ".obj", ".o", ".elf", ".hex", ".dll", ".map", ".a"}
    assert not any(path.suffix.lower() in forbidden for path in PUBLISHED.rglob("*") if path.is_file())
    print(f"Published evidence for source {manifest['firmware_commit']}")


if __name__ == "__main__":
    main()
