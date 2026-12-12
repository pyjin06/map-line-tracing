"""Compile archived firmware with the existing Sample ABI and mock HAL."""

from concurrent.futures import ThreadPoolExecutor
import hashlib
import os
from pathlib import Path
import re
import subprocess

from controller import ROOT, TESTS, compiler, extract
from run import git


BASE = "097f997efa541b652909cc2ab33efa3c86f76005"
LEGACY_EXTRAS = {"12": ("lap_preview", "preview_odometer"),
                 "14": ("exit_feedback", "trial_keys", "trial_log")}
MOCK_USART = '''#ifndef CALIBRATION36_HAL
#define CALIBRATION36_HAL
#include "mock_hal.h"
static struct { unsigned SR, DR; } mock_usart;
#define USART1 (&mock_usart)
#define USART_SR_RXNE (1U<<5)
#define USART_SR_ORE (1U<<3)
#define USART_SR_TXE (1U<<7)
#endif
'''


def selection(label):
    return label, 0, 0, 0


def pinned_sources(provenance):
    if provenance["baseline_commit"] != BASE or git("rev-parse", f"{BASE}^{{tree}}").decode().strip() != provenance["baseline_tree"]:
        raise ValueError("Video package was built against a different branch-35 commit/tree")
    commits = {}
    for item in provenance["replay_branches"]:
        match = re.fullmatch(r"pyj-exp/(\d\d)-[a-z0-9-]+", item["branch"])
        if not match or not re.fullmatch(r"[0-9a-f]{40}", item["commit"]):
            raise ValueError("Invalid archived source reference")
        commits[match[1]] = item["commit"]
    checks = []
    for archive_name, expected in provenance["fetched_legacy_source_sha256"].items():
        match = re.fullmatch(r"repo/legacy/(\d\d)/([a-z_0-9]+\.[ch])", archive_name)
        if not match:
            raise ValueError(f"Unexpected archived file {archive_name}")
        number, name = match.groups()
        path = f"{'Src' if name.endswith('.c') else 'Inc'}/{name}"
        actual = hashlib.sha256(git("show", f"{commits[number]}:{path}")).hexdigest()
        checks.append(dict(branch=number, path=path, sha256=actual, package_sha256=expected, match=int(actual==expected)))
    return commits, checks


def build_legacy(out, commits, modes, *, jobs=6):
    tool, env = compiler()
    adapter = git("show", f"{BASE}:simulator/controller_host.c").decode("utf-8")

    def build(label):
        number, mode = label.split("-", 1)
        if not re.fullmatch(r"default|FIELD_[A-Z0-9_]+", mode):
            raise ValueError(f"Unexpected archived controller mode {mode}")
        commit = commits[number]
        folder = (out / label).resolve()
        folder.mkdir(parents=True, exist_ok=True)
        extract(commit, folder, "0" if mode=="default" else mode)
        wrapper = adapter
        if mode == "default":
            wrapper = wrapper.replace("selected_mode = HOST_MODE;", "(void)0;")
        if number in LEGACY_EXTRAS:
            (folder / "stm32f1xx_hal.h").write_text(MOCK_USART, encoding="utf-8")
            extra = []
            for name in LEGACY_EXTRAS[number]:
                (folder / f"{name}.h").write_bytes(git("show", f"{commit}:Inc/{name}.h"))
                (folder / f"{name}.c").write_bytes(git("show", f"{commit}:Src/{name}.c"))
                extra.append(f'#include "{name}.c"')
            wrapper = wrapper.replace('#include "firmware.inc"', '#include "firmware.inc"\n' + "\n".join(extra))
        cfile = folder / "adapter.c"
        cfile.write_text(wrapper, encoding="utf-8")
        target = folder / ("controller.dll" if os.name=="nt" else "controller.so")
        if Path(tool).stem.lower()=="cl":
            command = [tool,"/nologo","/LD","/O2","/std:c11","/utf-8",f"/I{TESTS}",cfile.name,f"/Fe:{target.name}"]
        else:
            command = [tool,"-shared","-fPIC","-O2","-std=gnu11",f"-I{folder}",f"-I{TESTS}",str(cfile),"-o",str(target)]
        result = subprocess.run(command, cwd=folder, env=env, capture_output=True, text=True, errors="replace")
        if result.returncode:
            raise RuntimeError(f"{label} desktop compile failed\n{result.stdout}{result.stderr}")
        return label,target

    with ThreadPoolExecutor(max_workers=jobs) as executor:
        return dict(executor.map(build, modes))
