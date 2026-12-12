"""Record the untouched branch-35 firmware, track, HEX and supplied results."""

import csv
import hashlib
import json
from shutil import copyfile
import subprocess
import sys

from controller import ROOT
from run import git

from .data import read_json, rows, sha
from .legacy import BASE


def verify_unchanged(track, dataset):
    protected=("Inc","Src","Startup","variants","track_model","tests","results/sim35")
    r=subprocess.run(["git","diff","--quiet",BASE,"--",*protected],cwd=ROOT)
    if r.returncode:
        raise ValueError("Branch-35 firmware, tests, track, variants or results differ from the baseline")
    trees={p:git("rev-parse",f"{BASE}:{p}").decode().strip() for p in protected}
    selected=("Src/main.c","Inc/steering35.h","Inc/tuning35.h","Inc/field35.h","Inc/race_timer.h",
              "tests/mock_hal.h","simulator/controller_host.c","simulator/controller35_host.c","variants/safe05/main.c")
    sources={p:hashlib.sha256(git("show",f"{BASE}:{p}")).hexdigest() for p in selected}
    for name in selected:
        if sha(ROOT/name)!=sources[name]:
            raise ValueError(f"Protected source differs on disk: {name}")
    b35=ROOT/"results/sim35"
    result=json.loads((b35/"manifest.json").read_text(encoding="utf-8"))
    if result["track_sha256"]!=track.hashes:
        raise ValueError("Track bytes differ from branch-35 result manifest")
    hexes=json.loads((b35/"hex_manifest.json").read_text(encoding="utf-8"))
    images={}
    for label in ("image","preserved_safe05","preserved_34"):
        source=hexes[label]
        path=ROOT/source["local_path_from_core"]
        actual=sha(path) if path.is_file() else None
        if actual is not None and actual!=source["sha256"]:
            raise ValueError(f"Existing image SHA-256 differs: {label}")
        images[label]={"path_from_core":source["local_path_from_core"], "expected_sha256":source["sha256"],
                       "local_verified":actual is not None}
    archive_results={}
    for name in ("confirmation_scores","holdout_scores","segment_speeds","summary"):
        package=dataset.root/f"branch35_{name}.csv"
        repo=b35/f"{name}.csv"
        with package.open(encoding="utf-8-sig", newline="") as f,repo.open(encoding="utf-8-sig",newline="") as g:
            x,y=csv.reader(f),csv.reader(g)
            equal=list(x)==list(y)
        archive_results[name]=dict(raw_match=sha(package)==sha(repo), csv_match=equal, base_sha256=sha(repo), package_sha256=sha(package))
    return dict(base_commit=BASE,base_tree=git("rev-parse",f"{BASE}^{{tree}}").decode().strip(),
                protected_git_trees=trees,track_sha256=track.hashes,protected_source_sha256=sources,
                existing_hex=images,packaged_branch35_results=archive_results)


def host_regression(out):
    out.mkdir(parents=True,exist_ok=True)
    copyfile(ROOT/"results/sim35/frozen_selection.json",out/"frozen_selection.json")
    subprocess.run([sys.executable,"-X","utf8",str(ROOT/"simulator/verify35.py"),
                    "--commit",BASE,"--output",str(out)],cwd=ROOT,check=True)
    evidence=read_json(out,"verification.json")
    direction=rows(out,"direct_safety.csv")
    min_off=min(float(r["minimum_off_ms"]) for r in direction)
    violations=sum(int(r["violations"]) for r in direction)
    if evidence["source_commit"]!=BASE or min_off<10 or violations:
        raise ValueError("Unexpected branch-35 source or mock direction protection result")
    return dict(evidence,direct_reversals=sum(int(r["reversals"]) for r in direction),
                minimum_direct_off_ms=min_off,direct_violations=violations)
