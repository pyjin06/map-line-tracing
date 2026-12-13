"""Inventory and optionally copy the field images already present on disk."""

import hashlib
import json
from pathlib import Path
import shutil

from .session import ROOT


def catalog(destination=None):
    m33=json.loads((ROOT/"results/sim33/hex_manifest.json").read_text(encoding="utf-8"))
    m37=json.loads((ROOT/"results/telemetry37/hex_manifest.json").read_text(encoding="utf-8"))
    m38=json.loads((ROOT/"results/sim38/artifact_manifest.json").read_text(encoding="utf-8"))
    rows=(
        ("29","tests/out/firmware/LED_test.hex",None,"186c98724643eaa2ba54e6e96419d62c69db219c"),
        ("30","tests/out/firmware30/LED_test.hex",None,"7054d9d0e2eaa7ade88f6ba87e74808aed99cc88"),
        ("33",m33["images"]["field"]["local_path_from_core"],m33["images"]["field"]["sha256"],m33["source_commit"]),
        ("37",m37["hex"]["path"],m37["hex"]["sha256"],m37["source_commit"]),
        ("SAFE05",m33["images"]["safe05"]["local_path_from_core"],m33["images"]["safe05"]["sha256"],m33["source_commit"]),
        ("37-archive",m38["hex"]["path"],m38["hex"]["sha256"],m37["source_commit"]),
    )
    evidence=[]
    for label,rel,expected,source in rows:
        path=ROOT/rel
        digest=hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None
        local_snapshot=path.parent/source/"Core"/"Src"/"main.c"
        marker=(path.parent/source).is_dir()
        status="missing" if not digest else "recorded_hash_matches" if expected==digest else "hash_mismatch" if expected else "local_hash_only"
        copied=None
        if destination and digest and status!="hash_mismatch":
            folder=Path(destination)/label
            folder.mkdir(parents=True,exist_ok=True)
            target=folder/path.name
            if target.resolve()!=path.resolve():
                if target.is_file() and hashlib.sha256(target.read_bytes()).hexdigest()!=digest:
                    raise ValueError(f"시험용 폴더에 다른 파일이 이미 있습니다: {target}")
                if not target.exists():
                    shutil.copy2(path,target)
            copied=str(target)
        evidence.append(dict(image=label,path=rel,sha256=digest,recorded_sha256=expected,source_reference=source,
                             local_source_commit_folder=marker,snapshot_main_found=local_snapshot.is_file(),status=status,copied=copied))
    return evidence
