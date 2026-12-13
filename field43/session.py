"""Persist trials locally and require explicit confirmation before attachment."""

from contextlib import closing
from datetime import datetime
import json
from pathlib import Path
import sqlite3

from .telemetry import read_log


ROOT = Path(__file__).resolve().parent.parent
LOGS = ROOT.parent / "race-logs37"
FIELD = ROOT.parent / "field-data43"


class Session:
    def __init__(self, path):
        self.path=Path(path)
        self.path.parent.mkdir(parents=True,exist_ok=True)
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("CREATE TABLE IF NOT EXISTS trials (id TEXT PRIMARY KEY, data TEXT NOT NULL, log_key TEXT UNIQUE)")

    def trials(self):
        with closing(sqlite3.connect(self.path)) as db:
            return [json.loads(data) for data, in db.execute("SELECT data FROM trials ORDER BY rowid")]

    def save(self, trial):
        key=str(trial.get("trial_id", "")).strip()
        if not key:
            raise ValueError("시험 번호가 필요합니다")
        trial=dict(trial,trial_id=key)
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("INSERT INTO trials VALUES (?,?,?) ON CONFLICT(id) DO UPDATE SET data=excluded.data,log_key=excluded.log_key",
                       (key,json.dumps(trial,ensure_ascii=False),trial.get("log_key")))
        return trial

    def export(self, path):
        Path(path).write_text(json.dumps({"trials":self.trials()},ensure_ascii=False,indent=2)+"\n",encoding="utf-8")


def mismatch(trial, log):
    substitutions=(("mode","mode"),("expected_boot","boot_id"),("expected_run","run_id"),
                   ("expected_device","device"),("expected_payload_hash",None))
    messages=[]
    for expected, actual in substitutions:
        field=trial.get(expected)
        found=log.metadata.get(actual) if actual else log.digest
        if field not in (None, "") and str(field).strip().casefold()!=str(found).casefold():
            messages.append(f"{expected}: {field} / CSV {found}")
    return messages


def link(trial, log, *, confirm_mismatch=False):
    if any(i["severity"]=="error" for i in log.issues):
        raise ValueError("손상되었거나 식별 정보가 맞지 않는 CSV는 연결할 수 없습니다")
    notes=mismatch(trial,log)
    if notes and not confirm_mismatch:
        raise ValueError("; ".join(notes))
    return dict(trial,log_path=str(log.path.resolve()), log_key=log.key, log_mode=log.metadata.get("mode"),
                device_run=log.metadata.get("run_id"),device_boot=log.metadata.get("boot_id"),link_mismatches=notes)


class Scanner:
    def __init__(self, folder):
        self.folder=Path(folder)
        self.cache={}

    def candidates(self):
        found={}
        errors=[]
        for path in self.folder.glob("*.csv"):
            try:
                s=path.stat()
                signature=(s.st_mtime_ns,s.st_size)
                entry=self.cache.get(path)
                if not entry or entry[0]!=signature:
                    entry=(signature,read_log(path))
                    self.cache[path]=entry
                log=entry[1]
                if any(i["severity"]=="error" for i in log.issues):
                    errors.append(path.name)
                else:
                    item=found.get(log.key)
                    # Prefer the original verified receiver name over copies.
                    if item is None or log.native_name_verified and not item[1].native_name_verified:
                        found[log.key]=(s.st_mtime,log)
            except (OSError,ValueError) as ex:
                errors.append(f"{path.name}: {ex}")
        return sorted(found.values(),key=lambda pair:-pair[0]),errors


def stamp(timestamp):
    return datetime.fromtimestamp(timestamp).strftime("%m-%d %H:%M:%S")
