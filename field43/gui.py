"""Windows field notebook. Scanning never attaches logs or touches the MCU."""

from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import sqlite3
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import webbrowser

from .session import FIELD, LOGS, ROOT, Scanner, Session, link, mismatch, stamp
from .telemetry import METERS, read_log


FIELDS=(
    ("trial_id","시험 번호",()),("branch","브랜치",()),("image","HEX 이름/해시",()),
    ("mode","주행·계측 모드",("BC300","U-TURN","ENC-L","ABC","AC","BC399","ADAPTIVE","ENC","TREND","MAP-U",*METERS)),
    ("finish_setting","결승 설정",("22","28 실험","기타")),("oled","OLED 기록",()),
    ("race_result","완주 결과",("미확인","정상 완주","실패","계측")),("failure","실패 구간/원인",()),
    ("battery","배터리 상태/전압",()),("start","출발 정렬",()),
    ("encoder_status","엔코더 보정",("미확인","미보정","1m 계측","보정 완료")),
    ("counts","TIM2~5 1m 부호 카운트",()),("video_path","동영상 파일",()),("pose_csv","영상 좌표 CSV",()),
    ("notes","메모",()),("expected_boot","예상 boot (선택)",()),("expected_run","예상 run (선택)",()),
)


class App:
    def __init__(self, root, session, logs, watch=True):
        self.root,self.session,self.scanner=root,session,Scanner(logs)
        self.root.title("43번 현장 시험 기록")
        self.root.minsize(840,620)
        self.vars={k:tk.StringVar() for k,_,_ in FIELDS}
        self.status=tk.StringVar()
        self.attached=tk.StringVar()
        self.pool=ThreadPoolExecutor(max_workers=1)
        self.future=None
        self.paths={}
        self.data={}
        self.watch=watch
        root.protocol("WM_DELETE_WINDOW",self.close)
        outer=ttk.Frame(root,padding=12)
        outer.pack(fill="both",expand=True)
        outer.columnconfigure(1,weight=1)
        outer.rowconfigure(1,weight=1)
        ttk.Label(outer,text="실차 시험 기록",font=("Segoe UI",18,"bold")).grid(row=0,columnspan=2,sticky="w")
        left=ttk.Frame(outer,padding=(0,8,10,0))
        left.grid(row=1,column=0,sticky="nsw")
        ttk.Label(left,text="저장된 시험").pack(anchor="w")
        self.trials=tk.Listbox(left,width=23,height=17,exportselection=False)
        self.trials.pack(fill="y",expand=True)
        ttk.Button(left,text="선택한 시험 열기",command=self.open_trial).pack(fill="x")
        self.trials.bind("<Double-Button-1>",lambda _:self.open_trial())
        ttk.Button(left,text="새 시험",command=self.new).pack(fill="x")
        right=ttk.Frame(outer,padding=(0,8,0,0))
        right.grid(row=1,column=1,sticky="nsew")
        right.columnconfigure(1,weight=1)
        right.columnconfigure(3,weight=1)
        for i,(k,label,choices) in enumerate(FIELDS):
            row,col=divmod(i,2)
            ttk.Label(right,text=label).grid(row=row,column=col*2,sticky="w",padx=(0,6),pady=2)
            opts=dict(textvariable=self.vars[k],width=18)
            box=ttk.Combobox(right,values=choices,**opts) if choices else ttk.Entry(right,**opts)
            box.grid(row=row,column=col*2+1,sticky="ew",padx=(0,8),pady=2)
        row=(len(FIELDS)+1)//2
        controls=ttk.Frame(right)
        controls.grid(row=row,columnspan=4,sticky="ew",pady=7)
        for name,action in (("시험 저장",self.save),("HEX 해시",self.choose_hex),("영상 선택",lambda:self.choose("video_path")),
                            ("좌표 CSV",lambda:self.choose("pose_csv")),("동기화·고급",self.advanced),("JSON 내보내기",self.export)):
            ttk.Button(controls,text=name,command=action).pack(side="left")
        ttk.Label(right,textvariable=self.attached,wraplength=590).grid(row=row+1,columnspan=4,sticky="w")
        ttk.Label(right,text="37번 수신 로그 · 연결할 파일을 선택하세요").grid(row=row+2,columnspan=4,sticky="w",pady=(8,0))
        self.logs=tk.Listbox(right,height=6,exportselection=False)
        self.logs.grid(row=row+3,columnspan=4,sticky="nsew")
        right.rowconfigure(row+3,weight=1)
        buttons=ttk.Frame(right)
        buttons.grid(row=row+4,columnspan=4,sticky="w",pady=6)
        for name,action in (("선택한 로그 연결",self.attach),("다른 CSV 찾기",lambda:self.attach(browse=True)),
                            ("로그 연결 해제",self.detach),("시험 리포트 열기",self.report)):
            ttk.Button(buttons,text=name,command=action).pack(side="left")
        ttk.Label(outer,textvariable=self.status,wraplength=830).grid(row=2,columnspan=2,sticky="ew",pady=(6,0))
        self.refresh_trials()
        self.new()
        if watch:
            self.scan()

    def clear_and_show(self,data):
        self.data=dict(data)
        self.loaded_id=data.get("trial_id")
        for key,var in self.vars.items():
            val=data.get(key,"")
            if key=="counts":
                val=" ".join(map(str,data.get("encoder_counts_1m") or ()))
            var.set(val)
        self.attached.set("연결 CSV · "+data["log_path"] if data.get("log_path") else "연결 CSV 없음")

    def new(self):
        self.clear_and_show({"branch":"37","finish_setting":"22","race_result":"미확인","encoder_status":"미확인"})

    def refresh_trials(self):
        self.saved=self.session.trials()
        self.trials.delete(0,"end")
        for row in self.saved:
            self.trials.insert("end",f'{row["trial_id"]}  {row.get("mode", "")}')

    def open_trial(self):
        if self.trials.curselection():
            self.clear_and_show(self.saved[self.trials.curselection()[0]])

    def form(self):
        data={**self.data,**{k:var.get().strip() for k,var in self.vars.items() if k!="counts"}}
        counts=self.vars["counts"].get().replace(","," ").split()
        data["encoder_counts_1m"]=[int(n) for n in counts] if counts else None
        if data["encoder_counts_1m"] is not None:
            from .motion import Calibration
            Calibration.from_trial(data)
        return data

    def save(self):
        try:
            data=self.form()
            existing=next((r for r in self.saved if r["trial_id"]==data["trial_id"]),None)
            if existing and self.loaded_id!=data["trial_id"] and not messagebox.askyesno("시험 덮어쓰기", "이 시험 번호의 기록을 바꿀까요?"):
                return None
            if data.get("log_path"):
                current=read_log(data["log_path"])
                if current.key!=data.get("log_key"):
                    raise ValueError("연결한 CSV 내용이 바뀌었습니다. 다시 연결하세요.")
                notes=mismatch(data,current)
                if any(n not in data.get("link_mismatches",[]) for n in notes):
                    raise ValueError("CSV와 시험 정보가 다릅니다. 연결을 해제하거나 다시 확인하세요.\n"+"\n".join(notes))
            self.data=self.session.save(data)
            self.loaded_id=self.data["trial_id"]
        except (OSError,ValueError,sqlite3.Error) as ex:
            messagebox.showerror("저장 실패",str(ex))
            return None
        self.refresh_trials()
        self.status.set(f'시험 {self.data["trial_id"]} 저장')
        return self.data

    def choose(self,key):
        path=filedialog.askopenfilename()
        if path:
            self.vars[key].set(path)

    def choose_hex(self):
        filename=filedialog.askopenfilename(filetypes=[("Intel HEX","*.hex")])
        if filename:
            p=Path(filename)
            self.vars["image"].set(f"{p.name} {hashlib.sha256(p.read_bytes()).hexdigest()}")

    def scan(self):
        if self.future is None:
            self.future=self.pool.submit(self.scanner.candidates)
            self.root.after(200,self.scan)
            return
        if not self.future.done():
            self.root.after(200,self.scan)
            return
        try:
            found,errors=self.future.result()
            selection=self.logs.curselection()
            old=self.paths.get(selection[0]) if selection else None
            owned={r.get("log_key"):r.get("trial_id") for r in self.saved}
            self.paths={i:log.path for i,(_,log) in enumerate(found)}
            self.logs.delete(0,"end")
            for i,(t,log) in enumerate(found):
                m=log.metadata
                suffix=f" · 시험 {owned[log.key]}" if log.key in owned else ""
                self.logs.insert("end",f'{stamp(t)}  {m["mode"]}  boot {m["boot_id"]} / run {m["run_id"]}  {log.digest[:8]}{suffix}')
                if log.path==old:
                    self.logs.selection_set(i)
            if errors:
                self.status.set(f"손상 또는 읽기 실패 {len(errors)}개 · {errors[0]}")
            elif not found:
                self.status.set(f"CSV 대기 중 · {self.scanner.folder}")
        except (OSError,ValueError) as ex:
            self.status.set(str(ex))
        self.future=None
        self.root.after(2200,self.scan)

    def attach(self,browse=False):
        if browse:
            path=filedialog.askopenfilename(filetypes=[("CSV","*.csv")])
        else:
            current=self.logs.curselection()
            path=self.paths.get(current[0]) if current else None
        if not path:
            return
        try:
            log=read_log(path)
            draft=self.form()
            notes=mismatch(draft,log)
            if notes and not messagebox.askyesno("시험·파일 정보 불일치","\n".join(notes)+"\n이 CSV를 수동 연결할까요?"):
                return
            self.data=link(draft,log,confirm_mismatch=bool(notes))
            self.attached.set("연결 CSV · "+str(log.path))
            if self.vars["trial_id"].get().strip():
                self.save()
            else:
                self.status.set("CSV를 골랐습니다. 시험 번호를 입력하고 저장하세요.")
        except (OSError,ValueError) as ex:
            messagebox.showerror("연결 실패",str(ex))

    def detach(self):
        for key in ("log_path","log_key","log_mode","device_run","device_boot","link_mismatches"):
            self.data.pop(key,None)
        self.attached.set("연결 CSV 없음 · 변경을 저장하세요")

    def advanced(self):
        win=tk.Toplevel(self.root)
        win.title("보정 그룹 · 영상 동기화 · 바닥 기준점")
        fields={"vehicle_id":"","session_id":"","battery_group":"","role":"","sync_anchors":[],
                "floor_points":[],"geometry":{},"manual_segments":[],"auto_pose_reviewed":False,
                "expected_device":"","expected_payload_hash":""}
        text=tk.Text(win,width=75,height=19)
        text.pack(fill="both",expand=True)
        text.insert("1.0",json.dumps(fields|{k:self.data[k] for k in fields if k in self.data},ensure_ascii=False,indent=2))

        def apply():
            try:
                values=json.loads(text.get("1.0","end"))
                if not isinstance(values,dict) or set(values)-set(fields)-{"pose_uncertainty_ms","floor_heading_deg_at_start","pose_csv"}:
                    raise ValueError("지원하는 고급 항목을 사용하세요")
                if values.get("sync_anchors"):
                    from .video import synchronize
                    synchronize(values["sync_anchors"])
                self.data.update(values)
                win.destroy()
            except (ValueError,TypeError,KeyError,ImportError) as ex:
                messagebox.showerror("설정 확인",str(ex),parent=win)

        ttk.Button(win,text="적용",command=apply).pack(side="right")
        ttk.Button(win,text="입력 예시",command=lambda:webbrowser.open((ROOT/"field43/examples/session.json").as_uri())).pack(side="left")

    def export(self):
        path=filedialog.asksaveasfilename(defaultextension=".json",initialfile="session.json")
        if path:
            self.session.export(path)

    def report(self):
        data=self.save()
        if not data or not data.get("log_path"):
            self.status.set("CSV를 연결한 뒤 리포트를 만들 수 있습니다")
            return
        try:
            from .model import load_trial
            from .report import analyze,key_for_directory
            name=key_for_directory(data["trial_id"])+"-"+hashlib.sha256(data["trial_id"].encode()).hexdigest()[:8]
            report=analyze(load_trial(data),FIELD/"reports"/name)
            webbrowser.open(report.resolve().as_uri())
            self.status.set(f"리포트 저장 · {report}")
        except (ValueError,OSError,KeyError,ImportError) as ex:
            messagebox.showerror("리포트 생성 실패",str(ex))

    def close(self):
        self.pool.shutdown(wait=False,cancel_futures=True)
        self.root.destroy()


def launch(db,logs):
    root=tk.Tk()
    App(root,Session(db),logs)
    root.mainloop()
