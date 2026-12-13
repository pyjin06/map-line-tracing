"""Render offline figures from the tracked 41 CSVs."""

import csv
from html import escape
from pathlib import Path
import argparse

ROOT=Path(__file__).resolve().parents[1]
COLORS=["#16628d","#bd562e","#23816b","#8c4e9d"]


def csv_rows(path):
    with path.open(encoding="utf-8",newline="") as f:
        return list(csv.DictReader(f))


def axes(title,label,xlabels,yticks,px,py):
    frame=['<svg xmlns="http://www.w3.org/2000/svg" width="930" height="395" viewBox="0 0 930 395">',
           '<rect width="930" height="395" fill="white"/>',
           '<g font-family="system-ui,sans-serif" font-size="13" fill="#20364a">',
           f'<text x="68" y="31" font-size="22">{escape(title)}</text>',
           f'<text x="470" y="331" text-anchor="middle">{escape(label)}</text>']
    for val,text in xlabels:
        x=px(val)
        frame.append(f'<path d="M {x:.1f} 60 v 229" stroke="#edf1f6"/>')
        frame.append(f'<text x="{x:.1f}" y="308" text-anchor="middle">{text}</text>')
    for val in yticks:
        y=py(val)
        frame.append(f'<path d="M 68 {y:.1f} h 794" stroke="#dbe6ee"/>')
        frame.append(f'<text x="57" y="{y+4:.1f}" text-anchor="end">{val}</text>')
    return frame


def plot(out,data,frame,px,py):
    for i,(name,values) in enumerate(data):
        color=COLORS[i]
        line=" ".join(f"{px(x):.2f},{py(y):.2f}" for x,y in values)
        frame.append(f'<polyline fill="none" stroke="{color}" stroke-width="2.4" points="{line}"/>')
        if len(values)<30:
            for x,y in values:
                frame.append(f'<circle cx="{px(x):.1f}" cy="{py(y):.1f}" r="3.0" fill="{color}"/>')
        x=69+i*267
        frame.append(f'<path d="M{x} 365 h 20" stroke="{color}" stroke-width="3"/>')
        frame.append(f'<text x="{x+27}" y="369">{escape(name)}</text>')
    frame.append('</g></svg>')
    out.write_text("\n".join(frame)+"\n",encoding="utf-8",newline="\n")


def profile(out):
    rows=csv_rows(out/"speed_profile.csv")
    x=lambda a:68+794*float(a)/4387.052
    y=lambda a:289-229*(float(a)-125)/(399-125)
    data=[(key,[(float(r["s_px"]),int(r[col])) for r in rows[::4]]) for key,col in
          (("39 nominal", "pwm_nominal"),("39 common","pwm_common"),("Nominal ±50 px minimum","pwm_nominal_range50"))]
    grid=axes("Forward PWM ceilings · nominal inverse map","Ordered map distance (px)",
              [(k,k) for k in (0,650,1440,2120,2760,3800)],(150,200,250,300,350,399),x,y)
    plot(out/"speed_profile.svg",data,grid,x,y)


def sensitivity(out):
    rows=csv_rows(out/"position_sensitivity_scores.csv")
    names=list(dict.fromkeys(r["mode"] for r in rows))
    n_bias={}
    for n in (10,25,50,75,100):
        n_bias[f"plus{n}"]=n
        n_bias[f"minus{n}"]=-n
    n_bias["exact"]=0
    x=lambda a:68+794*(float(a)+100)/200
    n=int(rows[0]["runs"])
    assert all(int(r["runs"])==n for r in rows)
    y=lambda a:289-229*float(a)/n
    data=[]
    for name in names:
        values=sorted((n_bias[r["error"]],int(r["normal"])) for r in rows
                      if r["mode"]==name and r["error"] in n_bias)
        data.append((name,values))
    grid=axes(f"Normal finishes out of {n} shared cases","Signed progress bias (map px)",
              [(i,i) for i in (-100,-75,-50,-25,-10,0,10,25,50,75,100)],range(0,n+1,max(1,n//4)),x,y)
    plot(out/"position_sensitivity.svg",data,grid,x,y)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--output",type=Path,default=ROOT/"results/sim41")
    args=p.parse_args()
    profile(args.output)
    sensitivity(args.output)
