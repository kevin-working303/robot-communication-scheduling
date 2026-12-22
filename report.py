"""Generate an offline, self-contained mission viewer."""
import argparse
import json
import csv
from pathlib import Path


def render(out,priorities=None):
    def read(file):
        return json.loads((out/file).read_text(encoding="utf-8"))
    with (out/"summary.csv").open() as f:
        summary=[{k:(v if k in ("scenario","policy","split","position_scope") else float(v) if v else None)
                  for k,v in row.items()} for row in csv.DictReader(f)]
    with (out/"episodes.csv").open() as f:
        episodes=list(csv.DictReader(f))
    profiles={}
    for key in dict.fromkeys(x["scenario"] for x in summary):
        profiles[key]=dict(config=read(key+"/resolved.json"),mission=read(key+"/mission.json"))
    sensitivity=[]
    if priorities is not None:
        baseline={(e['scenario'],e['seed']):e['digest'] for e in episodes if e['policy']=='ppo'}
        with (priorities/'episodes.csv').open() as f:
            experiments=list(csv.DictReader(f))
        if any(baseline.get((a['scenario'],a['seed']))!=a['digest'] for a in experiments):
            raise ValueError('Priority experiment is for different workloads')
        with (priorities/'summary.csv').open() as f:
            sensitivity=list(csv.DictReader(f))
    data=json.dumps(dict(sensitivity=sensitivity,counts=read("counts.json"),profiles=profiles,summary=summary,episodes=episodes),
                    ensure_ascii=False,allow_nan=False,separators=(",",":")).replace("<","\\u003c")
    template=(Path(__file__).parent/"templates"/"replay.html").read_text(encoding="utf-8")
    (out/"RobotLink-V5.html").write_text(template.replace("__DATA__",data),encoding="utf-8")
    print("Report",out/"RobotLink-V5.html")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("out",type=Path)
    p.add_argument('--priorities',type=Path)
    args=p.parse_args()
    render(args.out,args.priorities)
