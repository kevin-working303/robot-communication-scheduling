"""Stand-alone mission and request export. No network traffic or model required."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path
from robotlink.settings import config
from robotlink.tasks.workload import Workload
from robotlink.communication.contracts import Request
from robotlink.communication.recipients import FleetPlan,validate_scope


def validate(path,n,c=None):
    plan=FleetPlan(c,n) if c else None
    keys=set()
    counts=Counter()
    with path.open() as f:
        for i,line in enumerate(f,1):
            try:
                raw=json.loads(line)
                if set(raw)!=set(Request.__dataclass_fields__):
                    raise ValueError("Unexpected or missing request fields")
                r=Request(**raw).check(n)
                if c: validate_scope(c,n,r,plan)
                if r.id in keys:
                    raise ValueError("Repeated request ID")
                keys.add(r.id)
                counts[r.kind]+=1
            except (ValueError,TypeError) as e:
                raise ValueError(f"Line {i} - {e}") from e
    if not counts:
        raise ValueError("Empty input")
    return counts


def export(c,seed,out):
    w=Workload(c,c["robots"],seed)
    out.mkdir(exist_ok=False,parents=True)
    def save(name,obj):
        (out/name).write_text(json.dumps(obj,ensure_ascii=False,allow_nan=False,indent=2))
    save("resolved.json",c)
    save("roster.json",w.roster)
    save("map.json",w.map)
    save("events.json",w.trail)
    first={}
    with (out/"requests.jsonl").open("w") as f,(out/"trajectory.csv").open("w",newline="") as tr:
        csvout=csv.writer(tr)
        csvout.writerow(["time_ms","robot","x_m","y_m","state"])
        for t,frame in enumerate(w.windows):
            if frame.active:
                for i,(x,y) in enumerate(frame.xy):
                    csvout.writerow([t*c["tick_ms"],i,x,y,frame.state["phases"][i]])
            for r in sorted(frame.regular+frame.interrupts,key=lambda x:x.created_us):
                row=r.record()
                first.setdefault((r.kind,r.trigger),row)
                f.write(json.dumps(row,allow_nan=False)+"\n")
    save("examples.json",list(first.values()))
    counts=validate(out/"requests.jsonl",c["robots"],c)
    save("manifest.json",dict(seed=seed,digest=w.digest,requests=counts,
                              events=Counter(x["kind"] for x in w.trail)))
    return counts


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--config",default="factory_default",help="Profile name or YAML overlay path")
    p.add_argument("--seed",type=int,default=12821)
    op=p.add_mutually_exclusive_group(required=True)
    op.add_argument("--out",type=Path)
    op.add_argument("--validate",type=Path)
    a=p.parse_args()
    c=config(a.config)
    print(validate(a.validate,c["robots"],c) if a.validate else export(c,a.seed,a.out))
