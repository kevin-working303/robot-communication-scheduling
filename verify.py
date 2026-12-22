"""Rebuild workload fingerprints, verify obligations, replay all logged PPO commands."""
import argparse
import csv
import json
from pathlib import Path
import math
import torch
from robotlink.learning.model import load
from robotlink.settings import config
from robotlink.tasks.workload import Workload
from robotlink.adapters.infer import respond
from benchmark import pool


def verify(root,weights):
    torch.set_num_threads(1)
    model,train=load(weights)
    info=json.loads((root/"counts.json").read_text())
    episodes=list(csv.DictReader((root/"episodes.csv").open()))
    summary=list(csv.DictReader((root/"summary.csv").open()))
    assert len(episodes)==info["episodes"]
    assert len(summary)==info["scenarios"]*info["policies"]
    assert sum(int(x["windows"]) for x in episodes)==info["windows"]
    replays=0
    for name in dict.fromkeys(r["scenario"] for r in summary):
        d=root/name
        c=config(d/"resolved.json")
        other=set(range(train["seed"],train["seed"]+train["updates"]*train["rollouts"]))
        assert not set(c["test_seeds"]).intersection(other)
        for seed in c["test_seeds"]:
            pair=[r for r in episodes if r["scenario"]==name and int(r["seed"])==seed]
            assert len(pair)==info["policies"] and set(c["policies"])=={r["policy"] for r in pair}
            w=Workload(c,c["robots"],seed)
            assert {r["digest"] for r in pair}=={w.digest}
            assert {r['position_scope'] for r in pair}=={'central_server'}
            for frame in w.windows:
                for j in frame.regular+frame.interrupts:
                    if j.kind=='position': assert list(j.targets)==[c['robots']]
                    if j.src<c['robots'] and w.roster['roles'][j.src]=='solo':
                        assert j.kind in ('management','position')
            for k in ("video_parts","image_due","position_pairs","cycles","alert_due","task_due","management_due","P0_due","P1_due","P2_due","event_targets","group_media","suppressed"):
                assert len({r[k] for r in pair})==1
        for saved in (s for s in summary if s["scenario"]==name):
            group=[{k:v if k in ("policy","scenario","split","position_scope","digest")
                     else float(v) if v else None for k,v in x.items()} for x in episodes
                     if x["scenario"]==name and x["policy"]==saved["policy"]]
            calculated=pool(group)
            for k,v in calculated.items():
                if type(v) in (int,float):
                    assert math.isclose(float(saved[k]),v,abs_tol=1e-9),(name,k,v,saved[k])
        rows=(d/"trace.jsonl").read_text().splitlines()
        assert len(rows)==len(w.windows)
        for line in rows:
            record=json.loads(line)
            res=respond(c,record,"ppo",model,record["observation"]["now_us"],True)
            assert res.get('grants')==record['grants'],(name,res.get('reason'))
            valid={(g["id"],g["dst"]) for g in record["grants"] if g["route"]=="DIRECT" and g["eligible"]}
            assert all((z['id'],z['dst']) in valid for z in record['commands'] if z['peer'])
            assert res.get("same_commands") and res.get("same_action"),(name,res.get("reason"),replays)
            replays+=1
        print(name,"verified",len(rows),"replayed",flush=True)
    print("Verified",info["episodes"],"episodes and",replays,"periodic decisions with event handling")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--weights",default="models/policy.pt")
    a=p.parse_args()
    verify(a.out,a.weights)
