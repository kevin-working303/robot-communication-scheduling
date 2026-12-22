"""Paired demand traces, independent radio/queue state, disjoint training seeds."""
import argparse
import csv
import json
from collections import Counter
from contextlib import ExitStack
from pathlib import Path
from statistics import mean
import torch
from robotlink.env import RobotEnv
from robotlink.learning.model import load
from robotlink.scheduler.policy import decide
from robotlink.settings import config,SERVICES
from robotlink.tasks.workload import Workload

RATIOS={"video":("video_timely","video_parts"),"image":("image_ok","image_due"),
        "position":("position_fresh","position_pairs"),"all_fresh":("position_full","position_checks"),
        "sensor":("sensor_fresh","sensor_pairs"),"management":("management_ok","management_due"),
        "alert":("alert_ok","alert_due"),"notice":("task_ok","task_due"),
        "coordination":("cycle_ok","cycles")}
RATIOS.update({k:(k+'_ok',k+'_due') for k in ('P0','P1','P2')})
RATIOS.update(event_coverage=('event_received','event_targets'),
              grant_rate=('approved','requested'),eligible_rate=('eligible','requested'),
              peer_direct_rate=('peer_direct','peer_sent'))
SAMPLES=("ap_tx","busy","association","useful_mbps","utility","payload_mb",
         "worst_gap_ms","profiles","alert_latency_ms","budget","image_share","direct_fraction")


def dump(path,x):
    path.write_text(json.dumps(x,ensure_ascii=False,allow_nan=False,indent=2))


def save(path,rows):
    with path.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)


def cycles(work,records):
    # No radio obligations for a local-only task. Avoid counting these as automatic wins.
    result=[]
    for event in work.trail:
        if event["kind"]!="complete": continue
        cid=event['object_id']
        rows=[r for r in records if r['object_id']==cid and r['kind'] in ('can','image','claim','complete')]
        if not rows: continue
        assert {'can','claim','complete'}.issubset({r['kind'] for r in rows})
        missing=[r['kind'] for r in rows if not r['complete']]
        result.append(dict(object_id=cid,src=event['src'],ok=not missing,missed=missing))
    return result

def rates(r):
    for k,(a,b) in RATIOS.items():
        r[k]=r[a]/r[b] if r[b] else None
    return r


def score(env,rows,choices):
    def total(k): return sum(x.get(k,0) for x in rows)
    def active(k): return mean(r[k] for r in rows if r["active"])
    jobs=Counter(j.kind for w in env.work.windows for j in w.regular+w.interrupts)
    for k in SERVICES:
        if total(k+"_due")!=jobs[k]: raise AssertionError((k,jobs[k],total(k+"_due")))
    if env.ledger.pending: raise AssertionError("Unresolved obligations")
    flow=cycles(env.work,env.ledger.summary)
    raw={k:total(k) for k in dict.fromkeys(v for pair in RATIOS.values() for v in pair)}
    raw.update(cycle_ok=sum(x["ok"] for x in flow),cycles=len(flow))
    assert (total("coord_ok"),total("coord_due"))==(raw["cycle_ok"],raw["cycles"])
    assert sum(raw[k+"_due"] for k in ("P0","P1","P2"))==sum(jobs.values())
    assert raw["approved"]<=raw["eligible"]<=raw["requested"]
    offered=Counter(x["kind"] for x in env.work.trail)
    r=dict(local_pickups=offered["complete"]-len(flow),can_notices=jobs['can'],
           suppressed=sum(offered[z] for z in ('detected','person','obstacle'))-jobs['can']-jobs['person']-jobs['obstacle'],
           group_media=sum(len(j.targets)>1 for w in env.work.windows for j in w.regular if j.kind in ('image','video')),
           windows=len(rows),detected=offered["detected"],claims=offered["claim"],
           persons=jobs["person"],obstacles=jobs["obstacle"],video_chunks=jobs["video"],
           **raw,ap_tx=active("ap_tx"),busy=active("busy"),association=active("associated"),
           useful_mbps=total("useful_bytes")*8/(len(rows)*env.work.dt),utility=total("reward")/len(rows),
           payload_mb=total("bytes")/1e6,
           worst_gap_ms=env.ledger.max_streak*env.c["tick_ms"],
           profiles=len({tuple(x.values()) for x in choices}),
           alert_latency_ms=total("alert_latency_sum")/total("alert_ok") if total("alert_ok") else None,
           budget=mean(x['budget'] for x in choices),image_share=mean(x['image_share'] for x in choices),
           direct_fraction=total("direct")/max(total("packets"),1))
    return rates(r),flow


def pool(group):
    r={k:group[0][k] for k in ("scenario","policy","robots","split","position_scope")}
    r["seeds"]=len(group)
    for k in group[0]:
        if k in r or k in ("digest","seed") or k in RATIOS: continue
        valid=[row[k] for row in group if row[k] is not None]
        r[k]=(mean(valid) if k in SAMPLES else sum(valid)) if valid else None
    return rates(r)


def write_trace(out,c,e,flow,seed):
    root=out/c["profile"]
    root.mkdir()
    dump(root/"resolved.json",c)
    frames=[]
    with (root/"trace.jsonl").open("w") as f:
        for w,x in zip(e.work.windows,e.log):
            f.write(json.dumps(x,allow_nan=False,separators=(",",":"))+"\n")
            if w.active:
                fb=x["feedback"]
                counts=Counter(j.kind for j in w.regular+w.interrupts)
                frames.append(dict(grants=x["grants"],xy=w.xy.round(3).tolist(),state=w.state,policy=x["policy"],
                    counts=dict(counts),feedback={k:fb.get(k,0) for k in ("busy","ap_tx","control",
                    "backlog","position_full","direct","packets","video_parts","video_timely")}))
    dump(root/"mission.json",dict(seed=seed,roster=e.work.roster,map=e.work.map,events=e.work.trail,frames=frames,
                                    deliveries=e.ledger.summary,cycles=flow))


def run(args):
    torch.set_num_threads(1)
    defaults=config(engine=args.config)
    names=args.only or defaults["eval_scenarios"]
    cases=[config(k,args.config) for k in names]
    seeds=defaults["test_seeds"]
    model,trained=load(args.weights)
    train_range=range(trained["seed"],trained["seed"]+trained["updates"]*trained["rollouts"])
    if set(seeds).intersection(train_range) or not seeds or len(seeds)!=len(set(seeds)):
        raise ValueError("Seeds must be independent and unique")
    policies=defaults["policies"]
    if "ppo" not in policies or len(policies)!=len(set(policies)):
        raise ValueError("Include the joint policy and unique controllers")
    out=args.out
    out.mkdir(parents=True,exist_ok=False)
    dump(out/"settings.json",defaults)
    records,summary=[],[]
    for c in cases:
        name=c["profile"]
        for seed in seeds:
            n=c["robots"]
            work=Workload(c,n,seed)
            with ExitStack() as ctx:
                envs={k:ctx.enter_context(RobotEnv(c,workload_factory=lambda *_:work)) for k in policies}
                frames={k:[] for k in policies}
                choices={k:[] for k in policies}
                for k,e in envs.items():
                    _,meta=e.reset(seed=seed,options={"trace":seed==seeds[0] and k=="ppo"})
                    assert meta["digest"]==work.digest
                for t in range(len(work.windows)):
                    for k,e in envs.items():
                        e.submit(decide(e.obs,k,model))
                    for k,e in envs.items():
                        _,_,done,_,row=e.collect()
                        frames[k].append(row)
                        if row["active"]: choices[k].append(e.policy)
                        assert done==(t==len(work.windows)-1)
                for k,e in envs.items():
                    r,flow=score(e,frames[k],choices[k])
                    records.append(dict(scenario=name,policy=k,seed=seed,robots=n,digest=work.digest,
                         split="training_profile" if name in trained["train_scenarios"] else "held_out",
                         position_scope=c["services"]["position"]["recipients"],**r))
                    if e.trace: write_trace(out,c,e,flow,seed)
            print(name,seed,len(records),"episodes",flush=True)
        for k in policies:
            summary.append(pool([r for r in records if r["scenario"]==name and r["policy"]==k]))
        save(out/"episodes.csv",records)
        save(out/"summary.csv",summary)
    dump(out/"counts.json",dict(episodes=len(records),windows=sum(x["windows"] for x in records),
        scenarios=len(names),seeds=len(seeds),policies=len(policies)))
    from report import render
    render(out)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--config",default="config/engine.yaml")
    p.add_argument("--weights",default="models/policy.pt")
    p.add_argument("--only",nargs="+")
    p.add_argument("--out",type=Path,required=True)
    run(p.parse_args())
