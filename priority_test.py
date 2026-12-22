"""Paired deployment sensitivity test with unchanged checkpoint, request trace and radio seeds."""
import argparse
import csv
from copy import deepcopy
from pathlib import Path
import torch
from benchmark import pool,score,save
from robotlink.env import RobotEnv
from robotlink.learning.model import load
from robotlink.scheduler.policy import decide
from robotlink.tasks.workload import Workload
from robotlink.settings import config

def run(root,weights,out):
    torch.set_num_threads(1)
    model,_=load(weights)
    c=config(root/'factory_busy'/'resolved.json')
    ref={int(r['seed']):r for r in csv.DictReader((root/'episodes.csv').open())
         if r['scenario']==c['profile'] and r['policy']=='ppo'}
    rows=[]
    for seed in c['test_seeds']:
        for mode,im,vid in [('equal','P1','P1'),('image_first','P1','P2'),('video_first','P2','P1')]:
            case=deepcopy(c)
            case['priority']['traffic'].update(video=vid,image=im)
            with RobotEnv(case) as e:
                _,info=e.reset(seed=seed)
                assert info['digest']==ref[seed]['digest']
                frames,choices=[],[]
                for _ in e.work.windows:
                    m=e.step(decide(e.obs,'ppo',model))[4]
                    frames.append(m)
                    if m['active']: choices.append(e.policy)
                metrics,_=score(e,frames,choices)
                if mode=='equal':
                    for key in ('video','image','management','coordination','ap_tx','busy','alert','cycle_ok'):
                        assert abs(metrics[key]-float(ref[seed][key]))<1e-9
                rows.append(dict(scenario=case['profile'],policy=mode,seed=seed,digest=info['digest'],
                                 robots=case['robots'],split='sensitivity',position_scope='central_server',**metrics))
    groups=[pool([r for r in rows if r['policy']==p]) for p in ('equal','image_first','video_first')]
    out.mkdir(exist_ok=False,parents=True)
    save(out/'episodes.csv',rows)
    save(out/'summary.csv',groups)
    for g in groups:
        print(g['policy'],g['cycle_ok'],g['cycles'],*(f"{k}={g[k]:.2%}" for k in ('image','video','management','alert','ap_tx')))

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--weights',default='models/policy.pt')
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    run(a.root,a.weights,a.out)
