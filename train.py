"""PPO with joint masked actions, parallel persistent sims, and terminal deadline accounting."""
import argparse
import csv
import json
from pathlib import Path
from time import monotonic

import numpy as np
import torch
from robotlink.env import RobotEnv
from robotlink.settings import config
from robotlink.learning.model import Policy, batch


def rollout(model, envs, seeds, cfg):
    obs = [env.reset(seed=int(seed))[0] for env,seed in zip(envs, seeds)]
    states, actions, logp, values, rewards, measurements = [], [], [], [], [], []
    for _ in range(len(envs[0].work.windows)):
        a, lp, v = model.act(obs, greedy=False)
        states.extend(obs)
        actions.append(a)
        logp.append(lp)
        values.append(v)
        for env, act in zip(envs, a):
            env.submit(act)
        results = [env.collect() for env in envs]
        obs = [r[0] for r in results]
        rewards.append([r[1] for r in results])
        measurements.extend([r[4] for r in results])
    # Every obligation is settled in the drain phase.
    values.append(np.zeros(len(envs)))
    adv = np.zeros_like(rewards)
    tail = 0.
    for i in reversed(range(len(rewards))):
        # Keep value targets small relative to the normalized policy loss.
        delta = np.array(rewards[i]) * 0.1 + cfg["gamma"]*values[i+1] - values[i]
        tail = adv[i] = delta + cfg["gamma"]*cfg["gae_lambda"]*tail
    returns = (adv+np.asarray(values[:-1])).flatten()
    return (states, np.concatenate(actions), np.concatenate(logp), adv.flatten(), returns), measurements


def optimize(model, opt, data, cfg, device):
    states, acts, old_lp, advantages, targets = data
    states = batch(states, device)
    a = torch.as_tensor(acts, device=device)
    lp, adv, targets = [torch.tensor(x, dtype=torch.float32, device=device)
                        for x in (old_lp, advantages, targets)]
    adv = (adv-adv.mean())/(adv.std(unbiased=False)+1e-8)
    stats = []
    for _ in range(cfg["epochs"]):
        for ix in torch.randperm(len(a), device=device).split(cfg["minibatch"]):
            dist, val = model({k: v[ix] for k, v in states.items()})
            logratio = dist.log_prob(a[ix]).sum(-1)-lp[ix]
            ratio = logratio.exp()
            clip = cfg["clip"]
            pg = -torch.minimum(ratio*adv[ix], ratio.clamp(1-clip,1+clip)*adv[ix]).mean()
            vf = torch.nn.functional.smooth_l1_loss(val, targets[ix])
            valid = states["mask"][ix].sum(-1)>1
            ent = (dist.entropy().sum(1)/valid.sum(1).clamp(min=1)).mean()
            loss = pg + .5*vf - cfg["entropy"]*ent
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), .5, error_if_nonfinite=True)
            opt.step()
            stats.append([pg.item(), vf.item(), ent.item(), ((ratio-1)-logratio).mean().item()])
    return np.mean(stats, axis=0)


def train(c, out, device,engine):
    curriculum=[config(name,engine) for name in c["train_scenarios"]]
    if len(curriculum)==0 or c["updates"]<len(curriculum):
        raise ValueError("Each training profile needs at least one rollout")
    if any(x["steps"]!=c["steps"] or x["tick_ms"]!=c["tick_ms"] for x in curriculum):
        raise ValueError("The policy clock and horizon must match")

    out.mkdir(exist_ok=False, parents=True)
    (out/"config.json").write_text(json.dumps(c, indent=2))
    (out/"curriculum.json").write_text(json.dumps(curriculum,indent=2,ensure_ascii=False))
    torch.manual_seed(c["seed"])
    torch.set_num_threads(1)
    model = Policy(c["hidden"]).to(device)
    opt = torch.optim.Adam(model.parameters(), lr=c["lr"], eps=1e-5)
    started = monotonic()
    with (out/"training.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        keys = ["reward","control","busy","ap_tx","backlog","bundles","direct"]
        writer.writerow(["update","scenario","robots","steps","seconds",*keys,"actor","critic","entropy","approx_kl"])
        for k in range(c["updates"]):
            train_cfg=curriculum[k%len(curriculum)]
            n=train_cfg["robots"]
            envs = [RobotEnv(train_cfg,n) for _ in range(c["rollouts"])]
            seeds = c["seed"]+k*len(envs)+np.arange(len(envs))
            try:
                data, info = rollout(model, envs, seeds, c)
            finally:
                for env in envs:
                    env.close()
            metrics = optimize(model, opt, data, c, device)
            summary = [np.mean([row[key] for row in info]) for key in keys]
            writer.writerow([k+1,train_cfg["profile"],n,(k+1)*len(info),round(monotonic()-started,2),*summary,*metrics])
            f.flush()
            if (k+1)%5 == 0 or k+1 == c["updates"] or k == 0:
                torch.save({"weights":model.state_dict(), "config":c, "update":k+1}, out/"pending.pt")
                (out/"pending.pt").replace(out/"policy.pt")
                print(f"update {k+1:3}/{c['updates']} | n={n} | reward {summary[0]:.3f} | "
                      f"management {summary[1]:.1%} | {monotonic()-started:.0f}s",flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--config", default="config/engine.yaml")
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--device", default="cpu")
    p.add_argument("--updates", type=int)
    args = p.parse_args()
    cfg = config(engine=args.config)
    if args.updates:
        cfg["updates"] = args.updates
    train(cfg, args.out, args.device,args.config)
