"""JSON Lines scheduling advice and deterministic replay, no NIC operations."""
import argparse
from contextlib import nullcontext
import json
import sys
import time
import torch
from robotlink.settings import config,check,EVENTS
from robotlink.learning.observation import Observation
from robotlink.communication.contracts import Request
from robotlink.learning.model import load
from robotlink.scheduler.policy import decide,grants
from robotlink.communication.recipients import FleetPlan,validate_scope
import numpy as np
from robotlink.scheduler.dispatch import plan,interrupts
from robotlink.scheduler.priority import event_commands


def fail(reason):
    return dict(status="fallback",management="AP",preserve_required_services=True,
                commands=[],reason=str(reason))


def respond(c,data,policy,model,now,replay=False):
    try:
        if not isinstance(data,dict):
            raise ValueError("Expected an object")
        origin=data.get('mission_start_us',0)
        if c['mission']['windows'] and not replay and now>=10**12 and 'mission_start_us' not in data:
            raise ValueError('Supply mission_start_us for a timed mission')
        if "interrupt" in data:
            # Central AP-only interrupt policy. No client-supplied route.
            n=data["robots"]
            if n!=c['robots']: raise ValueError('Fleet size mismatch')
            check(c,n)
            j=Request(**data["interrupt"]).check(n)
            if j.kind not in EVENTS or not j.created_us<=now<j.deadline_us:
                raise ValueError("Expired or invalid event")
            if now+c["event_dispatch_us"]>=j.deadline_us:
                raise ValueError("Insufficient dispatch time")
            if data.get('mode','ap')!='ap':
                raise ValueError('Event path is AP only')
            plan0=FleetPlan(c,n)
            xy=None
            if plan0.roles[j.src]=='nearby' and j.kind in ('person','obstacle','can'):
                xy=np.asarray(data['event_xy'],dtype=float)
                if xy.shape!=(n,2) or not np.isfinite(xy).all():
                    raise ValueError('Expected valid event-time positions for local notifications')
            validate_scope(c,n,j,plan0,xy,origin)
            out=event_commands(c,n,j.created_us,j)
            return dict(status="event",management="AP",origin_us=now,expires_us=j.deadline_us,
                        commands=[z.record(n) for z in out])
        state=data.get("observation",data)
        if len(state['xy'])!=c['robots']: raise ValueError('Fleet size mismatch')
        check(c,len(state["xy"]))
        stamp=state["now_us"]
        if not 0<=now-stamp<c["tick_ms"]*1000:
            raise ValueError("Stale or future observation")
        o=Observation.read(c,state)
        roster=FleetPlan(c,o.n)
        for p in o.queue:
            validate_scope(c,o.n,p.job,roster,origin_us=origin)
        if not o.associated.all():
            raise ValueError("Check AP association")
        mg=[(p.job.src,p.job.targets[0]) for p in o.queue if p.job.kind=="management"]
        if sorted(mg)!=sorted([(i,o.n) for i in range(o.n)]+[(o.n,i) for i in range(o.n)]):
            raise ValueError("Missing or duplicate status/configuration")
        action=decide(o,policy,model)
        settings,base=plan(o,action)
        result=dict(status="advice",origin_us=o.now,expires_us=o.now+o.dt,
                    management="AP",policy=settings,grants=list(grants(o,action)))
        if replay:
            events=[Request(**e).check(o.n) for e in data.get("arrivals",[])]
            for j in events: validate_scope(c,o.n,j,roster,origin_us=origin)
            base=sorted(base+interrupts(o,settings,events),key=lambda z:z.offset_us)
            result["same_action"]=action.action.tolist()==data.get("action")
        result["commands"]=[z.record(o.n) for z in base]
        if replay:
            result["same_commands"]=result["commands"]==data.get("commands")
        return result
    except (ValueError,KeyError,TypeError,IndexError,OverflowError,RuntimeError,AttributeError) as e:
        return fail(e)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--config",default="factory_default")
    p.add_argument("--weights",default="models/policy.pt")
    p.add_argument("--policy",default="ppo")
    p.add_argument("--replay")
    a=p.parse_args()
    c=config(a.config)
    torch.set_num_threads(1)
    model=load(a.weights)[0] if a.policy.startswith("ppo") else None
    with (open(a.replay) if a.replay else nullcontext(sys.stdin)) as lines:
        for line in lines:
            try:
                data=json.loads(line)
                now=data["observation"]["now_us"] if a.replay else time.time_ns()//1000
                result=respond(c,data,a.policy,model,now,bool(a.replay))
            except (ValueError,TypeError,KeyError,IndexError) as e:
                result=fail(e)
            print(json.dumps(result,allow_nan=False),flush=True)


if __name__=="__main__":
    main()
