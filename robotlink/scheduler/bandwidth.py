"""Budgeted per-recipient service with a deadline-aware image reservation."""
from itertools import groupby
from math import ceil
from ..communication.contracts import Transmission
from ..communication.recipients import priority

def runs(parts):
    for _,items in groupby(enumerate(parts),lambda pair:pair[1]-pair[0]):
        ids=[p for _,p in items]
        yield ids[0],len(ids)

def bulk(o,policy,routes):
    dt=o.dt
    left=int(dt*policy['budget']/8)
    step=o.now//dt
    flows=[]
    for p in o.queue:
        j=p.job
        if j.kind not in ('video','image'): continue
        for d in j.targets:
            parts=p.missing(d)
            if not parts: continue
            weight=priority(o.c,j)['weight']
            order=(-weight,j.deadline_us,(j.src-step)%o.n,(d-step)%(o.n+1),j.id)
            flows.append((order,j,d,parts))
    allocated=[]
    def grant(group,cap,pace=False):
        # Water-fill the requested minimum over receivers, then return unused bytes.
        nonlocal left
        wants=[]
        for _,j,d,parts in group:
            slots=max(1,(j.deadline_us-o.now)//dt-1) if pace else 1
            wants.append(ceil(len(parts)/slots))
        while any(wants) and cap>0:
            share=cap//sum(bool(x) for x in wants)
            used=0
            for i,(_,j,d,parts) in enumerate(group):
                qty=min(wants[i],max(1,share//j.size),cap//j.size)
                if not qty: continue
                allocated.append((j,d,parts[:qty]))
                del parts[:qty]
                wants[i]-=qty
                used+=qty*j.size
                cap-=qty*j.size
            if not used: break
            left-=used

    for _,items in groupby(sorted(flows,key=lambda x:x[0]),key=lambda x:x[0][0]):
        group=list(items)
        if policy['edf']:
            for item in group: grant([item],left)
        else:
            images=[v for v in group if v[1].kind=='image']
            videos=[v for v in group if v[1].kind=='video']
            cap=int(left*policy['image_share']) if videos else left
            grant(images,cap,pace=True)
            grant(videos,left)
            grant(images,left)
    total=sum(len(parts) for _,_,parts in allocated)
    spacing=int(.65*dt/max(1,total))
    commands=[]
    i=0
    for j,d,parts in allocated:
        peer=int(j.request_direct and routes[j.src,d,int(j.kind=='image')])
        for first,count in runs(parts):
            offset=5000+i*spacing
            if peer:
                offset=min(offset,dt-int(o.c['setup_ms']*1000)-1)
            commands.append(Transmission(j.id,j.src,d,peer,priority(o.c,j)['tos'],
                                          first,count,j.size,offset,spacing))
            i+=count
    return commands
