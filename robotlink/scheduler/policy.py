"""The controller grants or refuses a requested path. No client-supplied action."""
from dataclasses import dataclass
import numpy as np
from ..learning.observation import GLOBAL
from ..settings import BULK

@dataclass
class Decision:
    action: np.ndarray
    edf: bool=False

    def validate(self,o):
        mask=o.graph['mask']
        a=self.action
        if (a.shape!=(len(mask),) or a.dtype.kind not in 'iu' or np.any(a<0) or np.any(a>=3)
                or not mask[np.arange(len(a)),a].all()):
            raise ValueError('Action violates a routing or scheduling constraint')
        return self

    @property
    def routes(self):
        return self.action[len(GLOBAL):]

    def describe(self,c):
        s=c['schedule']
        return dict(budget=s['budgets_mbps'][int(self.action[0])],
                    image_share=s['image_shares'][int(self.action[1])],edf=self.edf)

def decide(o,name,model=None):
    mask=o.graph['mask']
    a=mask[:,1].astype(np.int64)
    s=o.c['schedule']
    a[:2]=[s['fixed_budget_index'],s['fixed_share_index']]
    if name=='ap':
        a[2:]=0
    elif name=='adaptive':
        a[0]=0 if o.busy>.72 or o.control<.98 else 2
    elif name in ('ppo','ppo_route','ppo_schedule'):
        x=model.act([o.graph],True)[0][0]
        if name!='ppo_route': a[:2]=x[:2]
        if name!='ppo_schedule': a[2:]=x[2:]
    elif name not in ('direct','edf'):
        raise ValueError('Unknown controller')
    for i in range(2):
        if not mask[i,a[i]]: a[i]=np.flatnonzero(mask[i])[0]
    return Decision(a,name=='edf').validate(o)

def grants(o,decision):
    routes=decision.routes.reshape(o.n+1,o.n+1,3)
    for p in o.queue:
        j=p.job
        if j.kind not in BULK: continue
        for d,seen in p.received.items():
            if len(seen)==j.parts: continue
            k=BULK.index(j.kind)
            use=bool(j.request_direct and routes[j.src,d,k])
            eligible=bool(j.request_direct and o.graph['mask'][2+3*(j.src*(o.n+1)+d)+k,1])
            yield dict(id=j.id,src=j.src,dst=d,kind=j.kind,requested=j.request_direct,
                       eligible=eligible,route='DIRECT' if use else 'AP',expires_us=min(o.now+o.dt,j.deadline_us),
                       priority=o.c['priority']['traffic'][j.kind])
