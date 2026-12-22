"""Fleet-owned mission roster. A robot can request a link, never select a path."""
import numpy as np

ROLES=('solo','guide','group','nearby')

class FleetPlan:
    def __init__(self,c,n):
        m=c['mission']
        if not isinstance(m['roles'],list) or not m['roles'] or any(x not in ROLES for x in m['roles']):
            raise ValueError('Invalid fleet roles')
        self.roles=tuple(m['roles'][i%len(m['roles'])] for i in range(n))
        self.n=n
        self.m=m
        self.radius=c['tasks']['nearby_m']
        pool=[i for i,r in enumerate(self.roles) if r in ('guide','group')]
        explicit=m['partners']
        if not isinstance(explicit,list) or (explicit and len(explicit)!=n):
            raise ValueError('Supply one partner list per robot')
        self.peers=[]
        for i,r in enumerate(self.roles):
            size=1 if r=='guide' else m['fanout'] if r=='group' else 0
            if explicit:
                ids=explicit[i]
            elif size:
                k=pool.index(i)
                start=k+1 if (r=='group' or k%2==0) else k-1
                ids=[pool[(start+j)%len(pool)] for j in range(size)]
            else:
                ids=[]
            if (not isinstance(ids,list) or len(ids)!=size or
                any(type(d)!=int or d==i or d not in pool for d in ids) or len(set(ids))!=size):
                raise ValueError('Invalid assigned partners or too few cooperating robots')
            self.peers.append(tuple(ids))

    def sharing(self,i,kind,tick):
        windows=self.m['windows']
        return (self.roles[i]!='solo' and self.m['share'][kind] and
                (not windows or any(a<=tick<b for a,b in windows)))

    def notify(self,i,kind,tick,xy):
        if not self.sharing(i,kind,tick):
            return ()
        if self.roles[i]=='nearby':
            # Neighbours sensed at event creation. A robot sweeping alone stays out.
            return tuple(j for j in range(self.n) if j!=i and self.roles[j]!='solo' and
                         np.linalg.norm(xy[i]-xy[j])<=self.radius)+(self.n,)
        return self.peers[i]+((self.n,) if self.m['copy_manager'] else ())

    def record(self):
        return dict(roles=list(self.roles),partners=[list(v) for v in self.peers])

def priority(c,j):
    return c['priority']['levels'][c['priority']['traffic'][j.kind]]

def validate_scope(c,n,j,roster=None,xy=None,origin_us=0):
    """Controller-side contract for synthetic and imported requests."""
    plan=roster if roster is not None else FleetPlan(c,n)
    if type(origin_us)!=int or not 0<=origin_us<=j.created_us:
        raise ValueError('Invalid mission time origin')
    tick=(j.created_us-origin_us)//(1000*c['tick_ms'])
    if j.deadline_us-j.created_us>c['deadlines_ms'][j.kind]*1000:
        raise ValueError('Deadline exceeds the service time limit')
    if j.kind in ('position','management'):
        return
    if plan.roles[j.src]=='solo':
        raise ValueError('No sharing during individual sweeping')
    if j.kind in ('claim','complete'):
        if tuple(j.targets)!=(n,) or not plan.m['share']['can']:
            raise ValueError('Task status belongs to the manager')
        return
    if j.kind in ('can','person','obstacle'):
        if not plan.sharing(j.src,j.kind,tick):
            raise ValueError('Event sharing disabled')
        if plan.roles[j.src]=='nearby' and xy is None:
            # Offline logs have no event-time pose. Require manager and local subscribers.
            if n not in j.targets or any(d!=n and plan.roles[d]=='solo' for d in j.targets):
                raise ValueError('Invalid local notification')
        elif set(plan.notify(j.src,j.kind,tick,xy))!=set(j.targets):
            raise ValueError('Event does not match assigned recipients')
        return
    if not c['services'][j.kind]['enabled'] or not set(j.targets).issubset(plan.peers[j.src]):
        raise ValueError('Disabled service or unassigned recipient')
    if j.trigger in ('person','obstacle'):
        key={'image':'evidence_on_alert','sensor':'sensor_on_alert'}.get(j.kind)
        if not key or not c['tasks'][key]:
            raise ValueError('Unrequested event attachment')
    if j.kind in ('video','image') or j.trigger!='periodic':
        k=j.trigger if j.trigger in ('person','obstacle') else 'can'
        if not plan.sharing(j.src,k,tick):
            raise ValueError('Data sharing disabled at creation')
