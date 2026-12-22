"""Small status, position and event messages have a protected release path."""
from ..communication.contracts import Transmission
from ..communication.recipients import priority
from ..settings import EVENTS

def event_commands(c,n,now,job):
    if job.kind not in EVENTS or job.src>=n:
        raise ValueError('Expected an event from a robot')
    start=job.created_us-now+c['event_dispatch_us']
    if not 0<=start<c['tick_ms']*1000:
        raise ValueError('Trigger outside processing interval')
    # One small AP unicast per required receiver, no implicit fleet broadcast.
    return [Transmission(job.id,job.src,d,0,priority(c,job)['tos'],0,1,job.size,start) for d in job.targets]

def protected(o,policy,routes):
    n=o.n
    commands=[]
    for p in o.queue:
        j=p.job
        i=j.src
        if j.kind=='management':
            start=500+int(2900*min(i,j.targets[0])/n)+(1300 if i==n else 0)
        elif j.kind=='position':
            start=700+int(3300*i/n)
        elif j.kind=='sensor':
            start=2700+int(1500*i/n)
        else:
            continue
        for d in j.targets:
            peer=int(j.request_direct and routes[i,d,2])
            commands.append(Transmission(j.id,i,d,peer,priority(o.c,j)['tos'],0,1,j.size,start))
    return commands
