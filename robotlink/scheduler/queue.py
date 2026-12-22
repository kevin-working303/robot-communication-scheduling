"""Object-level queue plus an independent ledger of obligations and deadlines."""
from dataclasses import dataclass,field
import numpy as np
from ..settings import ALERT, TASK


@dataclass
class Pending:
    job: object
    received: dict=field(default_factory=dict)
    last_ns: int=0

    def __post_init__(self):
        self.received={j:set() for j in self.job.targets}

    def missing(self,j):
        return [p for p in range(self.job.parts) if p not in self.received[j]]

    @property
    def done(self):
        return all(len(x)==self.job.parts for x in self.received.values())


class Ledger:
    def __init__(self,c,xy):
        self.c=c
        self.n=n=len(xy)
        self.pending={}
        self.pose=xy.copy()  # initial registration
        self.pose_time=np.zeros(n,dtype=np.int64)
        self.pose_samples={}
        self.latest={"position":{},"sensor":{}}
        self.unknown=-10**12
        self.summary=[]
        self.progress=0.
        self.chains={}
        self.settled_cycles=[]
        self.control_streak=[0]*n
        self.max_streak=0

    def add(self,jobs,xy):
        # Only current subscriptions owe a freshness guarantee. Retain timestamps
        # for unchanged destinations when the primary receiver changes.
        for kind in self.latest:
            subscribed={(j.src,d) for j in jobs if j.kind==kind and j.trigger=="periodic" for d in j.targets}
            if subscribed:
                self.latest[kind]={key:self.latest[kind].get(key,self.unknown) for key in subscribed}
        for j in jobs:
            if j.id in self.pending:
                raise ValueError("Request ID reused")
            self.pending[j.id]=Pending(j)
            if j.kind in ("can","claim","complete") or (j.kind=="image" and j.trigger=="detected"):
                chain=self.chains.setdefault((j.src,j.object_id),{})
                chain[j.kind]=None
            if j.kind=="position":
                self.pose_samples[j.id]=xy[j.src]
            if j.kind in self.latest and j.trigger=="periodic":
                for d in j.targets:
                    self.latest[j.kind].setdefault((j.src,d),self.unknown)

    def visible(self,now):
        # Only files can be retransmitted in a later window.
        return [p for p in self.pending.values() if p.job.created_us<=now and
                (p.job.kind=="image" or p.job.created_us==now)]

    def receive(self,receipts):
        for key,part,dst,ns in receipts:
            p=self.pending.get(key)
            if not p or dst not in p.received:
                continue  # late after expiration, or a broadcast reflected at its origin
            j=p.job
            if not 0<=part<j.parts or ns<1000*j.created_us:
                raise ValueError("Invalid fragment or timestamp")
            if ns>1000*j.deadline_us or part in p.received[dst]:
                continue
            p.received[dst].add(part)
            if j.kind=="image":
                self.progress+=1/(len(j.targets)*j.parts)
            p.last_ns=max(p.last_ns,ns)
            if j.kind in self.latest and j.trigger=="periodic":
                h=self.latest[j.kind]
                if (j.src,dst) in h:
                    h[j.src,dst]=max(h[j.src,dst],j.created_us)
            if key in self.pose_samples and self.pose_time[j.src]<=j.created_us:
                self.pose[j.src]=self.pose_samples[key]
                self.pose_time[j.src]=j.created_us

    def settle(self,end,active):
        row={}
        def add(k,x=1):
            row[k]=row.get(k,0)+x
        failed=set()
        for key,p in list(self.pending.items()):
            j=p.job
            if not p.done and j.deadline_us>end:
                continue
            self.pending.pop(key)
            self.pose_samples.pop(key,None)
            kind=j.kind
            units=j.parts*len(j.targets)
            actual=sum(map(len,p.received.values()))
            level=self.c['priority']['traffic'][kind]
            add(level+"_due")
            add(level+"_ok",int(p.done))
            if kind in ("can","person","obstacle","claim","complete"):
                add("event_targets",len(j.targets))
                add("event_received",actual)
            if kind in ("can","claim","complete") or (kind=="image" and j.trigger=="detected"):
                self.chains[j.src,j.object_id][kind]=p.done
            add(kind+"_due")
            add(kind+"_ok",int(p.done))
            if kind=="video":
                add("video_parts",units)
                add("video_timely",actual)
            if kind in ("video","image","sensor"):
                add("useful_bytes",(actual if kind!="image" or p.done else 0)*j.size)
            if kind=="management" and not p.done:
                failed.add(j.src if j.src!=self.n else j.targets[0])
            if kind in ALERT+TASK:
                group="alert" if kind in ALERT else "task"
                add(group+"_due")
                add(group+"_ok",int(p.done))
                add(group+"_coverage",actual/units)
                if p.done:
                    add(group+"_latency_sum",p.last_ns/1e6-j.created_us/1000)
            if kind in ALERT+TASK or kind=="image" or j.trigger in ("person","obstacle"):
                self.summary.append(dict(id=key,kind=kind,object_id=j.object_id,trigger=j.trigger,
                    created_us=j.created_us,deadline_us=j.deadline_us,
                    completed_us=p.last_ns/1000 if p.done else None,complete=p.done,
                    required=units,timely=actual,src=j.src,targets=list(j.targets)))
        for key,chain in list(self.chains.items()):
            if not {"can","claim","complete"}.issubset(chain) or None in chain.values():
                continue
            add("coord_due")
            add("coord_ok",int(all(chain.values())))
            self.settled_cycles.append((key,dict(chain)))
            del self.chains[key]
        row["image_progress"]=self.progress
        self.progress=0.
        for i in range(self.n):
            self.control_streak[i]=self.control_streak[i]+1 if i in failed else 0
        self.max_streak=max(self.max_streak,*self.control_streak)
        if active:
            for kind,held in self.latest.items():
                age=[end-stamp for stamp in held.values()]
                fresh=sum(a<=1000*self.c["fresh_ms"][kind] for a in age)
                add(kind+"_pairs",len(age))
                add(kind+"_fresh",fresh)
                add(kind+"_unknown",sum(stamp==self.unknown for stamp in held.values()))
                add(kind+"_full",int(len(age)>0 and fresh==len(age)))
                add(kind+"_checks",int(bool(age)))
        row["pressure"]=sum(sum(len(p.missing(d)) for d in p.job.targets)
                            / (p.job.parts*len(p.job.targets)) *
                            min(1,self.c['tick_ms']*1000/(p.job.deadline_us-end))
                            for p in self.pending.values() if p.job.kind=="image")
        row["backlog"]=sum(p.job.kind=="image" for p in self.pending.values())
        return row
