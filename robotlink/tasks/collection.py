"""Mission transitions generate communications. Delivery is scored independently."""
from dataclasses import dataclass
from math import ceil
from .allocator import FleetAllocator


@dataclass
class Robot:
    phase: str="patrol"
    can: dict | None=None
    left: int=0
    video_rate: float=0.


class Collection:
    def __init__(self,c,floor,rng):
        self.c=c
        self.floor=floor
        self.manager=FleetAllocator()
        self.robots=[Robot() for _ in range(floor.n)]
        self.rng=rng
        self.trail=[]

    def step(self,t):
        floor,c=self.floor,self.c
        now=t*c["tick_ms"]
        xy=floor.positions()
        people,blocked,alerts=floor.sense(t,xy)
        signals=[]
        def post(kind,src,ref,rate=0.):
            signals.append((kind,src,ref,rate))
            if kind!="stream":
                self.trail.append(dict(tick=t,ms=now,kind=kind,src=src,object_id=ref))
        for k,i,ref in alerts:
            post(k,i,ref)
        stopped=set(blocked)
        limits={}
        state=[]
        params=c["tasks"]
        available=[i for i,r in enumerate(self.robots) if r.phase=='patrol' and i not in blocked]
        assigned=self.manager.assign(floor,xy,available,params['detection_m'])
        for i,r in enumerate(self.robots):
            if i in blocked:
                state.append("yield")
                continue
            if i in assigned:
                target=assigned[i]
                r.can=target
                r.phase="review"
                r.left=ceil(params["review_ms"]/c["tick_ms"])
                r.video_rate=(float(self.rng.choice(params["video_mbps"]))
                              if self.rng.random()<params["video_probability"] else 0.)
                post("detected",i,target["id"],r.video_rate)
            if r.phase=="review":
                if r.left>0:
                    r.left-=1
                    stopped.add(i)
                    if r.video_rate: post("stream",i,r.can["id"],r.video_rate)
                else:
                    r.phase="approach"
                    post("claim",i,r.can["id"])
            if r.phase=="approach":
                gap=abs(r.can["x"]-xy[i,0])
                if gap>.12:
                    limits[i]=gap
                else:
                    r.phase="pickup"
                    post("pickup",i,r.can["id"])
                    r.left=ceil(params["pickup_ms"]/c["tick_ms"])
            if r.phase=="pickup":
                if r.left>0:
                    stopped.add(i)
                    r.left-=1
                else:
                    r.can["taken"]=True
                    post("complete",i,r.can["id"])
                    r.phase="patrol"
                    r.can=None
            state.append(r.phase)
        floor.advance(stopped,limits)
        snap=dict(phases=state,people=people,remaining=[z["id"] for z in floor.cans if not z["taken"]])
        return xy,signals,snap
