"""Centralized gymnasium environment. Current requests and previous radio feedback."""
import gymnasium as gym
import numpy as np
from gymnasium import spaces
from .tasks.workload import Workload
from .network.radio import Radio
from .learning.observation import Observation,NODE,EDGE,GLOBAL
from .scheduler.queue import Ledger
from .scheduler.dispatch import plan,interrupts
from .scheduler.policy import Decision,grants
from .learning.reward import utility


class RobotEnv(gym.Env):
    metadata={"render_modes":[]}

    def __init__(self,c,n=None,radio_factory=Radio,workload_factory=Workload):
        self.c=c
        self.n=n=n or c["robots"]
        self.radio=None
        self.radio_factory=radio_factory
        self.workload_factory=workload_factory
        l=n+1
        self.action_space=spaces.MultiDiscrete([*GLOBAL,*([2]*(3*l*l))])
        self.observation_space=spaces.Dict(dict(
            nodes=spaces.Box(-np.inf,np.inf,(l,NODE),np.float32),
            edges=spaces.Box(0.,np.inf,(l,l,EDGE),np.float32),
            mask=spaces.Box(0,1,(len(GLOBAL)+3*l*l,3),np.int8)))

    def reset(self,*,seed=None,options=None):
        self.close()
        super().reset(seed=seed)
        if seed is None:
            seed=int(self.np_random.integers(1,2**31))
        self.work=self.workload_factory(self.c,self.n,int(seed))
        self.t=0
        xy=self.work.windows[0].xy
        self.ledger=Ledger(self.c,xy)
        self.radio=self.radio_factory(self.c,seed,xy)
        self.prev=dict(links_up=[True]*self.n,ap_tx=0.,busy=0.,control=1.)
        self.trace=bool((options or {}).get("trace",False))
        self.log=[]
        self.prepare()
        return self.obs.graph,{"digest":self.work.digest}

    def prepare(self):
        self.frame=self.work.windows[self.t]
        self.ledger.add(self.frame.regular,self.frame.xy)
        self.obs=Observation.from_env(self.c,self.t*self.work.dt,self.ledger,self.prev)

    def submit(self,action):
        if self.t>=len(self.work.windows):
            raise RuntimeError("Episode finished")
        if not isinstance(action,Decision):
            action=Decision(np.asarray(action))
        o=self.obs
        self.policy,base=plan(o,action)
        self.grants=list(grants(o,action))
        # Arrival stream is injected only AFTER periodic decisions are committed.
        self.ledger.add(self.frame.interrupts,self.frame.xy)
        urgent=interrupts(o,self.policy,self.frame.interrupts)
        self.commands=sorted(base+urgent,key=lambda x:x.offset_us)
        if self.trace:
            self.log.append(dict(observation=o.record(),action=action.action.tolist(),
                grants=self.grants,policy=self.policy,
                arrivals=[j.record() for j in self.frame.interrupts],
                commands=[z.record(self.n) for z in self.commands]))
        self.radio.submit(self.t,self.frame.xy,self.commands)

    def collect(self):
        r=self.radio.collect()
        self.ledger.receive(r.receipts)
        end=(self.t+1)*self.work.dt
        m=self.ledger.settle(end,self.frame.active)
        control=m.get("management_ok",0)/max(1,m.get("management_due",0))
        self.prev=dict(links_up=r.associated,ap_tx=r.ap_tx,busy=r.busy,control=control)
        m.update(ap_tx=r.ap_tx,busy=r.busy,associated=sum(r.associated)/self.n,
                 packets=r.packets,direct=r.direct,bytes=r.bytes,bundles=r.bundles,
                 setups=r.setups,active=int(self.frame.active),control=control,
                 max_outage=self.ledger.max_streak)
        m.update(requested=sum(v['requested'] for v in self.grants),
                 eligible=sum(v['eligible'] for v in self.grants),
                 approved=sum(v['route']=='DIRECT' for v in self.grants),
                 peer_sent=sum(z.count for z in self.commands if z.src<self.n and z.dst<self.n),
                 peer_direct=sum(z.count for z in self.commands if z.peer))
        m["reward"]=utility(m,self.c,self.n)
        if self.trace:
            self.log[-1]["feedback"]=m
        self.t+=1
        done=self.t==len(self.work.windows)
        if done:
            if self.ledger.pending:
                raise RuntimeError("Unsettled demands at episode end")
            obs={k:np.zeros_like(v) for k,v in self.obs.graph.items()}
            obs["mask"][:,0]=True
        else:
            self.prepare()
            obs=self.obs.graph
        return obs,m["reward"],done,False,m

    def step(self,action):
        self.submit(action)
        return self.collect()

    def close(self):
        if self.radio is not None:
            self.radio.close()
            self.radio=None
