"""Policy inputs. No simulator coordinates after registration or future arrivals."""
import numpy as np
from ..settings import BULK
from ..communication.contracts import Request
from ..scheduler.queue import Pending

from ..communication.recipients import FleetPlan, ROLES, priority

NODE,EDGE=21,21
GLOBAL=(3,3)
NAMES=("budget","image_share")


class Observation:
    def __init__(self,c,now,xy,pose_age,associated,links,ages,ap_tx,busy,control,queue):
        n=self.n=len(xy)
        self.c,self.now,self.dt=c,now,int(c["tick_ms"]*1000)
        for p in queue:
            p.job.check(n)
        self.xy=np.asarray(xy,float).copy()
        self.age=np.asarray(pose_age,float)
        self.associated=np.asarray(associated)
        self.links=np.asarray(links)
        self.ages=np.asarray(ages,float)
        self.ap_tx,self.busy,self.control=ap_tx,busy,control
        self.queue=queue
        if (not 3<=n<=32 or type(now)!=int or now<0 or self.xy.shape!=(n,2)
                or self.age.shape!=(n,) or self.associated.shape!=(n,)
                or self.ages.shape!=(n,2) or self.associated.dtype.kind!="b" or self.links.shape!=(n,n)
                or self.links.dtype.kind!="b" or self.associated.dtype.kind!="b"
                or not all(0<=v<=1 for v in (ap_tx,busy,control))
                or not all(np.isfinite(x).all() for x in (self.xy,self.ages,self.age))
                or (self.ages<0).any() or (self.age<0).any()):
            raise ValueError("Bad telemetry")
        self.graph=self.encode()

    @classmethod
    def from_env(cls,c,now,ledger,prev):
        n=ledger.n
        # Oldest required copy per source, including unknown (capped at 1 s).
        ages=np.zeros((n,2))
        for k,kind in enumerate(("sensor","position")):
            for (i,d),at in ledger.latest[kind].items():
                ages[i,k]=max(ages[i,k],min(1000,(now-at)/1000))
        return cls(c,now,ledger.pose,(now-ledger.pose_time)/1000,
                   prev["links_up"],~np.eye(n,dtype=bool),ages,prev["ap_tx"],prev["busy"],
                   prev["control"],ledger.visible(now))

    def encode(self):
        n=self.n
        l=n+1
        x=np.vstack([self.xy,[0,0]])
        d=np.linalg.norm(x[:,None]-x[None,:],axis=2)
        up=self.associated & (self.age<=self.c["max_pose_age_ms"])
        allow=np.zeros((l,l),bool)
        allow[:n,:n]=self.links & np.logical_and.outer(up,up) & (d[:n,:n]<=self.c["direct_limit_m"])
        np.fill_diagonal(allow,False)
        self.allowed=allow
        permissions=self.c["permissions"]
        services=self.c["services"]
        if not permissions["direct_enabled"]:
            allow.fill(False)
        e=np.zeros((l,l,EDGE),np.float32)
        e[:,:,0]=d/20
        e[:,:,1]=allow
        e[n,:,2]=e[:,n,2]=1
        roster=FleetPlan(self.c,n)
        for i,peers in enumerate(roster.peers):
            for d1 in peers:
                e[i,d1,18]=1
        for p in self.queue:
            j=p.job
            for dest,ack in p.received.items():
                count=j.parts-len(ack)
                if not count:
                    continue
                edge=e[j.src,dest]
                if j.kind in BULK:
                    k=BULK.index(j.kind)
                    edge[3+k]+=count*j.size/12000
                    if j.request_direct: edge[12+k]=1
                    edge[15+k]=priority(self.c,j)["weight"]/self.c['priority']['levels']['P0']['weight']
                    edge[19]=max(edge[19],len(j.targets)/n)
                    if j.kind=="image":
                        # Fraction of a 16 Mbps window needed every remaining tick.
                        edge[20]+=count*j.size/max(1,(j.deadline_us-self.now)//self.dt)/(2*self.dt)
                elif j.kind=="position": edge[6]=1
                elif j.kind=="management": edge[7]=1
                if j.kind=="image":
                    edge[8]=max(edge[8],min(1,self.dt/(j.deadline_us-self.now)))
                    edge[9]=max(edge[9],(self.now-j.created_us)/self.dt/4)
                if j.trigger in ("person","obstacle"):
                    edge[10]=1
                if j.kind in BULK:
                    edge[11]=max(edge[11],min(1.,self.dt/(j.deadline_us-self.now)))
        nodes=np.zeros((l,NODE),np.float32)
        nodes[:n,:2]=self.xy/15
        nodes[:n,2]=np.minimum(self.age/180,5)
        nodes[:n,3]=self.associated
        nodes[:n,4:6]=np.minimum(self.ages/150,4)
        nodes[:,6:9]=e[:,:,3:6].sum(1)
        nodes[:,9:12]=[self.ap_tx,self.busy,self.control]
        nodes[n,12]=1
        # Current task traffic only. No upcoming detection or simulator task state.
        nodes[:,13]=e[:,:,10].max(1)
        nodes[:,14]=e[:,:,8].max(1)
        nodes[:,15]=(e[:,:,3]>0).sum(1)/n
        nodes[:,16]=self.c["setup_ms"]/self.c["tick_ms"]
        for i,role in enumerate(roster.roles):
            nodes[i,17+ROLES.index(role)]=1
        # One centralized grant per requested direction and service. AP remains available as fallback.
        mask=np.zeros((len(GLOBAL)+3*l*l,3),bool)
        mask[:2,:]=True
        route=mask[2:].reshape(l,l,3,3)
        route[:,:,:,0]=True
        route[:,:,:,1]=allow[:,:,None] & (e[:,:,12:15]>0) & (e[:,:,18:19]>0)
        for k,kind in enumerate(BULK):
            if "direct" not in services[kind]["allowed_routes"] or not self.c['mission']['request_direct']:
                route[:,:,k,1]=False
        for i,key in enumerate(('fixed_budget_index','fixed_share_index')):
            applicable=(e[:,:,3:5].any() if i==0 else e[:,:,3].any() and e[:,:,4].any() and
                         self.c['priority']['traffic']['image']==self.c['priority']['traffic']['video'])
            if not applicable or not permissions['learned_schedule']:
                mask[i,:]=False
                mask[i,self.c['schedule'][key]]=True
        if not np.isfinite(nodes).all() or not np.isfinite(e).all():
            raise ValueError("Out-of-range graph")
        return dict(nodes=nodes,edges=e,mask=mask)

    def record(self):
        return dict(now_us=self.now,xy=self.xy.tolist(),pose_age_ms=self.age.tolist(),
                    associated=self.associated.tolist(),links=self.links.tolist(),
                    ages_ms=self.ages.tolist(),ap_tx=self.ap_tx,busy=self.busy,control=self.control,
                    queue=[dict(request=p.job.record(),received=[sorted(v) for v in p.received.values()])
                           for p in self.queue])

    @classmethod
    def read(cls,c,data):
        queue=[]
        n=len(data["xy"])
        now=data["now_us"]
        keys=set()
        for entry in data["queue"]:
            j=Request(**entry["request"]).check(n)
            if j.id in keys or not j.created_us<=now<j.deadline_us or j.kind not in BULK+("position","management"):
                raise ValueError("Duplicate, expired or non-periodic request")
            if j.kind=="position" and any(p.job.kind=="position" and p.job.src==j.src for p in queue):
                raise ValueError("Duplicate position source")
            keys.add(j.id)
            p=Pending(j)
            if len(entry["received"])!=len(j.targets):
                raise ValueError("Missing ACK state")
            for d,acks in zip(j.targets,entry["received"]):
                if (not isinstance(acks,list) or any(type(k)!=int or not 0<=k<j.parts for k in acks)
                    or len(set(acks))!=len(acks) or (acks and j.kind!="image")):
                    raise ValueError("Invalid ACK")
                p.received[d]=set(acks)
            queue.append(p)
        return cls(c,now,data["xy"],data["pose_age_ms"],data["associated"],data["links"],
                   data["ages_ms"],data["ap_tx"],data["busy"],data["control"],queue)
