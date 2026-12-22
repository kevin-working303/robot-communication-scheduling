"""Mission-dependent requests. A direct-link request never grants the link."""
from .contracts import Request
from .recipients import FleetPlan

class Generator:
    def __init__(self,c,n,rng):
        self.c,self.n,self.rng=c,n,rng
        self.plan=FleetPlan(c,n)
        self.seq=0
        self.announced=set()
        self.followup=[]

    def issue_window(self,t,xy,signals,active):
        c,n,plan=self.c,self.n,self.plan
        dt=c['tick_ms']*1000
        now=t*dt
        regular,interrupts=[],[]
        def issue(kind,i,targets,ref='',trigger='periodic',parts=1,size=96,event=False):
            if not targets:
                return
            self.seq+=1
            stamp=now
            if event:
                stamp+=int(self.rng.integers(300,dt-c['event_dispatch_us']-2500))
            ask=(kind in ('video','image','sensor') and n not in targets and plan.m['request_direct']
                 and 'direct' in c['services'][kind]['allowed_routes'])
            request=Request(self.seq,kind,i,tuple(targets),stamp,stamp+int(c['deadlines_ms'][kind]*1000),
                            int(parts),int(size),ref,trigger,ask).check(n)
            (interrupts if event else regular).append(request)

        for i in range(n):
            issue('management',i,(n,),trigger='status')
            issue('management',n,(i,),trigger='config')
        services=c['services']
        for k,size in (('position',48),('sensor',160)):
            if not active or not services[k].get('enabled',True):
                continue
            if t%int(1000/(c['tick_ms']*services[k]['frequency_hz']))==0:
                for i in range(n):
                    issue(k,i,(n,) if k=='position' else plan.peers[i],size=size)

        for cause,i,ref in self.followup:
            if not plan.sharing(i,cause,t): continue
            if c['tasks']['evidence_on_alert'] and services['image']['enabled']:
                issue('image',i,plan.peers[i],ref,cause,32,1200)
            if c['tasks']['sensor_on_alert'] and services['sensor']['enabled']:
                issue('sensor',i,plan.peers[i],ref,cause,1,192)
        self.followup=[]
        for kind,i,ref,rate in signals:
            peers=plan.peers[i]
            if kind in ('detected','person','obstacle'):
                what='can' if kind=='detected' else kind
                targets=plan.notify(i,what,t,xy)
                if not targets: continue
                issue(what,i,targets,ref,what,1,192,True)
                if what=='can':
                    self.announced.add((i,ref))
                    if peers and services['image']['enabled']:
                        a,b=c['tasks']['image_kb']
                        parts=(int(self.rng.integers(a,b+1))*1000+1199)//1200
                        issue('image',i,peers,ref,'detected',parts,1200)
                elif peers:
                    self.followup.append((what,i,ref))
            elif kind=='stream' and (i,ref) in self.announced and plan.sharing(i,'can',t):
                if services['video']['enabled']:
                    issue('video',i,peers,ref,'review',max(1,round(rate*dt/9600)),1200)
            elif kind in ('claim','complete') and (i,ref) in self.announced:
                # Status of an already announced job goes to the manager only.
                issue(kind,i,(n,),ref,kind,1,96,True)
        return regular,interrupts
