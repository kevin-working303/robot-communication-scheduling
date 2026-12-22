"""Kinematic warehouse. Meters relative to the AP at (0,0). No vision or actuation."""
import math
import numpy as np


class Floor:
    def __init__(self,c,n,rng):
        f=c["floor"]
        self.dt=c["tick_ms"]/1000
        self.n=n
        self.w=f["width_m"]/2
        self.nlanes=f["aisles"]
        self.step=f["height_m"]/self.nlanes
        self.centers=(np.arange(self.nlanes)-(self.nlanes-1)/2)*self.step
        compact=f["layout"]=="cluster"
        lanes=sorted(range(self.nlanes),key=lambda i:abs(self.centers[i]))
        use=lanes[:min(2,len(lanes))] if compact else lanes
        self.lane=rng.permutation(np.resize(use,n))
        self.sign=np.where(self.lane%2==0,1,-1)
        self.x=np.zeros(n)
        for a in use:
            indices=np.flatnonzero(self.lane==a)
            if not len(indices): continue
            space=min(3.1 if compact else 10.,(2*self.w-10)/max(1,len(indices)-1))
            if space<1.5: raise ValueError("Increase floor width or use more aisles")
            offset=-(len(indices)-1)*space/2
            self.x[indices]=np.arange(len(indices))*space+offset-self.sign[indices]*2+rng.uniform(-.22,.22)
        self.speed=rng.uniform(*f["speed_mps"],n)
        self.obstacles=[]
        self.cans=[]
        for i in range(n):
            a=self.lane[i]
            start=self.x[i]
            direction=self.sign[i]
            dist=rng.uniform(*f["first_can_m"])
            while dist<min(14.,self.w-abs(.6)-start*direction):
                xx=start+direction*dist
                if not any(z["lane"]==int(a) and abs(z["x"]-xx)<1.3 for z in self.cans):
                    self.cans.append(dict(id=f"C{len(self.cans)+1:02}",x=float(xx),y=float(self.centers[a]),
                                          lane=int(a),owner=None,taken=False))
                dist+=f["can_spacing_m"]*rng.uniform(.94,1.06)
        for i in rng.permutation(n)[:f["obstacles"]]:
            # Keep cans outside the obstacle footprint.
            a=self.lane[i]
            for dist in np.arange(2.,6.,.15):
                x=float(self.x[i]+self.sign[i]*dist)
                if abs(x)>=self.w-.6: break
                if any(z["lane"]==a and abs(x-z["x"])<.58 for z in self.cans): continue
                if any(z["lane"]==a and abs(x-z["x"])<2.6 for z in self.obstacles): continue
                if any(self.lane[j]==a and abs(x-self.x[j])<1.5 for j in range(n)): continue
                self.obstacles.append(dict(id=f"O{len(self.obstacles)+1}",lane=int(a),x=x,
                                           y=float(self.centers[a]+.62)))
                break
        self.people=[]
        order=rng.permutation(n)
        for j in range(f["people"]):
            i=order[j%n]
            enter=int((.25+j*.76+rng.uniform(0,.15))/self.dt)
            x=float(self.x[i]+self.sign[i]*(1.25+min(1.5,enter*self.dt*.5)))
            self.people.append(dict(id=f"H{j+1}",lane=int(self.lane[i]),x=x,enter=enter,
                                    direction=1 if j%2==0 else -1))
        self.seen=set()
        self.half=f["aisle_width_m"]/2

    def positions(self):
        y=self.centers[self.lane].copy()
        for z in self.obstacles:
            dx=np.abs(self.x-z["x"])
            y-=np.where((self.lane==z["lane"])&(dx<1.55),.78*(1+np.cos(np.pi*dx/1.55))/2,0)
        return np.column_stack([self.x,y])

    def sense(self,t,xy):
        people=[]
        for h in self.people:
            travel=(t-h["enter"])*self.dt*1.35
            if 0<=travel<=2*self.half:
                y=float(self.centers[h["lane"]]+h["direction"]*(travel-self.half))
                people.append(dict(h,y=y))
        alerts=[]
        hold=set()
        for kind,objects in (("person",people),("obstacle",self.obstacles)):
            for z in objects:
                for i in range(self.n):
                    if self.lane[i]!=z["lane"]: continue
                    dx=(z["x"]-xy[i,0])*self.sign[i]
                    d=math.hypot(dx,z["y"]-xy[i,1])
                    if kind=="person" and -.4<=dx and d<1.65: hold.add(i)
                    if -.2<=dx and d<3 and (i,z["id"]) not in self.seen:
                        self.seen.add((i,z["id"]))
                        alerts.append((kind,i,z["id"]))
        return people,hold,alerts

    def advance(self,stopped,limits):
        old=self.x.copy()
        for i in range(self.n):
            if i in stopped: continue
            sign=self.sign[i]
            gap=min([float((old[j]-old[i])*sign) for j in range(self.n)
                     if self.lane[i]==self.lane[j] and (old[j]-old[i])*sign>0] or [1000.])
            delta=min(self.speed[i]*self.dt,max(0,gap-1.15),limits.get(i,1000.))
            self.x[i]=np.clip(old[i]+sign*max(0,delta),-self.w+.5,self.w-.5)
