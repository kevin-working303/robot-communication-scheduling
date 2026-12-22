"""Persistent ns-3 backend. Same commands can be inspected without a real network."""
import os
from pathlib import Path
import subprocess
import numpy as np
from ..communication.contracts import Feedback,Transmission


class Radio:
    def __init__(self,c,seed,xy):
        exe=Path(os.environ.get("ROBOTLINK_HOME", Path.home()/".cache"/"robotlink-v5"))/"radio-v5"
        self.p=subprocess.Popen([str(exe)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
        self.n=len(xy)
        self.shift_ns=0
        self.write([self.n,seed,c["tick_ms"]*1000,c["channel_width_mhz"],c["ap_background_mbps"],
                    c["interference_mbps"],int(c["setup_ms"]*1000),int(c["known_peers"]),*xy.ravel()])
        if c.get("warm_management",False):
            self.warm_management(c,xy)

    def warm_management(self,c,xy):
        # Optional sensitivity study: allow the AP and each robot to exchange
        # ordinary management packets before bulk load starts. No artificial ACKs.
        dt=c["tick_ms"]*1000
        per=max(1,dt//10000)
        windows=0
        for start in range(0,self.n,per):
            commands=[]
            for i in range(start,min(start+per,self.n)):
                for k,(src,dst) in enumerate(((i,self.n),(self.n,i))):
                    commands.append(Transmission(0,src,dst,0,192,0,1,96,
                                    500+10000*(i-start)+4500*k))
            self.submit(windows,xy,commands)
            self.collect()
            windows+=1
        # Drain old frames, then rebase timestamps without resetting Wi-Fi state.
        for _ in range(1+75000//dt):
            self.submit(windows,xy,[])
            self.collect()
            windows+=1
        self.shift_ns=windows*dt*1000

    def write(self,row):
        self.p.stdin.write(" ".join(map(str,row))+"\n")
        self.p.stdin.flush()

    def submit(self,t,xy,commands):
        self.t=t
        self.write([t,len(commands),*xy.ravel(),*(v for cmd in commands for v in cmd.wire())])

    def collect(self):
        line=self.p.stdout.readline()
        if not line:
            raise RuntimeError(f"ns-3 interrupted, exit={self.p.poll()}")
        r=np.fromstring(line,sep=" ")
        idx=9+self.n
        if len(r)<=idx or r[0]!=self.t or not np.isfinite(r).all() or len(r)!=idx+1+4*r[idx]:
            raise RuntimeError("Invalid ns-3 reply")
        receipts=r[idx+1:].astype(np.int64).reshape(-1,4)
        receipts[:,3]-=self.shift_ns
        return Feedback(*map(float,r[1:4]),*map(int,r[4:9]),r[9:idx].astype(bool).tolist(),
                        receipts.tolist())

    def close(self):
        self.p.stdin.close()
        self.p.wait(timeout=8)
        self.p.stdout.close()
