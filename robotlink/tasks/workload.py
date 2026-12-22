"""Build a paired task trace without access to model actions or receipts."""
from dataclasses import dataclass
from hashlib import sha256
from math import ceil
import numpy as np
from ..communication.generator import Generator
from ..environment.factory import Floor
from ..settings import check
from .collection import Collection


@dataclass
class Window:
    xy: np.ndarray
    regular: list
    interrupts: list
    active: bool
    state: dict


class Workload:
    def __init__(self,c,n,seed):
        check(c,n)
        self.dt=c["tick_ms"]*1000
        self.windows=[]
        seeds=np.random.SeedSequence(seed).spawn(3)
        floor=Floor(c,n,np.random.default_rng(seeds[0]))
        task=Collection(c,floor,np.random.default_rng(seeds[1]))
        demand=Generator(c,n,np.random.default_rng(seeds[2]))
        self.map=dict(width=c["floor"]["width_m"],height=c["floor"]["height_m"],
                      lanes=floor.centers.tolist(),aisle_width=c["floor"]["aisle_width_m"],
                      cans=[dict(id=z["id"],x=z["x"],y=z["y"]) for z in floor.cans],
                      obstacles=floor.obstacles)
        drain=1+ceil(max(c["deadlines_ms"].values())/c["tick_ms"])
        digest=sha256()
        for t in range(c["steps"]+drain):
            active=t<c["steps"]
            if active:
                xy,signals,state=task.step(t)
            else:
                signals=[]
            regular,interrupts=demand.issue_window(t,xy,signals,active)
            self.windows.append(Window(xy,regular,interrupts,active,state))
            digest.update(xy.tobytes())
            digest.update(repr((regular,interrupts)).encode())
        self.digest=digest.hexdigest()
        self.trail=task.trail
        self.roster=demand.plan.record()
