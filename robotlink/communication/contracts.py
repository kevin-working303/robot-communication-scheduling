"""Transport-neutral types. The AP/server is n, broadcast is n+1."""
from dataclasses import asdict, dataclass
from ..settings import SERVICES


@dataclass(frozen=True)
class Request:
    id: int
    kind: str
    src: int
    targets: tuple
    created_us: int
    deadline_us: int
    parts: int
    size: int
    object_id: str=""
    trigger: str="periodic"
    request_direct: bool=False

    def check(self,n):
        if (not isinstance(self.object_id,str) or not isinstance(self.trigger,str)
                or not self.trigger or len(self.object_id)>96 or len(self.trigger)>48):
            raise ValueError("Invalid task reference")
        if (not isinstance(self.targets,(list,tuple))
            or any(type(v)!=int for v in (self.id,self.src,self.created_us,self.deadline_us,
                                           self.parts,self.size,*self.targets))
            or (self.src==n and self.kind!="management")):
            raise ValueError("Invalid message fields")
        if (self.kind not in SERVICES or not 0<self.id<2**32 or not 0<=self.src<=n
            or not self.targets or len(set(self.targets))!=len(self.targets)
            or any(j==self.src or not 0<=j<=n for j in self.targets)
            or not 0<=self.created_us<self.deadline_us or not 1<=self.parts<=10000
            or not 24<=self.size<=1400):
            raise ValueError("Invalid request")
        if type(self.request_direct)!=bool or (self.request_direct and
                (self.kind not in ("sensor","video","image") or n in self.targets)):
            raise ValueError("Only peer data requests can ask for direct")
        if self.kind=="position" and tuple(self.targets)!=(n,):
            raise ValueError("Position must go only to the manager")
        if self.kind=="management" and (len(self.targets)!=1 or n not in (self.src,*self.targets)):
            raise ValueError("Management must use AP")
        if self.kind not in ("video","image") and self.parts!=1:
            raise ValueError("Fragmentation is for video and files")
        return self

    def record(self):
        return asdict(self)


@dataclass(frozen=True)
class Transmission:
    id: int
    src: int
    dst: int
    peer: int
    tos: int
    first: int
    count: int
    size: int
    offset_us: int
    spacing_us: int=0
    mode: int=0  # 1 position upload, 2 conditional snapshot, 0 ordinary

    def wire(self):
        return (self.id,self.src,self.dst,self.peer,self.tos,self.first,self.count,
                self.size,self.offset_us,self.spacing_us,self.mode)

    def record(self,n):
        item=asdict(self)
        item.update(route="DIRECT" if self.peer else "AP",broadcast=self.dst==n+1)
        return item


@dataclass
class Feedback:
    ap_tx: float
    active: float
    cca: float
    packets: int
    direct: int
    bytes: int
    bundles: int
    setups: int
    associated: list
    receipts: list  # (request ID, fragment, receiver, absolute arrival ns)

    @property
    def busy(self):
        return min(1.,self.active+self.cca)
