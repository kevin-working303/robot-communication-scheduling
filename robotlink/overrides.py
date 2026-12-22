"""Strict profile composition. Only explicitly supported keys may be overridden."""
from copy import deepcopy
from pathlib import Path
import yaml
import json


class Strict(yaml.SafeLoader):
    def construct_mapping(self,node,deep=False):
        result=super().construct_mapping(node,deep=deep)
        if len(result)!=len(node.value):
            raise ValueError("Duplicate configuration key")
        return result


def read(path):
    p=Path(path)
    text=p.read_text(encoding="utf-8")
    return json.loads(text) if p.suffix==".json" else yaml.load(text,Loader=Strict)


def merge(base,patch,path=""):
    out=deepcopy(base)
    if not isinstance(patch,dict):
        raise ValueError("Expected a mapping under "+path)
    for k,v in patch.items():
        if k not in base:
            raise ValueError("Unsupported setting "+path+str(k))
        out[k]=merge(base[k],v,path+k+".") if isinstance(base[k],dict) else v
    return out
