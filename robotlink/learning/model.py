"""Centralized GATv2 plus masked factorized PPO actor for scheduling and routing."""
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from torch.distributions import Categorical
from torch_geometric.nn import GATv2Conv
from .observation import NODE,EDGE,GLOBAL


def batch(items,device="cpu"):
    return {k:torch.as_tensor(np.stack([s[k] for s in items]),device=device) for k in items[0]}


class Policy(nn.Module):
    def __init__(self,h=32):
        super().__init__()
        self.emb=nn.Linear(NODE,h)
        self.attn=nn.ModuleList(GATv2Conv(h,h//2,heads=2,edge_dim=EDGE,add_self_loops=False)
                                for _ in range(2))
        self.norm=nn.ModuleList(nn.LayerNorm(h) for _ in self.attn)
        self.global_head=nn.Sequential(nn.Linear(3*h,h),nn.Tanh(),nn.Linear(h,len(GLOBAL)*3))
        self.route=nn.Sequential(nn.Linear(3*h+EDGE,h),nn.Tanh(),nn.Linear(h,3*3))
        self.critic=nn.Sequential(nn.Linear(3*h,h),nn.Tanh(),nn.Linear(h,1))
        # Trainable, finite logit priors. Weights trained from scratch.
        with torch.no_grad():
            for head in (self.global_head,self.route):
                nn.init.orthogonal_(head[-1].weight,gain=.04)
                head[-1].bias.zero_()
            self.route[-1].bias.view(3,3)[:,1]=.55
            self.global_head[-1].bias.view(2,3)[:,1]=.35

    def forward(self,obs):
        x,e=obs["nodes"],obs["edges"]
        b,l,_=x.shape
        idx=torch.arange(b*l,device=x.device).view(b,l)
        src=idx[:,:,None].expand(-1,-1,l).reshape(-1)
        dst=idx[:,None,:].expand(-1,l,-1).reshape(-1)
        fields=e.reshape(-1,EDGE)
        keep=src!=dst
        graph=torch.stack((src[keep],dst[keep]))
        h=self.emb(x.flatten(0,1))
        for conv,norm in zip(self.attn,self.norm):
            h=norm(h+F.elu(conv(h,graph,fields[keep])))
        blocks=h.view(b,l,-1)
        group=blocks[:,:-1]
        central=blocks[:,-1]
        context=torch.cat([central,group.mean(1),group.max(1).values],-1)
        globals_=self.global_head(context).view(b,len(GLOBAL),3)
        features=torch.cat([h[src],h[dst],central.repeat_interleave(l*l,dim=0),fields],-1)
        routes=self.route(features).reshape(b,-1,3)
        logits=torch.cat([globals_,routes],dim=1).masked_fill(~obs["mask"].bool(),-1e9)
        return Categorical(logits=logits),self.critic(context).squeeze(-1)

    @torch.no_grad()
    def act(self,observations,greedy):
        dist,value=self(batch(observations,next(self.parameters()).device))
        a=dist.logits.argmax(-1) if greedy else dist.sample()
        return a.cpu().numpy(),dist.log_prob(a).sum(-1).cpu().numpy(),value.cpu().numpy()


def load(path):
    ck=torch.load(path,weights_only=True,map_location="cpu")
    if ck["config"]["version"]!=5:
        raise ValueError("Expected V5 weights")
    m=Policy(ck["config"]["hidden"])
    m.load_state_dict(ck["weights"])
    return m.eval(),ck["config"]
