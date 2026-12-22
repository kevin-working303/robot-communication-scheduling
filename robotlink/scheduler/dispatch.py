"""Central decision -> authorized transmissions. Event interrupts inherit the central AP rule."""
from .priority import protected,event_commands
from .bandwidth import bulk

def plan(o,decision):
    decision.validate(o)
    routes=decision.routes.reshape(o.n+1,o.n+1,3)
    policy=decision.describe(o.c)
    commands=protected(o,policy,routes)+bulk(o,policy,routes)
    return policy,sorted(commands,key=lambda x:x.offset_us)

def interrupts(o,policy,events):
    return [cmd for j in events for cmd in event_commands(o.c,o.n,o.now,j)]
