"""Experiment boundaries. All simulator times on the Python side are integer microseconds."""
from .overrides import read,merge
from pathlib import Path
import os

ROOT = Path(__file__).resolve().parents[1]
BULK = ("video", "image", "sensor")
ALERT = ("person", "obstacle")
TASK = ("can","claim", "complete")
EVENTS = ALERT + TASK
SERVICES = BULK + ("position","management") + EVENTS

def config(path=None,engine=None):
    # All profiles inherit from one editable reference factory.
    common=read(engine or ROOT/"config/engine.yaml")
    default=ROOT/"scenarios/factory_default.yaml"
    base=read(default)
    c={**common,**base}
    p=Path(path) if path else default
    if not p.suffix:
        p=ROOT/"scenarios"/(str(p)+".yaml")
    if p.resolve()!=default.resolve():
        patch=read(p)
        if p.suffix==".json" and "profile" in patch:
            check(patch,patch["robots"])
            return patch
        c=merge(c,patch)
    answers=os.getenv("ROBOTLINK_ANSWERS")
    if answers:
        layer=read(answers)
        if not isinstance(layer,dict) or "label" in layer:
            raise ValueError("Team overrides must be a mapping without a scenario label")
        c=merge(c,layer)
    c["profile"]=p.stem
    for k in ("sensor","position"):
        c["fresh_ms"][k]=c["services"][k]["max_age_ms"]
    check(c,c["robots"])
    return c


def check(c, n):
    s = c["schedule"]
    if c["version"] != 5 or c["scenario"]!="C" or c["architecture"]!="centralized":
        raise ValueError("Expected V5, C, centralized")
    if (type(n)!=int or type(c["tick_ms"])!=int or not 3<=n<=32 or
            not 30<=c["tick_ms"]<=100 or not 0<=c["setup_ms"]<c["tick_ms"]*.5):
        raise ValueError("Invalid population, period or setup")
    if c["channel_width_mhz"] not in (20,40) or not isinstance(c["known_peers"],bool):
        raise ValueError("Radio configuration")
    if not all(0<=c[k]<=100 for k in ("ap_background_mbps","interference_mbps")):
        raise ValueError("Background traffic")
    if c["steps"]<=0 or any(not 0<c["deadlines_ms"][k]<=2000 for k in SERVICES):
        raise ValueError("Invalid arrival horizon or deadline")
    floor,t=c["floor"],c["tasks"]
    if (floor["layout"] not in ("cluster","spread") or not 1<=floor["aisles"]<=10
        or floor["height_m"]/floor["aisles"]<floor["aisle_width_m"]+0.3
        or floor["aisle_width_m"]<3.6 or floor["width_m"]<16
        or not .1<=floor["speed_mps"][0]<=floor["speed_mps"][1]<=3.
        or not 0<=floor["obstacles"]<=n or not 0<=floor["people"]<=32
        or not 0<t["detection_m"]<=2 or not floor["can_spacing_m"]>=1.5
        or not 0<floor["first_can_m"][0]<=floor["first_can_m"][1]
        or not 0<=t["video_probability"]<=1 or not 0<t["image_kb"][0]<=t["image_kb"][1]<=1000
        or not 0<t["review_ms"]<=10000 or not 0<t["pickup_ms"]<=10000
        or not t["video_mbps"] or not all(0<x<=50 for x in t["video_mbps"])):
        raise ValueError("Invalid factory or task settings")
    if c['tick_ms']!=50 or type(c['event_dispatch_us'])!=int or not 0<=c['event_dispatch_us']<=5000:
        raise ValueError('Unsupported policy clock')
    if any(c["deadlines_ms"][k]>50 for k in ('video','sensor','position','management')):
        raise ValueError('Single-window deadline exceeded')
    if not 0<c['direct_limit_m'] or not 0<=c['max_pose_age_ms'] or not t['nearby_m']>0:
        raise ValueError('Invalid range or telemetry age')
    for k in ('sensor','position'):
        spec=c['services'][k]
        base=1000/spec['frequency_hz'] if spec['frequency_hz']>0 else 0
        if not base or base%50 or base>spec['max_age_ms']:
            raise ValueError('Incompatible cadence')
    for k in ('management','position'):
        if c['services'][k]['recipients']!='central_server' or c['services'][k]['allowed_routes']!=['ap']:
            raise ValueError('Fleet status, position and control use AP only')
    for kind in BULK:
        spec=c['services'][kind]
        if spec['recipients']!='assigned' or spec['allowed_routes'] not in (['ap'],['ap','direct']):
            raise ValueError('Task peers require assigned targets and AP fallback')
    m=c['mission']
    flags=[*c['permissions'].values(),*m['share'].values(),m['request_direct'],m['copy_manager'],
           t['evidence_on_alert'],t['sensor_on_alert'],*(c['services'][k]['enabled'] for k in BULK)]
    if any(type(b)!=bool for b in flags) or type(m['fanout'])!=int or not 2<=m['fanout']<=31:
        raise ValueError('Invalid mission option')
    if not isinstance(m['windows'],list) or any(not isinstance(w,list) or len(w)!=2 or
            any(type(z)!=int for z in w) or not 0<=w[0]<w[1] for w in m['windows']):
        raise ValueError('Expected [start, end) ticks')
    from .communication.recipients import FleetPlan
    FleetPlan(c,n)
    pr=c['priority']
    if set(pr['traffic'])!=set(SERVICES) or not all(v in ('P0','P1','P2') for v in pr['traffic'].values()):
        raise ValueError('Traffic class must be P0, P1 or P2')
    lv=[pr['levels'][k] for k in ('P0','P1','P2')]
    if (not lv[0]['weight']>lv[1]['weight']>lv[2]['weight']>0 or
        any(type(v['tos'])!=int or not 0<=v['tos']<=255 for v in lv)):
        raise ValueError('Invalid class priorities')
    if (len(s['budgets_mbps'])!=3 or not all(0<x<=100 for x in s['budgets_mbps']) or
        len(s['image_shares'])!=3 or not all(0<x<1 for x in s['image_shares']) or
        any(type(s[k])!=int or s[k] not in range(3) for k in ('fixed_budget_index','fixed_share_index'))):
        raise ValueError('Expected three budgets and three image shares')
