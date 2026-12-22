import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import numpy as np

from robotlink.settings import config,check,ROOT
from robotlink.tasks.workload import Workload
from robotlink.communication.recipients import FleetPlan,validate_scope
from robotlink.communication.generator import Generator
from robotlink.communication.contracts import Request
from generate import export,validate

class Mission(unittest.TestCase):
    def test_profile_contracts_and_scopes(self):
        for name in config()['eval_scenarios']:
            c=config(name)
            n=c['robots']
            with self.subTest(name=name):
                work=Workload(c,n,15981)
                roster=FleetPlan(c,n)
                for tick,w in enumerate(work.windows):
                    heartbeats=[]
                    for j in w.regular+w.interrupts:
                        validate_scope(c,n,j,roster,w.xy)
                        if j.kind=='management':
                            heartbeats.append((j.src,j.targets[0]))
                        if j.kind=='position':
                            self.assertEqual(j.targets,(n,))
                        if j.request_direct:
                            self.assertNotIn(n,j.targets)
                    self.assertCountEqual(heartbeats,[(i,n) for i in range(n)]+[(n,i) for i in range(n)])

    def test_central_assignment_local_avoidance(self):
        c=config('factory_solo')
        work=Workload(c,6,15961)
        holds=0
        tasks={}
        for e in work.trail:
            if not e['object_id'].startswith('C'): continue
            seq=tasks.setdefault(e['object_id'],[])
            seq.append(e)
            self.assertEqual(len({v['src'] for v in seq}),1)
            self.assertEqual([v['kind'] for v in seq],['detected','claim','pickup','complete'][:len(seq)])
        for f,g in zip(work.windows,work.windows[1:]):
            self.assertFalse(f.interrupts)
            self.assertTrue(all(j.kind in ('position','management') for j in f.regular))
            for i,phase in enumerate(f.state['phases']):
                if phase=='yield':
                    np.testing.assert_equal(f.xy[i],g.xy[i])
                    holds+=1
        self.assertGreater(holds,0)
        self.assertTrue(any(len(v)==4 for v in tasks.values()))

    def test_designated_guide_even_if_not_nearest(self):
        c=config('factory_guide')
        xy=np.array([[0,0],[12,0],[1,0],[3,0],[0,5],[0,7]])
        mock=Generator(c,6,np.random.default_rng(0))
        reg,events=mock.issue_window(0,xy,[('person',0,'H1',0),('detected',0,'C1',0),('stream',0,'C1',3.6)],True)
        self.assertEqual([j.targets for j in events],[(1,),(1,)])
        for j in reg:
            if j.kind in ('video','image') or j.kind=='sensor' and j.src==0:
                self.assertEqual(j.targets,(1,))
                self.assertTrue(j.request_direct)
        c['mission']['copy_manager']=True
        self.assertEqual(mock.plan.notify(0,'obstacle',1,xy),(1,6))

    def test_feature_toggle_no_followup_leak(self):
        c=config('factory_guide')
        c['mission']['share']['can']=False
        c['tasks'].update(evidence_on_alert=True,sensor_on_alert=True)
        c['mission']['windows']=[[1,2]]
        mock=Generator(c,6,np.random.default_rng(0))
        for t in range(3):
            reg,events=mock.issue_window(t,np.zeros((6,2)),[('person',0,'H1',0),('detected',0,'C1',0),('stream',0,'C1',3.6)],True)
            self.assertEqual([j.kind for j in events],['person'] if t==1 else [])
            self.assertFalse(any(j.kind in ('image','video') or j.trigger=='person' for j in reg))

    def test_nearby_plus_manager_and_solo_exclusion(self):
        c=config('factory_nearby')
        c['mission']['roles']=['nearby','solo','nearby','nearby']
        plan=FleetPlan(c,4)
        xy=np.array([[0,0],[1,1],[12,0],[0,5]])
        for t in (9,55,79,110):
            self.assertEqual(plan.notify(0,'person',t,xy),())
        self.assertEqual(plan.notify(0,'person',10,xy),(3,4))
        self.assertEqual(plan.notify(1,'person',10,xy),())
        self.assertEqual(plan.notify(2,'obstacle',80,xy),(4,))

    def test_schema_and_export(self):
        c=config('factory_cluster')
        with TemporaryDirectory() as out:
            dest=Path(out)/'samples'
            counts=export(c,15961,dest)
            r=dest/'requests.jsonl'
            self.assertEqual(validate(r,6,c),counts)
            raw=json.loads((dest/'examples.json').read_text())
            self.assertTrue(any(j['kind']=='image' and len(j['targets'])==2 for j in raw))
            self.assertEqual(set(raw[0]),set(json.loads((ROOT/'config/request.schema.json').read_text())['required']))
            r.write_text((json.dumps(raw[0])+'\n')*2)
            with self.assertRaises(ValueError): validate(r,6,c)

    def test_config_rejects_invalid(self):
        for key in ['permissions: {direct_enabled: 1}','mission: {roles: [unknown]}',
                        'services: {position: {recipients: all_robots}}',
                        'priority: {traffic: {video: P4}}','mission: {partners: [[0]]}',
                        'services: {management: {allowed_routes: [direct]}}',
                        'mission: {windows: [[2, 1]]}','wrong: 2']:
            with TemporaryDirectory() as tmp:
                f=Path(tmp)/'test.yaml'; f.write_text(key)
                with self.assertRaises(ValueError): config(f)

    def test_reproducible_task_trace(self):
        self.assertEqual(Workload(config(),6,13001).digest,Workload(config('factory_congested'),6,13001).digest)

    def test_no_published_tasks_on_solo(self):
        for kind,src,target,ask in [('position',0,1,False),('management',0,6,True),('image',0,6,True)]:
            with self.assertRaises(ValueError): Request(1,kind,src,(target,),0,50000,1,96,request_direct=ask).check(6)

    def test_central_assignment_resolves_conflict(self):
        from robotlink.tasks.allocator import FleetAllocator
        from types import SimpleNamespace
        floor=SimpleNamespace(lane=[0,0],sign=[1,1],cans=[dict(owner=None,lane=0,x=1)])
        xy=np.array([[0,0],[0,0]])
        manager=FleetAllocator()
        self.assertEqual(list(manager.assign(floor,xy,[1,0],1.35)),[0])
        self.assertEqual(manager.assign(floor,xy,[1],1.35),{})

    def test_selective_link_requests(self):
        c=config(ROOT/'config/ap-first.yaml')
        w=Workload(c,c['robots'],15961)
        reqs=[j for f in w.windows for j in f.regular]
        self.assertTrue(any(j.kind=='sensor' for j in reqs))
        self.assertTrue(any(j.kind=='video' for j in reqs))
        self.assertTrue(all(j.request_direct==(j.kind in ('video','image')) for j in reqs))
