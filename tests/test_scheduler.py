import json
import unittest
from pathlib import Path
import numpy as np
import torch
from robotlink.settings import config,check,ROOT
from robotlink.env import RobotEnv
from robotlink.learning.observation import Observation
from robotlink.communication.contracts import Request,Transmission
from robotlink.network.radio import Radio
from robotlink.scheduler.queue import Ledger
from robotlink.scheduler.policy import decide
from robotlink.scheduler.dispatch import plan
from robotlink.learning.model import load
from robotlink.adapters.infer import respond


class Scheduling(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)

    def setUp(self):
        self.c=config()
        self.xy=np.array([[1.,0],[2.,0],[3.,0]])
        self.q=Ledger(self.c,self.xy)
        self.prev=dict(links_up=[True]*3,busy=0.,ap_tx=0.,control=1.)

    def test_multi_recipient_repair_and_expiry(self):
        j=Request(1,"image",0,(1,2),0,240000,3,1200)
        self.q.add([j],self.xy)
        self.q.receive([(1,0,1,10000),(1,1,1,10001),(1,1,1,10003),(1,1,2,10011)])
        self.assertEqual(self.q.settle(60000,True)["backlog"],1)
        o=Observation.from_env(self.c,60000,self.q,self.prev)
        _,cmd=plan(o,decide(o,"direct"))
        self.assertEqual({(r.dst,r.first,r.count) for r in cmd},{(1,2,1),(2,0,1),(2,2,1)})
        self.q.receive([(1,2,1,230000000),(1,0,2,239999999),(1,2,2,240000001)])
        m=self.q.settle(240000,True)
        self.assertEqual((m["image_due"],m["image_ok"],m["useful_bytes"]),(1,0,0))

    def test_redundancy_counts_once_and_uses_original_timestamp(self):
        j=Request(1,"person",0,(1,2),5000,45000,1,192)
        self.q.add([j],self.xy)
        self.q.receive([(1,0,1,11000000),(1,0,1,15000000),(1,0,2,45000000)])
        r=self.q.settle(60000,True)
        self.assertEqual((r["alert_ok"],r["alert_latency_sum"],r["alert_coverage"]),(1,40,1))
        self.assertEqual(self.q.summary[0]["timely"],2)

    def test_never_sent_still_counts(self):
        self.q.add([Request(1,"video",0,(1,2),0,55000,5,1200),
                    Request(2,"person",0,(1,2),0,40000,1,192)],self.xy)
        m=self.q.settle(60000,True)
        self.assertEqual((m["video_parts"],m["video_timely"],m["alert_due"],m["alert_ok"]),(10,0,1,0))

    def test_subscription_changes_and_missing_age(self):
        self.q.add([Request(1,"sensor",0,(1,),0,45000,1,160)],self.xy)
        self.q.receive([(1,0,1,1000000)])
        self.assertEqual(self.q.settle(60000,True)["sensor_fresh"],1)
        self.q.add([Request(2,"sensor",0,(2,),60000,105000,1,160)],self.xy)
        m=self.q.settle(120000,True)
        self.assertEqual((m["sensor_pairs"],m["sensor_fresh"],m["sensor_unknown"]),(1,0,1))

    def test_one_phy_paths_aggregation_and_late_arrival(self):
        radio=Radio(self.c,11,self.xy)
        try:
            commands=[Transmission(1,0,1,1,0,0,1,1200,100),
                      Transmission(2,1,3,0,128,0,1,48,1200,mode=1),
                      Transmission(0,3,4,0,128,0,1,32,13000,mode=2),
                      Transmission(3,1,2,0,0,0,1,1200,49999)]
            radio.submit(0,self.xy,commands)
            r=radio.collect()
            self.assertEqual((r.direct,r.bundles,r.packets),(1,1,4))
            self.assertTrue(all(r.associated))
            self.assertIn((1,1),{(v[0],v[2]) for v in r.receipts})
            self.assertIn((2,2),{(v[0],v[2]) for v in r.receipts})
            radio.submit(1,self.xy,[])
            self.assertTrue(any(k==3 and ns>=50000000 for k,_,_,ns in radio.collect().receipts))
        finally:
            radio.close()

    def test_bad_inputs(self):
        for values in (dict(scenario="B"),dict(architecture="decentralized"),
                       dict(tick_ms=3),dict(setup_ms=60),dict(channel_width_mhz=80)):
            with self.assertRaises(ValueError): check(dict(self.c,**values),6)
        with self.assertRaises(ValueError): Request(1,"management",0,(1,),0,100,1,96).check(3)
        with self.assertRaises(ValueError): Request(1,"image",0,(True,),0,100,1,96).check(3)

    def test_warm_feedback_timestamps(self):
        radio=Radio(dict(self.c,warm_management=True),435,self.xy)
        try:
            self.assertGreater(radio.shift_ns,0)
            radio.submit(0,self.xy,[Transmission(1,3,0,0,192,0,1,96,1000)])
            r=radio.collect()
            self.assertEqual(len(r.receipts),1)
            self.assertTrue(1000000<=r.receipts[0][3]<50000000)
        finally:
            radio.close()

    def test_central_must_grant_and_mask(self):
        from robotlink.scheduler.policy import grants
        self.c['mission']['roles']=['group']
        self.q.add([Request(1,'video',0,(1,2),240000,290000,5,1200,request_direct=True),
                    Request(2,'video',0,(2,),240000,290000,5,1200)],self.xy)
        self.q.pose_time[:]=[240000,0,180000]
        o=Observation.from_env(self.c,240000,self.q,self.prev)
        self.assertTrue(all(v['route']=='AP' for v in grants(o,decide(o,'ap'))))
        a=decide(o,'direct')
        self.assertEqual([v['route'] for v in grants(o,a)],['AP','DIRECT','AP'])
        self.assertEqual({(z.id,z.dst,z.peer) for z in plan(o,a)[1]}, {(1,1,0),(1,2,1),(2,2,0)})
        a.routes.reshape(4,4,3)[0,1,0]=1
        with self.assertRaises(ValueError): plan(o,a)
        self.c['permissions']['direct_enabled']=False
        o=Observation.from_env(self.c,240000,self.q,self.prev)
        self.assertFalse(o.graph['mask'][2:,1].any())

    def test_priority_remap_changes_queue_tos_and_reward(self):
        from robotlink.learning.reward import utility
        self.q.add([Request(1,'image',0,(1,),0,350000,90,1200),
                    Request(2,'video',1,(0,),0,50000,80,1200)],self.xy)
        scores=[]
        for high,low in [('image','video'),('video','image')]:
            self.c['priority']['traffic'].update({high:'P0',low:'P2'})
            o=Observation.from_env(self.c,0,self.q,self.prev)
            a=decide(o,'direct')
            a.action[0]=0
            cmd=plan(o,a)[1]
            self.assertEqual({z.id for z in cmd},{1 if high=='image' else 2})
            self.assertEqual({z.tos for z in cmd},{192})
            scores.append(utility(dict(image_ok=1,image_due=1,ap_tx=0,busy=0,associated=1),self.c,3))
        self.assertGreater(scores[0],scores[1])

    def test_reservation_without_overdraft_or_repeats(self):
        self.q.add([Request(1,'image',0,(1,2),0,350000,48,1200),
                    Request(2,'video',1,(0,),0,50000,90,1200)],self.xy)
        self.q.receive([(1,0,1,500000),(1,3,1,700000)])
        o=Observation.from_env(self.c,0,self.q,self.prev)
        a=decide(o,'direct')
        for share in range(3):
            a.action[:2]=[0,share]
            settings,cmd=plan(o,a)
            self.assertLessEqual(sum(z.size*z.count for z in cmd)*8,settings['budget']*o.dt)
            pkt=[(z.dst,i) for z in cmd if z.id==1 for i in range(z.first,z.first+z.count)]
            self.assertNotIn((1,0),pkt)
            self.assertNotIn((1,3),pkt)
            self.assertEqual(len(set(pkt)),len(pkt))
            for d in (1,2): self.assertTrue(any(j==d for j,_ in pkt))

    def test_cycle_reward_paid_once_after_all_issued_obligations(self):
        for ok in (True,False):
            q=Ledger(self.c,self.xy)
            items=[Request(i,k,0,(1,),0,50000 if k!='image' else 150000,1,96,'C1',
                       'detected' if k=='image' else k) for i,k in enumerate(('image','can','claim','complete'),1)]
            q.add(items,self.xy)
            q.receive([(i,0,1,20000) for i in (2,3,4)])
            self.assertEqual(q.settle(50000,True).get('coord_due',0),0)
            if ok:q.receive([(1,0,1,70000000)])
            new=q.settle(150000,True)
            self.assertEqual((new['coord_due'],new['coord_ok']),(1,int(ok)))
            self.assertEqual(q.settle(200000,True).get('coord_due',0),0)

    def test_event_acl_and_position_in_inference(self):
        c=config('factory_guide')
        j=Request(1,'person',0,(1,),0,40000,1,192)
        data=dict(interrupt=j.record(),robots=6)
        self.assertEqual(respond(c,data,'edf',None,200)['status'],'event')
        data['interrupt']['targets']=[2]
        self.assertEqual(respond(c,data,'edf',None,200)['status'],'fallback')
        data['interrupt']['targets']=[1]
        self.assertEqual(respond(c,data,'edf',None,41000)['status'],'fallback')
        self.assertEqual(respond(config('factory_solo'),data,'edf',None,200)['status'],'fallback')
        with RobotEnv(c) as e:
            e.reset(seed=127,options={'trace':True})
            e.step(decide(e.obs,'direct'))
            row=json.loads(json.dumps(e.log[0]))
            result=respond(c,row,'direct',None,0,True)
            self.assertTrue(result['same_action'] and result['same_commands'])
            self.assertEqual(result['grants'],row['grants'])
            self.assertEqual(respond(c,row,'direct',None,60000)['status'],'fallback')
            pos=next(p for p in row['observation']['queue'] if p['request']['kind']=='position')
            pos['request']['targets']=[1]
            self.assertEqual(respond(c,row,'direct',None,0)['status'],'fallback')

    def test_masked_policy_and_scheduling_off(self):
        model=load(ROOT/'models/policy.pt')[0]
        c=config(ROOT/'config/answers-example.yaml')
        with RobotEnv(dict(c,steps=10)) as e:
            state,_=e.reset(seed=192)
            self.assertTrue(e.observation_space.contains(state))
            while True:
                a=decide(e.obs,'ppo',model)
                self.assertTrue(e.action_space.contains(a.action))
                self.assertEqual(a.action[:2].tolist(),[1,1])
                state,r,done,_,m=e.step(a)
                self.assertTrue(np.isfinite(r))
                self.assertFalse(any(z.dst==e.n and z.peer for z in e.commands))
                if done: break
            self.assertFalse(e.ledger.pending)

    def test_nearby_event_runtime_checks_receivers(self):
        c=config('factory_nearby')
        xy=[[0,0],[3,0],[12,0],[13,1],[15,0],[15,3]]
        j=Request(1,'obstacle',0,(1,6),500000,555000,1,192)
        d=dict(interrupt=j.record(),robots=6,event_xy=xy)
        self.assertEqual(respond(c,d,'ppo',None,500010)['status'],'event')
        d['interrupt']['targets']=[2,6]
        self.assertEqual(respond(c,d,'ppo',None,500010)['status'],'fallback')

    def test_grant_not_open_to_arbitrary_robot(self):
        c=config('factory_guide')
        with RobotEnv(c) as env:
            env.reset(seed=175)
            state=env.obs.record()
            j=next(p for p in state['queue'] if p['request']['kind']=='sensor')
            j['request']['targets']=[3]
            self.assertEqual(respond(c,state,'direct',None,0)['status'],'fallback')

    def test_absolute_clock_timed_notification(self):
        c=config('factory_nearby')
        origin=1800000000000000
        xy=[[0,0],[3,0],[12,0],[13,1],[15,0],[15,3]]
        j=Request(1,'obstacle',0,(1,6),origin+500000,origin+555000,1,192)
        d=dict(interrupt=j.record(),robots=6,event_xy=xy)
        self.assertEqual(respond(c,d,'ppo',None,origin+500010)['status'],'fallback')
        d['mission_start_us']=origin
        self.assertEqual(respond(c,d,'ppo',None,origin+500010)['status'],'event')
