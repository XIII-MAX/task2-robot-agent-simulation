"""Mock-only loop integration; never native physics or real model evidence."""
import copy,json,tempfile,time,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from closed_loop_v8.run_demo import run


class MockAdapter:
    def __init__(self,cfg,out):
        self.cfg=cfg;self.positions=copy.deepcopy(cfg['starts']);self.targets=copy.deepcopy(self.positions);self.robots=dict(self.positions);self.follow_cameras={}
        self.output_dir=Path(out);self.surface_audit={'violations':0,'gaussian_body_violations':0};self.peer_audit={};self.nurec_volumes=0;self.sensor_time=0
    def state(self,a):return {'id':a,'kind':'aerial' if a.startswith('U') else 'ground','position':self.positions[a][:],'orientation':[1,0,0,0],'velocity':[0,0,0],'angular_velocity':[0,0,0]}
    def move(self,a,target):self.targets[a]=list(target) if len(target)==3 else list(target)+[self.positions[a][2]]
    def stop(self,a):self.targets[a]=self.positions[a][:]
    def tick(self,render=True):
        for a in self.positions:
            delta=np.array(self.targets[a])-self.positions[a];length=np.linalg.norm(delta)
            if length>0:self.positions[a]=(np.array(self.positions[a])+delta*min(1.,.08/length)).tolist()
        time.sleep(.0005) # Yield to actual inference-worker threads used by the loop.
    def rgb(self,*args):return np.full((18,32,3),180,np.uint8)
    def capture(self,path):Path(path).write_bytes(b'MOCK_ONLY_NOT_NATIVE_RGB')
    def camera_metadata(self):return {'eye':[0,-10,10],'target':[0,0,0],'resolution':[32,18]}
    def direct_incident_view(self,snapshot):pass
    def set_incident_state(self,status):pass
    def incident_visible(self,a,obj):return a.startswith('U')
    def response_candidate(self,a,obj):return {'actor':a,'path_length_m':2.,'approach_position':[2.8,0.]} if a=='G1' else None
    def authorize_incident_response(self,*args):pass
    def inspection_evidence(self,*args):return {'source':'MOCK_ONLY','rgb_path':'MOCK_NOT_A_FILE'}
    def close(self):pass


class MockModel:
    def __init__(self,a,log,profile):self.owner=a;self.profile=profile;self.model='MOCK_ONLY';self.calls=0;self.last_receipt=None
    def turn(self,messages,tools,tick=None):
        self.calls+=1;obs=json.loads(next(m['content'] for m in reversed(messages) if m['role']=='user'));actor=self.owner;objects=obs['objects']
        obj=next((o for o in objects if o.get('candidate_responders') and not o.get('assigned_actor')),None)
        if obj:name,args='assign_response',{'object_id':obj['id'],'responder':'G1'}
        else:
            obj=next((o for o in objects if o.get('assigned_actor')==actor and o['status']!='contained'),None)
            if obj:
                target=obj['approach_position'];distance=np.linalg.norm(np.array(obs['self']['position'][:2])-target)
                if distance>.14:name,args='navigate',{'target':target}
                else:name,args=('isolate' if obj['status']=='verified' else 'verify'),{'object_id':obj['id']}
            elif not obs['patrol']['complete']:name,args='navigate',{'target':obs['patrol']['next_waypoint']}
            else:name,args='stop',{}
        self.last_receipt={'owner':actor,'mode':'mock','response_id':f'MOCK-{actor}-{self.calls}'}
        return {'role':'assistant','content':'MOCK ONLY: '+name,'tool_calls':[{'id':f'{actor}-mock-{self.calls}','type':'function','function':{'name':name,'arguments':json.dumps(args)}}]}


class TestIncidentLoop(unittest.TestCase):
    def test_mock_loop_discovers_dispatches_resumes_and_requires_full_coverage(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);nav=root/'nav.npz';mask=np.zeros((10,4),bool);mask[0,0]=True;mask[4,0]=True;air=np.zeros_like(mask);air[5,0]=True
            np.savez(nav,coverage_ground_mask=mask,coverage_aerial_mask=air,coverage_aerial_radius=np.ones(mask.shape),origin=[0,0],step=1.)
            starts={};routes={}
            for i in range(1,6):
                x=(i-1)*100.;starts[f'G{i}']=[x,0,.25];starts[f'U{i}']=[x,0,20.];routes[f'G{i}']=[[x+4,0]];routes[f'U{i}']=[[x+5,0,20.]]
            cfg={'starts':starts,'patrol_routes':routes,'sectors':{a:r[0] for a,r in routes.items()},'bounds':[-5,600,-5,50],
                'incident':{'id':'A1','position':[1.5,0,.4],'activate_at':1.,'classification':'MOCK_ONLY'},'inspection_range':1.8,
                'sensor_radius':{'ground':1.6,'aerial':6.},'communication_range_m':1000.,'communication_channel':'mission_bus',
                'coverage_grid':str(nav),'coverage_ground_radius':1.6,'max_agent_rounds':30,'wall_time_budget_seconds':30,'record_stride':6,
                'altitude_range':[.1,50.]}
            path=root/'config.json';path.write_text(json.dumps(cfg));profile=SimpleNamespace(provider='MOCK_ONLY',model='MOCK_ONLY')
            settings=SimpleNamespace(for_agent=lambda *args:profile)
            with patch('closed_loop_v8.run_demo.validate_mission_assets',return_value=True),patch('closed_loop_v8.run_demo.load_settings',return_value=settings),\
                 patch('closed_loop_v8.run_demo.AgentModel',MockModel),patch('closed_loop_v8.isaac_adapter.IsaacAdapter',MockAdapter):
                result=run(path,root/'recording',mode='mock',seconds=120,port=0)
            self.assertTrue(result['completed']);self.assertFalse(result['model_live_verified']);self.assertTrue(result['patrol']['complete'])
            self.assertEqual(result['objects']['A1']['status'],'contained')
            self.assertEqual(result['incident_mission']['phase'],'completed')
            events=[json.loads(line) for line in (root/'recording/events.jsonl').read_text(encoding='utf-8').splitlines()]
            self.assertIn('patrol_resumed',{e['event'] for e in events})
            self.assertTrue(all(v['fraction']>=.999 for v in result['patrol']['coverage'].values()))
