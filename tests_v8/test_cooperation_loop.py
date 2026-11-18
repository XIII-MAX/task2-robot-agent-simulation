"""Generated pixels/kinematics fixture: not an Isaac or real-model run."""
import json,math,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from closed_loop_v8.cooperation_run import run_cooperation

class FakeNav:
    def plan(self,start,goal,**kwargs):return [[*start,0.],[*goal,0.]]
class FakeAdapter:
    native_physics=False
    def __init__(self,cfg,out):
        self.scenario=cfg;self.output_dir=out;self.positions={a:np.array(p,float) for a,p in cfg['starts'].items()};self.robots=self.positions;self.kinds={a:'aerial' if a.startswith('U') else 'ground' for a in self.positions};self.goals={a:p.copy() for a,p in self.positions.items()};self.cooperation_time=0.;self.sensor_time=0.;self.surface_map=FakeNav();self.observer_actor='U1';self.target_audit={'runtime_pose_writes':0,'support_violations':0,'distance_m':0.,'maximum_speed_mps':.05};self.surface_audit={'violations':0,'gaussian_body_violations':0};self.peer_audit={};self.nurec_volumes=0
    def state(self,a):return {'id':a,'kind':self.kinds[a],'position':self.positions[a].tolist(),'orientation':[1,0,0,0],'velocity':[0,0,0],'angular_velocity':[0,0,0]}
    def target_state(self):
        t=self.cooperation_time;return {'id':'T1','position':[.6*math.sin(.08*t),.6*math.cos(.08*t),.2],'velocity':[.048*math.cos(.08*t),-.048*math.sin(.08*t),0],'sim_time':t}
    def observe_target(self,a,now):return dict(self.target_state(),sim_time=now,observer=a,source='UNIT_ONLY',ray_hit_path='MOCK_PATH') if a.startswith('U') and now>=1 else None
    def move_exact(self,a,target):self.goals[a]=np.array(target if len(target)==3 else [*target,.25],float)
    def stop(self,a):self.goals[a]=self.positions[a].copy()
    def tick(self,render=True):
        for a,p in self.positions.items():
            delta=self.goals[a]-p;distance=np.linalg.norm(delta)
            if distance:self.positions[a]+=delta*min(1,(1/30)/distance)
        self.target_audit['distance_m']+=.048/30
    def camera_metadata(self):return {'eye':[0,-10,5],'target':[0,0,0],'resolution':[64,48]}
    def rgb(self,*args):return np.full((48,64,3),180,np.uint8)
    def observer_rgb(self):return self.rgb()
    def capture(self,path,*args):
        from PIL import Image
        Image.fromarray(self.rgb()).save(path)
    def close(self):pass

class TestCooperationLoop(unittest.TestCase):
    def test_static_search_goal_retries_after_temporary_navigation_stop(self):
        instances=[]
        class BlockOnce(FakeAdapter):
            def __init__(self,cfg,out):super().__init__(cfg,out);self.attempts=[];instances.append(self)
            def observe_target(self,a,now):return None
            def move_exact(self,a,target):
                if a=='G1':
                    self.attempts.append(self.cooperation_time)
                    if len(self.attempts)==1:self.stop(a);return False
                return super().move_exact(a,target)
        cfg={'starts':{'G1':[0,0,.25],'U1':[0,0,20]},'bounds':[-10,10,-10,10],'record_stride':30,'wall_time_budget_seconds':30,'cooperation':{'search_goals':{'G1':[[6,0]]},'max_model_decisions':20}}
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);config=root/'config.json';config.write_text(json.dumps(cfg))
            with patch('closed_loop_v8.cooperation_run.validate_mission_assets',return_value=True):run_cooperation(config,root/'run',mode='mock',seconds=10,port=0,adapter_factory=BlockOnce)
        adapter=instances[0];self.assertGreaterEqual(len(adapter.attempts),2);self.assertGreater(adapter.positions['G1'][0],5.)
        self.assertGreaterEqual(adapter.attempts[1]-adapter.attempts[0],.49);self.assertLessEqual(len(adapter.attempts),21)
    def test_complete_loop_with_fault_is_marked_fixture_not_native_live_evidence(self):
        starts={}
        for i in range(1,6):
            angle=(i-1)*2*math.pi/5;xy=[3.6*math.cos(angle),3.6*math.sin(angle)]
            starts['G'+str(i)]=[*xy,.25];starts['U'+str(i)]=[*xy,20+2*i]
        cfg={'starts':starts,'bounds':[-10,10,-10,10],'sectors':{a:p for a,p in starts.items()},'sensor_radius':{'ground':2,'aerial':5},'record_stride':30,'wall_time_budget_seconds':30,'cooperation':{'radius':1.8,'fault_after_joint_seconds':3,'observation_fault_duration':15,'hold_seconds':10,'max_model_decisions':100}}
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);config=root/'config.json';config.write_text(json.dumps(cfg))
            with patch('closed_loop_v8.cooperation_run.validate_mission_assets',return_value=True):result=run_cooperation(config,root/'run',mode='mock',seconds=180,port=0,adapter_factory=FakeAdapter)
            self.assertTrue(result['completed']);self.assertFalse(result['native_physics']);self.assertFalse(result['model_live_verified'])
            self.assertTrue(result['cooperation']['tracker_changed']);self.assertTrue(result['cooperation']['pause_observed'])
