import unittest
import numpy as np
from closed_loop_v8.geometry import camera_quaternion,quaternion_matrix
from tests_v8.test_skills_agents import Physics
from closed_loop_v8.skills import SkillGateway


class TestSceneRepair(unittest.TestCase):
    def test_camera_parallel_custom_up_is_finite_orthonormal(self):
        for up in ([0,1,0],[0,-1,0],[0,0,0],[float('nan'),0,1]):
            if not np.isfinite(up).all() or np.linalg.norm(up)==0:
                with self.assertRaises(ValueError):camera_quaternion([0,0,0],[0,1,0],up)
            else:
                r=quaternion_matrix(camera_quaternion([0,0,0],[0,1,0],up))
                np.testing.assert_allclose(r.T@r,np.eye(3),atol=1e-7)
                np.testing.assert_allclose(r@[0,0,-1],[0,1,0],atol=1e-7)

    def test_scene_alignment_roundtrip_and_source_metric_evidence(self):
        from closed_loop_v8.alignment import SceneAlignment
        a=SceneAlignment.load('config/scene_alignment.json')
        self.assertEqual(a.scale,30);self.assertFalse(a.metric_calibrated)
        p=np.array([[1,2,3],[-2,3,-1]])
        np.testing.assert_allclose(a.inverse(a.transform(p)),p,atol=1e-8)
        bad=a.to_dict();bad['rotation'][0][0]+=1
        with self.assertRaises(ValueError):SceneAlignment.from_dict(bad)

    def test_local_collision_has_fixed_metric_step_and_sensible_c_altitudes(self):
        from tools_v8.prepare_scene import local_road_config
        cfg,vertices,faces=local_road_config()
        self.assertEqual(cfg['scene_scale'],30)
        self.assertLessEqual(np.max(np.diff(np.unique(vertices[:,0]))),.251)
        self.assertLessEqual(np.max(np.diff(np.unique(vertices[:,1]))),.251)
        floor=cfg['ground_reference_z'];self.assertTrue(faces.size)
        self.assertTrue(cfg['dynamic_boxes']);self.assertTrue(cfg['collision_boxes'])
        for actor,p in cfg['starts'].items():
            if actor.startswith('U'):self.assertTrue(.4 < p[2]-floor < 6)

    def test_relative_altitude_allows_below_world_zero_and_vertical_progress(self):
        physics=Physics();physics.positions['U1']=[0,0,-7]
        g=SkillGateway(physics,{},ground_reference_z=-9,altitude_range=(.4,6))
        request={'action_id':'v','agent_id':'U1','epoch':1,'skill':'navigate','args':{'target':[0,0,-4]}}
        self.assertEqual(g.submit('U1',request)['status'],'running')
        for t in range(1,9):
            physics.positions['U1'][2]+=.1;g.update(t)
        self.assertEqual(g.get('U1','v')['status'],'running')
        g.cancel('U1','v');request['action_id']='bad';request['args']['target'][2]=1
        self.assertEqual(g.submit('U1',request)['reason'],'invalid_altitude')

    def test_rule_aerial_sector_requires_vertical_arrival(self):
        from closed_loop_v8.agent import RobotAgent
        a=RobotAgent('U1',mode='rule_fallback')
        observation={'self':{'id':'U1','kind':'aerial','position':[0,0,2]},'sector':[0,0,3]}
        calls=a.decide(observation)
        self.assertEqual(len(calls),1);self.assertNotIn('sector_done',a.memory)


if __name__=='__main__':unittest.main()
