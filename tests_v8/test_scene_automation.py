import unittest
import numpy as np


class TestSceneAutomation(unittest.TestCase):
    def test_scale_uses_independent_objects_and_rejects_inconsistent_or_sparse_evidence(self):
        from closed_loop_v8.scene_automation import estimate_scale
        cars=[{'length_source':4.5/s,'center_source':[i,0,0]} for i,s in enumerate([20,21,19])]
        a=estimate_scale(cars)
        self.assertEqual(a['status'],'estimated');self.assertAlmostEqual(a['scale'],20)
        self.assertFalse(a['metric_calibrated']);self.assertGreater(a['interval'][1],a['scale'])
        with self.assertRaises(ValueError):estimate_scale(cars[:1]*4)
        with self.assertRaises(ValueError):estimate_scale([dict(x,length_source=l) for x,l in zip(cars,[.1,.3,.7])])

    def test_cache_changes_when_source_or_algorithm_changes(self):
        from closed_loop_v8.scene_automation import cache_key
        self.assertEqual(cache_key('a',{'version':1}),cache_key('a',{'version':1}))
        self.assertNotEqual(cache_key('a',{'version':1}),cache_key('b',{'version':1}))
        self.assertNotEqual(cache_key('a',{'version':1}),cache_key('a',{'version':2}))

    def test_route_avoids_car_and_unknown_geometry_and_rejects_unsafe_goal(self):
        from closed_loop_v8.scene_automation import SurfaceMap
        height=np.zeros((30,30));safe=np.ones((30,30),bool);safe[12:18,8:20]=False;safe[0:3,:]=False
        m=SurfaceMap(height,safe,[0,0],.1)
        path=m.plan([.6,1.5],[2.4,1.5])
        self.assertTrue(all(m.is_safe(p[:2]) for p in path));self.assertGreater(len(path),2)
        with self.assertRaises(ValueError):m.plan([.6,1.5],[1.5,1.5])
        with self.assertRaises(ValueError):m.plan([.1,1.5],[.6,1.5])

    def test_height_guard_rejects_old_flat_floor_under_visible_road(self):
        from closed_loop_v8.scene_automation import SurfaceMap
        m=SurfaceMap(np.full((20,20),-.275),np.ones((20,20),bool),[-1,-1],.1)
        # At source scale1 this threshold is deliberately expressed in its units.
        self.assertFalse(m.contact_ok([0,0,-.288+.0083648],.0083648,tolerance=.002))
        self.assertTrue(m.contact_ok([0,0,-.275+.0083648],.0083648,tolerance=.002))

    def test_ground_tool_schema_has_only_xy_and_aerial_requires_xyz(self):
        from closed_loop_v8.agent import tools_for_kind
        for kind,length in [('ground',2),('aerial',3)]:
            tool=next(t for t in tools_for_kind(kind) if t['function']['name']=='navigate')
            schema=tool['function']['parameters']['properties']['target']
            self.assertEqual(schema['minItems'],length);self.assertEqual(schema['maxItems'],length)

    def test_successful_hold_does_not_request_model_again_only_because_epoch_changed(self):
        from closed_loop_v8.agent import RobotAgent
        import copy
        a=RobotAgent('G1',mode='rule_fallback');o={'self':{'id':'G1','kind':'ground','position':[0,0,0]},'sector':[0,0],'epoch':1}
        a.decide(o);a.feedback('s',{'skill':'stop','status':'succeeded'})
        after=copy.deepcopy(o);after.update(epoch=2,last_result={'skill':'stop','status':'succeeded'})
        self.assertFalse(a.needs_decision(after))
        after['objects']=[{'id':'P1','status':'unverified','position':[1,0,0]}]
        self.assertTrue(a.needs_decision(after))

    def test_navigation_coverage_error_is_not_reported_as_broken_controller(self):
        from closed_loop_v8.scene_automation import NavigationError
        from closed_loop_v8.skills import SkillGateway
        from tests_v8.test_skills_agents import Physics
        p=Physics()
        def unsupported(*args):raise NavigationError('unsupported_endpoint')
        p.move=unsupported;g=SkillGateway(p,{})
        result=g.submit('G1',{'action_id':'a','agent_id':'G1','epoch':1,'skill':'navigate','args':{'target':[1,1]}})
        self.assertEqual(result['status'],'failed');self.assertEqual(result['reason'],'unsupported_endpoint')

    def test_aerial_clearance_does_not_require_ground_robot_footprint(self):
        from closed_loop_v8.scene_automation import SurfaceMap
        safe=np.zeros((20,20),bool);safe[5:15,5:15]=True
        m=SurfaceMap(np.zeros((20,20)),safe,[0,0],.1)
        with self.assertRaises(ValueError):m.plan([.4,.8],[1,1])
        self.assertTrue(m.plan([.4,.8],[1,1],kind='aerial'))

    def test_full_scene_aerial_route_respects_observed_mask_and_roof_height(self):
        from closed_loop_v8.scene_automation import SurfaceMap
        ground=np.zeros((10,10),bool);air=np.zeros_like(ground);air[2:8,4]=True
        tops=np.full((10,10),3.)
        m=SurfaceMap(np.zeros((10,10)),ground,[0,0],1,aerial_safe=air,surface_top=tops)
        path=m.plan([2,4],[7,4],kind='aerial')
        self.assertTrue(all(p[2]==3 for p in path));self.assertEqual(m.z([3,4],kind='aerial'),3)
        with self.assertRaises(ValueError):m.plan([1,4],[7,4],kind='aerial')

    def test_body_clearance_guard_is_independent_of_floor_contact(self):
        from closed_loop_v8.scene_automation import SurfaceMap
        clear=np.ones((10,10),bool);clear[5,5]=False
        m=SurfaceMap(np.zeros((10,10)),np.ones((10,10),bool),[0,0],1,body_clear_safe=clear)
        self.assertTrue(m.contact_ok([5,5,.250943615]));self.assertFalse(m.body_is_clear([5,5]));self.assertTrue(m.body_is_clear([2,2]))

    def test_long_navigation_deadline_uses_physical_route_eta(self):
        from closed_loop_v8.skills import SkillGateway
        from tests_v8.test_skills_agents import Physics
        p=Physics();p.move=lambda *args:{'eta_seconds':70.,'path_length_m':24.5}
        g=SkillGateway(p,{})
        result=g.submit('G1',{'action_id':'long','agent_id':'G1','epoch':1,'skill':'navigate','args':{'target':[1,1]}})
        self.assertEqual(result['status'],'running');self.assertEqual(result['deadline'],155.)


if __name__=='__main__':unittest.main()
