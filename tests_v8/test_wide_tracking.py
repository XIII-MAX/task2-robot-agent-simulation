import unittest
from closed_loop_v8.controllers import DifferentialController
from closed_loop_v8.cooperation_adapter import direct_segment_supported
class TestWideTracking(unittest.TestCase):
 def test_approach_avoids_received_target_instead_of_driving_through_it(self):
  import numpy as np
  from closed_loop_v8.scene_automation import SurfaceMap
  from closed_loop_v8.cooperation_adapter import approach_navigation,peer_segment_clear
  nav=SurfaceMap(np.zeros((41,41)),np.ones((41,41),bool),[-4,-4],.25,body_clear_safe=np.ones((41,41),bool))
  dynamic=approach_navigation(nav,[3,0],[],{'position':[0,0,0]})
  route=dynamic.plan([3,0],[-1.8,1.5]);self.assertFalse(dynamic.is_safe([0,0]))
  self.assertTrue(all(peer_segment_clear(a,b,[[0,0]],1.1) for a,b in zip(route,route[1:])))
  self.assertTrue(nav.is_safe([0,0]))
 def test_ground_approach_routes_around_a_nearby_peer_without_changing_static_map(self):
  import numpy as np
  from closed_loop_v8.scene_automation import SurfaceMap
  from closed_loop_v8.cooperation_adapter import peer_navigation,peer_segment_clear
  nav=SurfaceMap(np.zeros((41,41)),np.ones((41,41),bool),[-2,-4],.25,body_clear_safe=np.ones((41,41),bool))
  dynamic=peer_navigation(nav,[0,0],[[2,0]])
  route=dynamic.plan([0,0],[5,0]);self.assertFalse(peer_segment_clear([0,0],[5,0],[[2,0]]))
  self.assertTrue(all(peer_segment_clear(a,b,[[2,0]],1.4) for a,b in zip(route,route[1:])))
  self.assertTrue(nav.is_safe([2,0]));self.assertFalse(dynamic.is_safe([2,0]))
 def test_near_target_reverse_uses_both_wheels_in_reverse(self):
  c=DifferentialController(max_speed=.35,tolerance=.04,allow_reverse=True);left,right=c.command([0,0],0,[-.5,0]);self.assertLess(left,0);self.assertLess(right,0);self.assertAlmostEqual(left,right)
 def test_direct_tracking_requires_every_supported_sample(self):
  class Nav:
   step=.8
   def is_safe(self,p):return not .4<p[0]<.6
   def body_is_clear(self,p):return True
  self.assertFalse(direct_segment_supported(Nav(),[0,0],[1,0]))
  self.assertTrue(direct_segment_supported(Nav(),[0,0],[0,1]))
  self.assertFalse(direct_segment_supported(Nav(),[0,0],[0,10]))
