import unittest
import numpy as np

class TestWheelRateLimiter(unittest.TestCase):
 def test_blocked_approach_stops_immediately_instead_of_slewing_toward_obstacle(self):
  from unittest.mock import patch,Mock
  from closed_loop_v8.cooperation_adapter import CooperationAdapter
  from closed_loop_v8.controllers import WheelRateLimiter,DifferentialController
  from closed_loop_v8.scene_automation import SurfaceMap,NavigationError
  adapter=CooperationAdapter.__new__(CooperationAdapter)
  adapter._move_requests={};adapter._long_approach_anchors={};adapter.kinds={'G1':'ground','G2':'ground'};adapter.robots={'G1':None,'G2':None}
  adapter.paths={'G1':[[2,0,0]]};adapter.targets={};adapter.controllers={'G1':DifferentialController()};adapter.face_targets={};adapter.camera_estimates={}
  adapter.scenario={'long_road_navigation':True,'cooperation':{'exploration':{'continue_unselected_ground_search':True}}}
  adapter.surface_map=SurfaceMap(np.zeros((101,101)),np.ones((101,101),bool),[-5,-5],.1,body_clear_safe=np.ones((101,101),bool))
  adapter.state=lambda a:{'position':[0,0,.25] if a=='G1' else [1,0,.25]}
  limiter=WheelRateLimiter(4.);limiter.command([4,4],1.);adapter.wheel_rate_limiters={'G1':limiter}
  blocked=Mock();blocked.plan.side_effect=NavigationError('blocked')
  with patch('closed_loop_v8.cooperation_adapter.approach_navigation',return_value=blocked):result=adapter.move_exact('G1',[4,0])
  self.assertIs(result,False)
  np.testing.assert_allclose(limiter.previous,[0,0]);self.assertEqual(adapter.paths['G1'],[])
 def test_velocity_reversal_and_restart_have_bounded_physical_acceleration(self):
  from closed_loop_v8.controllers import WheelRateLimiter
  limiter=WheelRateLimiter(4.)
  previous=np.zeros(2)
  for desired in [(5.,5.)]*150+[(-2.,2.)]*150+[(0.,0.)]*150:
   current=np.array(limiter.command(desired,1/120))
   self.assertTrue(np.all(abs(current-previous)<=4/120+1e-12));previous=current
  np.testing.assert_allclose(previous,[0,0],atol=1e-12)
  limiter.reset();np.testing.assert_allclose(limiter.command([3.,-3.],.1),[.4,-.4])
 def test_invalid_actuator_values_do_not_contaminate_next_command(self):
  from closed_loop_v8.controllers import WheelRateLimiter
  limiter=WheelRateLimiter(4.)
  for desired,dt in [([1,float('nan')],.01),([1,2],0),([1,2],float('inf'))]:
   with self.assertRaises(ValueError):limiter.command(desired,dt)
  np.testing.assert_allclose(limiter.command([3,3],.1),[.4,.4])
