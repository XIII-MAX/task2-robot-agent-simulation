import unittest
import numpy as np
from closed_loop_v8.scene_automation import SurfaceMap,NavigationError

class TestRoadDistance(unittest.TestCase):
 def test_tracking_drift_can_drive_back_only_through_explicit_supported_reserve(self):
  from closed_loop_v8.road_navigation import RoadDistance,tracking_safe_mask
  support=np.zeros((33,17),bool);support[1:-1,1:-1]=True;safe=tracking_safe_mask(support,.25,1.2)
  nav=SurfaceMap(np.zeros(safe.shape),safe,[0,0],.25,body_clear_safe=np.ones(safe.shape,bool))
  start=[3.,.75];goal=[6.,2.]
  with self.assertRaises(NavigationError):RoadDistance(nav)(start,goal)
  nav.tracking_support_safe=support
  self.assertGreater(RoadDistance(nav)(start,goal),3.)
  route=nav.plan(start,goal);np.testing.assert_allclose(route[0][:2],start);self.assertTrue(nav.is_safe(route[1][:2]))
  for point in np.linspace(route[0],route[1],30):self.assertTrue(support[nav.cell(point[:2])])
  with self.assertRaises(NavigationError):RoadDistance(nav)([3.,0.],goal)
  with self.assertRaises(NavigationError):nav.plan(start,[6.,.75])
  nav.tracking_support_safe=nav.tracking_support_safe.copy();nav.tracking_support_safe[:,4]=False
  with self.assertRaises(NavigationError):nav.plan(start,goal)
  nav.tracking_support_safe=support;nav.body_clear_safe[:]=False
  with self.assertRaises(NavigationError):RoadDistance(nav)(start,goal)
 def test_tracking_recovery_never_cuts_a_diagonal_corner_of_unknown_floor(self):
  from closed_loop_v8.road_navigation import RoadDistance
  safe=np.zeros((2,2),bool);safe[1,1]=True
  nav=SurfaceMap(np.zeros(safe.shape),safe,[0,0],.5,body_clear_safe=np.ones(safe.shape,bool));nav.tracking_support_safe=np.eye(2,dtype=bool)
  with self.assertRaises(NavigationError):RoadDistance(nav)([0,0],[.5,.5])
 def test_smoother_preserves_astar_corner_exclusion_and_narrow_unsafe_intervals(self):
  from closed_loop_v8.road_navigation import smooth_route
  mask=np.ones((3,3),bool);mask[1,0]=False;nav=SurfaceMap(np.zeros(mask.shape),mask,[0,0],.4)
  result=smooth_route(nav,nav.plan([0,0],[.8,.8]));self.assertGreater(len(result),2)
  mask=np.ones((25,25),bool);mask[3,8]=False;nav=SurfaceMap(np.zeros(mask.shape),mask,[0,0],.4)
  result=smooth_route(nav,nav.plan([0,0],[1.2,4.]))
  for start,goal in zip(result,result[1:]):
   for point in np.linspace(start,goal,5000):self.assertTrue(nav.is_safe(point[:2]))
 def test_tracking_mask_reserves_lateral_margin_and_route_limits_open_loop_length(self):
  from closed_loop_v8.road_navigation import tracking_safe_mask,smooth_route
  mask=np.zeros((101,31),bool);mask[1:100,2:29]=True
  buffered=tracking_safe_mask(mask,.4,margin=1.2)
  self.assertFalse(buffered[50,3]);self.assertTrue(buffered[50,15]);self.assertFalse(np.any(buffered&~mask))
  nav=SurfaceMap(np.zeros(mask.shape),buffered,[0,0],.4)
  route=nav.plan([3,6],[36,6]);result=smooth_route(nav,route)
  self.assertTrue(all(np.linalg.norm(np.array(b[:2])-a[:2])<=8.00001 for a,b in zip(result,result[1:])))
 def test_distance_fields_respect_obstacles_and_no_diagonal_corner_cutting(self):
  from closed_loop_v8.road_navigation import RoadDistance
  mask=np.ones((9,9),bool);mask[4,:8]=False;nav=SurfaceMap(np.zeros(mask.shape),mask,[0,0],1.)
  costs=RoadDistance(nav,cache_size=2);distance=costs([0,0],[8,0])
  self.assertGreater(distance,19.);self.assertEqual(distance,costs([8,0],[0,0]))
  mask=np.array([[True,False],[False,True]]);nav=SurfaceMap(np.zeros(mask.shape),mask,[0,0],1.)
  with self.assertRaises(NavigationError):RoadDistance(nav)([0,0],[1,1])
 def test_fields_are_bounded_and_never_accept_blocked_endpoint(self):
  from closed_loop_v8.road_navigation import RoadDistance
  mask=np.ones((9,9),bool);mask[2,2]=False;nav=SurfaceMap(np.zeros(mask.shape),mask,[0,0],.5)
  costs=RoadDistance(nav,cache_size=2)
  for p in [[1,1.5],[2,2],[3,3]]:self.assertGreater(costs([0,0],p),0)
  self.assertLessEqual(len(costs.fields),2)
  with self.assertRaises(NavigationError):costs([1,1],[0,0])
 def test_long_route_reuse_never_covers_close_docking_or_changed_goal(self):
  from closed_loop_v8.road_navigation import reusable_approach
  self.assertTrue(reusable_approach([0,0],[100,0],[100,.5],[[10,0],[100,0]]))
  self.assertFalse(reusable_approach([90,0],[100,0],[100,.5],[[100,0]]))
  self.assertFalse(reusable_approach([0,0],[100,0],[110,0],[[100,0]]))
  self.assertFalse(reusable_approach([0,0],[100,0],[100,.5],[]))
 def test_route_smoothing_retains_supported_turns_around_obstacles(self):
  from closed_loop_v8.road_navigation import smooth_route
  mask=np.ones((21,21),bool);mask[8:13,:16]=False;nav=SurfaceMap(np.zeros(mask.shape),mask,[0,0],1.)
  route=nav.plan([0,0],[20,0]);result=smooth_route(nav,route)
  self.assertLess(len(result),len(route));self.assertEqual(result[0],route[0]);self.assertEqual(result[-1],route[-1])
  for a,b in zip(result,result[1:]):
   for p in np.linspace(a,b,200):self.assertTrue(nav.is_safe(p[:2]))
