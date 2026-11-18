import unittest
import numpy as np

class TestFactoryRoads(unittest.TestCase):
 def test_corridors_do_not_fill_bounding_box_or_connect_missing_road(self):
  from closed_loop_v8.factory_roads import corridor_grid
  lines=[{'points':[[0,0],[12,0]],'width':4.},{'points':[[0,12],[12,12]],'width':4.}]
  origin,step,mask,distance=corridor_grid(lines,1.)
  def at(x,y):return tuple(np.rint((np.array([x,y])-origin)/step).astype(int))
  self.assertTrue(mask[at(6,0)]);self.assertTrue(mask[at(6,12)]);self.assertFalse(mask[at(6,6)])
  self.assertGreater(distance[at(6,6)],2)
 def test_height_estimator_follows_slope_and_rejects_missing_evidence(self):
  from closed_loop_v8.factory_roads import road_profile
  x,y=np.meshgrid(np.linspace(0,20,101),np.linspace(-2,2,21));p=np.c_[x.ravel(),y.ravel(),(.02*x+.01*y).ravel()]
  # A roof and scattered points must not pull the road upwards.
  p=np.r_[p,p+[0,0,8]]
  points=np.array([[0,0],[10,0],[20,0]],float)
  heights,audit=road_profile(points,p)
  self.assertLess(np.max(abs(heights-[0,.2,.4])),.1);self.assertTrue(all(a['observations']>20 for a in audit))
  with self.assertRaises(ValueError):road_profile(points+100,p)
 def test_visual_proxy_inference_requires_two_bounded_height_anchors(self):
  from closed_loop_v8.factory_roads import road_profile
  x,y=np.meshgrid(np.r_[np.linspace(0,3,31),np.linspace(17,20,31)],np.linspace(-2,2,21));p=np.c_[x.ravel(),y.ravel(),(.02*x).ravel()]
  query=np.array([[0,0],[10,0],[20,0]],float)
  heights,audit=road_profile(query,p,radius=4.,max_inferred_gap=21.)
  self.assertAlmostEqual(heights[1],.2,places=3);self.assertEqual(audit[1]['status'],'VISUALLY_SUPPORTED_PROXY_INTERPOLATION')
  with self.assertRaises(ValueError):road_profile(query,p,radius=4.,max_inferred_gap=12.)
  with self.assertRaises(ValueError):road_profile(np.array([[-20,0],[0,0],[20,0]]),p,radius=4.,max_inferred_gap=21.)
 def test_nonplanar_proxy_estimate_is_explicit_and_still_requires_observations(self):
  from closed_loop_v8.factory_roads import road_profile
  x,y=np.meshgrid(np.linspace(-3,3,20),np.linspace(-3,3,20));p=np.c_[x.ravel(),y.ravel(),(2*x).ravel()]
  with self.assertRaises(ValueError):road_profile([[0,0]],p)
  height,audit=road_profile([[0,0]],p,allow_nonplanar_proxy=True)
  self.assertTrue(np.isfinite(height[0]));self.assertEqual(audit[0]['status'],'LOW_CONFIDENCE_LOCAL_HEIGHT_STATISTIC')
  with self.assertRaises(ValueError):road_profile([[100,100]],p,allow_nonplanar_proxy=True)
 def test_cleared_road_band_requires_explicit_inferred_proxy_contract(self):
  from closed_loop_v8.factory_roads import replacement_margin
  self.assertEqual(replacement_margin({}),.08)
  with self.assertRaises(ValueError):replacement_margin({'ground_replacement_margin_m':1.})
  self.assertEqual(replacement_margin({'ground_replacement_margin_m':1.,'terrain_representation':'inferred_visual_road_proxy'}),1.)
  with self.assertRaises(ValueError):replacement_margin({'ground_replacement_margin_m':10.,'terrain_representation':'inferred_visual_road_proxy'})
 def test_proxy_grade_projection_smooths_junctions_without_joining_islands(self):
  from closed_loop_v8.factory_roads import bounded_road_heights
  h=np.zeros((31,21));h[15:]=4.;mask=np.ones(h.shape,bool);mask[:,10]=False
  smoothed=bounded_road_heights(h,mask,1.,maximum_grade=.1)
  self.assertTrue(np.isfinite(smoothed[mask]).all());self.assertTrue(np.all(smoothed[~mask]==h[~mask]))
  for axis in (0,1):
   p=np.diff(smoothed,axis=axis);sl=[slice(None),slice(None)];sr=[slice(None),slice(None)];sl[axis]=slice(None,-1);sr[axis]=slice(1,None);valid=mask[tuple(sl)]&mask[tuple(sr)]
   self.assertLessEqual(abs(p[valid]).max(),.100001)
 def test_layout_spreads_ground_and_rejects_disconnected_or_near_target(self):
  from closed_loop_v8.factory_roads import distributed_layout
  from closed_loop_v8.scene_automation import SurfaceMap
  mask=np.ones((121,61),bool);nav=SurfaceMap(np.zeros(mask.shape),mask,[0,0],1.)
  layout=distributed_layout(nav,count=5,minimum_target_distance=20.,minimum_span=[90.,45.],arena_clearance=4.)
  starts=np.array(layout['starts']);target=np.array(layout['target'])
  self.assertTrue(np.all(np.ptp(starts,axis=0)>=[90,45]));self.assertTrue(np.all(np.linalg.norm(starts-target,axis=1)>=20))
  for p in starts:self.assertTrue(nav.plan(p,target))
  islands=np.zeros((121,61),bool);islands[:8,:8]=True;islands[-8:,-8:]=True
  nav=SurfaceMap(np.zeros(islands.shape),islands,[0,0],1.)
  with self.assertRaises(ValueError):distributed_layout(nav,count=5,minimum_target_distance=20.,minimum_span=[90.,45.],arena_clearance=2.)
