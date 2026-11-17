import unittest
import numpy as np
from tools_v8.prepare_wide_search import spread_points,search_sectors
class TestWideGeometry(unittest.TestCase):
 def test_spawns_have_real_separation(self):
  points=np.array([[x,y] for x in range(20) for y in range(5)],float)
  chosen=spread_points(points,5,minimum=2.)
  self.assertEqual(chosen.shape,(5,2));self.assertGreater(np.ptp(chosen[:,0]),15)
  for i,p in enumerate(chosen):
   for q in chosen[i+1:]:self.assertGreaterEqual(np.linalg.norm(p-q),2.)
 def test_sectors_cover_the_component_extent_not_only_old_arena(self):
  points=np.array([[x,y] for x in range(50) for y in range(20)],float)
  sectors=search_sectors(points,[0,0,20],8,ground_count=12)
  g=[s['position'] for s in sectors if s['kind']=='ground'];u=[s['position'] for s in sectors if s['kind']=='aerial']
  self.assertEqual(len(g),12);self.assertGreater(np.ptp(np.array(g)[:,0]),40);self.assertGreater(len(u),10)
