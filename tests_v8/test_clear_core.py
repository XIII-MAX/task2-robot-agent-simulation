import unittest
import numpy as np

class TestClearCore(unittest.TestCase):
 def test_density_selection_keeps_concave_tiles_instead_of_filling_the_box(self):
  from closed_loop_v8.clear_core import quality_tiles,inside_core
  index={'tiles':[{'tile_id':str(i),'origin':p,'width':1.,'point_count':n,'grid':p} for i,(p,n) in enumerate([([0,0],1000),([1,0],950),([0,1],900),([1,1],10)])]}
  tiles,threshold=quality_tiles(index,10.,quantile=.25)
  self.assertEqual(len(tiles),3);self.assertTrue(inside_core([5,15],tiles));self.assertFalse(inside_core([15,15],tiles));self.assertGreater(threshold,10)
 def test_sectors_and_spread_starts_stay_in_clear_core_and_air_clearance(self):
  from closed_loop_v8.clear_core import core_sectors,core_spawns
  tiles=[{'bounds':[-100,200,-100,100]}]
  class Nav:
   def aerial_is_safe(self,p):return p[0]<150
  sectors=core_sectors(tiles,Nav(),20.,200.)
  self.assertGreater(len(sectors),80);self.assertTrue(all(s['position'][0]<150 for s in sectors))
  starts=core_spawns(sectors,5,[150,0],80.)
  self.assertEqual(len(starts),5);self.assertGreater(np.ptp(starts[:,0]),150);self.assertTrue(all(np.linalg.norm(p[:2]-[150,0])>=80 for p in starts))
 def test_malformed_or_empty_quality_data_is_rejected(self):
  from closed_loop_v8.clear_core import quality_tiles
  with self.assertRaises(ValueError):quality_tiles({'tiles':[]},1.)
  with self.assertRaises(ValueError):quality_tiles({'tiles':[{'width':1,'origin':[0,0],'point_count':500}]},-1.)
 def test_director_starts_global_then_visits_different_real_scout_districts(self):
  import copy
  from closed_loop_v8.clear_core import scout_view
  spec={'search_eye':[0,-400,600],'search_target':[0,0,0],'overview_seconds':8.,'scout_cycle_seconds':16.,'scout_eye_offset':[65,-85,95]}
  states={'U1':{'kind':'aerial','position':[-200,0,200]},'U2':{'kind':'aerial','position':[200,0,202]}};before=copy.deepcopy(states)
  self.assertIsNone(scout_view(spec,states,0)[2]);self.assertEqual(scout_view(spec,states,9)[2],'U1');self.assertEqual(scout_view(spec,states,25)[2],'U2')
  self.assertGreater(np.linalg.norm(np.array(scout_view(spec,states,9)[1])-scout_view(spec,states,25)[1]),300);self.assertEqual(states,before)
 def test_edge_scout_camera_looks_inward_across_the_clear_core(self):
  from closed_loop_v8.clear_core import scout_view
  spec={'search_eye':[0,-400,600],'search_target':[0,0,0],'overview_seconds':8.,'scout_cycle_seconds':16.,'scout_eye_offset':[65,-85,95],'core_center':[0,0]}
  eye,target,actor=scout_view(spec,{'U1':{'kind':'aerial','position':[-400,0,200]}},9)
  self.assertLess(eye[0],target[0]);self.assertGreater(eye[2],target[2])
 def test_factory_director_alternates_air_and_ground_at_actual_ground_elevation(self):
  from closed_loop_v8.clear_core import scout_view
  spec={'search_eye':[0,-400,600],'search_target':[0,0,0],'overview_seconds':8.,'scout_cycle_seconds':16.,'scout_actors':['G1','U1','G2'],'ground_scout_eye_offset':[7.,-9.,9.]}
  states={'G1':{'kind':'ground','position':[-300.,0.,5.]},'U1':{'kind':'aerial','position':[-200.,10.,200.]},'G2':{'kind':'ground','position':[200.,50.,-2.]}}
  eye,target,actor=scout_view(spec,states,9);self.assertEqual(actor,'G1');np.testing.assert_allclose(target,states['G1']['position']);self.assertLess(np.linalg.norm(np.array(eye)-target),20.)
  self.assertEqual(scout_view(spec,states,25)[2],'U1');self.assertEqual(scout_view(spec,states,41)[2],'G2')
 def test_paired_director_frames_each_district_from_above(self):
  from closed_loop_v8.clear_core import paired_patrol_view
  spec={'search_eye':[0,-400,600],'search_target':[0,0,0],'overview_seconds':5.,'scout_cycle_seconds':4.}
  pairs=[{'id':f'P{i}','air':f'U{i}','ground':f'G{i}'} for i in range(1,6)]
  poses={pair[kind]:{'position':[index*130,18 if kind=='air' else 0,199 if kind=='air' else 4]}
         for index,pair in enumerate(pairs) for kind in ('air','ground')}
  self.assertEqual(paired_patrol_view(spec,pairs,poses,4),([0,-400,600],[0,0,0],None))
  for index,pair in enumerate(pairs):
   eye,target,active=paired_patrol_view(spec,pairs,poses,5+4*index)
   self.assertEqual(active,pair)
   self.assertGreater(eye[2]-target[2],75)
   self.assertEqual(target[0],130*index)
   self.assertGreater(target[1],0)
   self.assertLess(target[1],18)
