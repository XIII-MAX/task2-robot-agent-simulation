import unittest
import numpy as np
from tools_v8.prepare_cooperation import select_arena,build_starts
from closed_loop_v8.cooperation_adapter import nadir_visible,precise_endpoint
from closed_loop_v8.scene_automation import SurfaceMap

class TestCooperationGeometry(unittest.TestCase):
    def data(self):
        mask=np.ones((80,80),bool);h=np.zeros(mask.shape)
        return {'safe':mask,'body_clear_safe':mask,'height':h,'reference':h,'origin':np.array([-8.,-8.]),'step':np.array(.2),'aerial_safe':mask,'surface_top':h}
    def test_automatic_arena_and_ten_spawns_stay_inside_supported_geometry(self):
        data=self.data();arena=select_arena(data,[0,0]);starts,yaws=build_starts(data,arena,{'U'+str(i):20+2*i for i in range(1,6)})
        self.assertEqual(len(starts),10);self.assertEqual(len(yaws),5)
        ground=[p for a,p in starts.items() if a.startswith('G')]
        self.assertGreater(min(np.linalg.norm(np.array(a[:2])-b[:2]) for i,a in enumerate(ground) for b in ground[i+1:]),2.)
        small=self.data();small['safe'][:]=False;small['safe'][35:45,35:45]=True
        with self.assertRaisesRegex(ValueError,'clear'):select_arena(small,[0,0])
    def test_exact_endpoint_does_not_round_away_continuous_tracking_goal(self):
        data=self.data();nav=SurfaceMap(data['height'],data['safe'],data['origin'],.2)
        self.assertEqual(precise_endpoint(nav,[.06,.07]),[.06,.07,0.])
        with self.assertRaises(ValueError):precise_endpoint(nav,[100,100])
    def test_nadir_frustum_rejects_targets_outside_actual_long_lens_view(self):
        self.assertTrue(nadir_visible([0,0,200],[0,0,0],600))
        self.assertFalse(nadir_visible([0,0,200],[0,4,0],600))
        self.assertFalse(nadir_visible([0,0,-1],[0,0,0],600))
