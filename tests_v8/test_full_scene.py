import unittest
import json
from pathlib import Path
import tempfile
import numpy as np


class TestFullScene(unittest.TestCase):
    def test_gaussian_support_preserves_anisotropy_after_rotation(self):
        from closed_loop_v8.full_scene import gaussian_world_sigma
        r=np.array([[0,-1,0],[1,0,0],[0,0,1]])
        actual=gaussian_world_sigma(np.log([[1,.1,.01]]),[[1,0,0,0]],r,2)
        np.testing.assert_allclose(actual,[[.2,2,.02]],atol=1e-7)

    def test_frame_is_proper_and_recovers_flat_scene_without_old_scene_rotation(self):
        from closed_loop_v8.full_scene import infer_frame
        rng=np.random.default_rng(11);flat=np.c_[rng.uniform(-4,4,5000),rng.uniform(-3,3,5000),rng.normal(0,.02,5000)]
        # Source CityGaussian Y-down convention, with a different scene tilt.
        raw=np.c_[flat[:,0],-flat[:,2],flat[:,1]]
        r,t=infer_frame(raw)
        np.testing.assert_allclose(r@r.T,np.eye(3),atol=1e-7);self.assertAlmostEqual(np.linalg.det(r),1)
        aligned=raw@r.T+t;self.assertLess(np.std(aligned[:,2]),.03)
        self.assertGreater(np.dot(r[2],[0,-1,0]),.9)

    def test_index_keeps_separate_dense_regions_instead_of_only_largest_component(self):
        from closed_loop_v8.full_scene import make_tile_index
        rng=np.random.default_rng(5);a=rng.normal([0,0,0],[.4,.4,.02],(5000,3));b=rng.normal([8,0,0],[.4,.4,.02],(2000,3))
        tiles=make_tile_index(np.r_[a,b],width=1.,minimum_samples=30)
        self.assertTrue(any(t['center'][0]<2 for t in tiles));self.assertTrue(any(t['center'][0]>6 for t in tiles))
        self.assertEqual(len({t['tile_id'] for t in tiles}),len(tiles))

    def test_ten_robot_spawn_selection_checks_clearance_and_returns_five_of_each_kind(self):
        from closed_loop_v8.full_scene import choose_fleet
        height=np.zeros((150,150));safe=np.ones((150,150),bool)
        fleet=choose_fleet(height,safe,[0,0],.2,count=10)
        self.assertEqual(len(fleet),10);self.assertEqual(sum(a.startswith('G') for a in fleet),5)
        ground=[p for a,p in fleet.items() if a.startswith('G')]
        self.assertGreater(min(np.linalg.norm(np.array(a[:2])-b[:2]) for i,a in enumerate(ground) for b in ground[i+1:]),1.5)

    def test_spawn_ignores_tiny_distant_safe_fragments(self):
        from closed_loop_v8.full_scene import choose_fleet
        h=np.zeros((250,250));safe=np.zeros_like(h,dtype=bool)
        safe[10:80,10:80]=True;safe[240:243,240:243]=True
        fleet=choose_fleet(h,safe,[0,0],.2,10)
        self.assertTrue(all(p[0]<16 and p[1]<16 for p in fleet.values()))

    def test_spawn_quality_mask_excludes_large_sparse_peripheral_region(self):
        from closed_loop_v8.full_scene import choose_fleet
        h=np.zeros((250,250));safe=np.zeros_like(h,dtype=bool);quality=np.zeros_like(safe)
        safe[10:80,10:80]=True;safe[150:240,150:240]=True;quality[10:80,10:80]=True
        fleet=choose_fleet(h,safe,[0,0],.2,10,spawn_mask=quality)
        self.assertTrue(all(p[0]<16 and p[1]<16 for p in fleet.values()))

    def test_patrol_routes_stay_separated_in_a_shared_open_area(self):
        from closed_loop_v8.full_scene import fleet_sectors
        fleet={f'G{i+1}':[x,y,.29] for i,(x,y) in enumerate([(3,3),(3,12),(12,3),(12,12),(20,8)])}
        sectors,paths,lengths=fleet_sectors(fleet,np.zeros((120,90)),np.ones((120,90),bool),np.zeros((120,90)),[0,0],.2)
        for a,points in paths.items():
            for b,others in paths.items():
                if a>=b:continue
                self.assertGreater(min(np.linalg.norm(np.array(p[:2])-q[:2]) for p in points for q in others),1.4)
        self.assertTrue(all(length>1 for length in lengths.values()))

    def test_reused_full_capture_rejects_a_tile_from_another_source(self):
        from tools_v8.prepare_full_scene import verify_capture
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);tile=root/'capture'/'tile';tile.mkdir(parents=True)
            index={'source_ply_sha256':'source-a','orientation':[1,0,0,0],'translation_source':[0,0,0],'tiles':[{'tile_id':'tile'}]}
            (root/'index.json').write_text(json.dumps(index))
            record={'source_ply_sha256':'source-b','normalized_scene':{'scene_orientation':[1,0,0,0],'scene_translation':[0,0,0]}}
            (tile/'capture.json').write_text(json.dumps(record))
            (root/'capture'/'full_analysis.json').write_text(json.dumps({'records':[{'tile_id':'tile','status':'analyzed'}]}))
            with self.assertRaisesRegex(ValueError,'source mismatch'):verify_capture(root/'index.json',root/'capture')
            record['source_ply_sha256']='source-a';(tile/'capture.json').write_text(json.dumps(record))
            self.assertEqual(len(verify_capture(root/'index.json',root/'capture')[0]['tiles']),1)
            (root/'capture'/'full_analysis.json').write_text(json.dumps({'records':[{'tile_id':'tile','status':'failed'}]}))
            with self.assertRaisesRegex(ValueError,'lack valid analyses'):verify_capture(root/'index.json',root/'capture')

    def test_body_exclusion_uses_remaining_visible_gaussians_above_floor(self):
        from tools_v8.gaussian_clearance import body_exclusion
        names=['x','y','z','opacity','scale_0','scale_1','scale_2','rot_0','rot_1','rot_2','rot_3']
        d=np.zeros(3,dtype=[(n,'<f4') for n in names]);d['z']=[.5,0,4];d['x']=[0,.8,-.8];d['opacity']=10;d['rot_0']=1
        for n in names[4:7]:d[n]=np.log(.01)
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'test.ply'
            with p.open('wb') as f:
                f.write(('ply\nformat binary_little_endian 1.0\nelement vertex 3\n'+''.join('property float '+n+'\n' for n in names)+'end_header\n').encode());f.write(d.tobytes())
            blocked,top,report=body_exclusion(p,{'scene_orientation':[1,0,0,0],'scene_scale':1.,'scene_translation':[0,0,0]},np.zeros((30,30)),np.ones((30,30),bool),np.array([-1.5,-1.5]),.1)
            self.assertTrue(blocked[15,15]);self.assertFalse(blocked[23,15]);self.assertFalse(blocked[7,15]);self.assertEqual(report['candidate_gaussians'],1)


if __name__=='__main__':unittest.main()
