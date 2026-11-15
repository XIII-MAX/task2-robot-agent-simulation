import tempfile,unittest
from pathlib import Path
import numpy as np
from scipy import ndimage
from closed_loop_v8.coverage import quality_anchors,connected_territories,coverage_route,CoverageProgress


class TestCoverage(unittest.TestCase):
    def test_nadir_lidar_checks_local_floor_under_high_aerial_robot(self):
        from closed_loop_v8.sensors import lidar_scan
        state={'id':'U1','position':[0,0,200],'orientation':[1,0,0,0],'kind':'aerial'}
        def query(origin,direction,distance):
            if direction[2]>-.999:return {'hit':False}
            return {'hit':True,'distance':origin[2]/-direction[2],'collision':'/World/Collision/Terrain'}
        result=lidar_scan(state,query,0,beams=36,max_range=300,nadir=True)
        self.assertEqual(result['valid_hits'],1)
        self.assertLess(result['sensor_origin_world_m'][2],state['position'][2])
        self.assertEqual(result['ring_beam_counts'],[36,36,36,1])
        self.assertEqual(len(result['azimuths_rad']),len(result['ranges_m']))
        self.assertAlmostEqual(result['elevations_rad'][-1],-np.pi/2)

    def test_configured_aerial_lidar_range_reaches_modelled_ground(self):
        from closed_loop_v8.sensors import lidar_scan
        state={'id':'U1','position':[0,0,200],'orientation':[1,0,0,0],'kind':'aerial'}
        def query(origin,direction,distance):
            t=-origin[2]/direction[2] if direction[2]<0 else float('inf')
            return {'hit':True,'distance':t,'collision':'/World/Collision/Terrain'} if t<=distance else {'hit':False}
        result=lidar_scan(state,query,0,beams=36,max_range=300)
        self.assertGreater(result['valid_hits'],0);self.assertEqual(result['range_max_m'],300)
        with self.assertRaises(ValueError):lidar_scan(state,query,0,max_range=1001)

    def test_global_air_sectors_balance_work_despite_clustered_launches(self):
        from closed_loop_v8.coverage import balanced_air_regions
        mask=np.ones((110,90),bool)
        starts={f'U{i}':[10+i*3,10] for i in range(1,6)}
        regions=balanced_air_regions(mask,starts,[0,0],1.)
        sizes=[int(m.sum()) for m in regions.values()]
        self.assertLess(max(sizes)/min(sizes),1.1)
        self.assertTrue(np.logical_or.reduce(list(regions.values())).all())
        self.assertTrue(all(ndimage.label(m)[1]==1 for m in regions.values()))

    def test_aerial_survey_camera_is_nadir_and_ground_mount_stays_physical(self):
        from closed_loop_v8.sensors import sensor_camera_pose
        state={'position':[1.,2.,100.],'orientation':[1.,0.,0.,0.],'kind':'aerial'}
        eye,target=sensor_camera_pose(state,'onboard',nadir=True)
        np.testing.assert_allclose((target-eye)[:2],[0.,0.]);self.assertLess(target[2],eye[2])
        state['kind']='ground';eye,target=sensor_camera_pose(state,'onboard',nadir=True)
        self.assertAlmostEqual(eye[2],100.43);self.assertAlmostEqual(target[0]-eye[0],1.)

    def test_quality_anchors_use_all_headings_and_keep_physical_separation(self):
        rows=[]
        for i, scores in enumerate(([10,0,0,0],[4,4,4,4],[3,3,3,3])):
            for heading,score in enumerate(scores):rows.append({'candidate':i,'cell':[i*10+2,2],'heading_rad':heading,'score':score})
        mask=np.ones((40,10),bool)
        chosen=quality_anchors(rows,mask,[0,0],1.,2)
        self.assertEqual([x['candidate'] for x in chosen],[1,2])
        self.assertTrue(all(mask[tuple(x['cell'])] for x in chosen))

    def test_connected_partition_assigns_every_reachable_cell_and_no_remote_island(self):
        mask=np.ones((20,30),bool);mask[8:12,5:25]=False;mask[0,:]=False;mask[0,0]=True;mask[1,0]=False
        masks,assigned=connected_territories(mask,{'U1':[2,2],'U2':[17,27]},[0,0],1.)
        self.assertEqual(int(assigned.sum()),int(mask.sum())-1)
        self.assertFalse((masks['U1']&masks['U2']).any())
        for m in masks.values():self.assertEqual(ndimage.label(m)[1],1)

    def test_coverage_route_covers_region_including_hole_boundaries(self):
        mask=np.ones((31,35),bool);mask[8:20,10:24]=False
        radius=np.full(mask.shape,3.);radius[:,25:]=1.6
        route,report=coverage_route(mask,[2,2],[0,0],1.,radius)
        cells=np.argwhere(mask);points=np.asarray(route)
        distance=np.linalg.norm(cells[:,None,:]-points[None,:,:],axis=2).min(axis=1)
        self.assertTrue(np.all(distance<=radius[tuple(cells.T)]+1e-6))
        self.assertEqual(report['planned_fraction'],1.)
        self.assertTrue(all(mask[tuple(np.rint(p).astype(int))] for p in route))

    def test_progress_comes_from_measured_positions_not_planned_waypoints(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'nav.npz';mask=np.ones((20,20),bool)
            np.savez(path,coverage_ground_mask=mask,coverage_aerial_mask=mask,coverage_aerial_radius=np.ones(mask.shape),origin=[0,0],step=1.)
            tracker=CoverageProgress({'coverage_grid':str(path),'coverage_ground_radius':1.})
            self.assertEqual(tracker.snapshot()['ground']['covered_cells'],0)
            tracker.update({'G1':{'position':[2,2,0],'kind':'ground'}})
            first=tracker.snapshot()['ground']['covered_cells'];self.assertGreater(first,0);self.assertLess(first,400)
            tracker.update({'G1':{'position':[2,2,0],'kind':'ground'}})
            self.assertEqual(tracker.snapshot()['ground']['covered_cells'],first)
            self.assertEqual(tracker.snapshot()['aerial']['covered_cells'],0)
