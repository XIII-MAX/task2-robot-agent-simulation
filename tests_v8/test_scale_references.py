import unittest


class TestScaleReferences(unittest.TestCase):
    def test_scaled_collision_mesh_uses_triangle_height_instead_of_nearest_grid_vertex(self):
        import numpy as np
        from closed_loop_v8.scene_automation import SurfaceMap
        h=np.array([[0.,1.],[2.,4.]])
        m=SurfaceMap(h,np.ones((2,2),bool),[0,0],1)
        m.interpolate_ground=True
        self.assertAlmostEqual(m.z([.25,.25]),.75)
        self.assertAlmostEqual(m.z([.75,.75]),2.75)
    def test_overlapping_detection_windows_cannot_count_one_car_twice(self):
        from closed_loop_v8.scale_references import merge_proposals
        proposals=[{'center_source':[0,0,0],'length_source':.05,'width_source':.02,'confidence':.3},
                   {'center_source':[.002,0,0],'length_source':.052,'width_source':.02,'confidence':.7},
                   {'center_source':[.1,0,0],'length_source':.05,'width_source':.02,'confidence':.5}]
        result=merge_proposals(proposals)
        self.assertEqual(len(result),2);self.assertEqual(result[0]['confidence'],.7)

    def test_transferred_depth_prior_cannot_pass_a_scene_scale_gate(self):
        from closed_loop_v8.scale_references import require_scene_scale
        evidence={'status':'estimated','scale':23.44,'reference_calibration':{'reference_source_sha256':'another-scene'},'independent_objects':3}
        with self.assertRaisesRegex(ValueError,'same-scene'):require_scene_scale(evidence,'scene002')
        evidence.update(source_ply_sha256='scene002',method='same_scene_vehicle_stereo',independent_objects=3)
        with self.assertRaises(ValueError):require_scene_scale(evidence,'scene002')
        evidence.pop('reference_calibration')
        with self.assertRaises(ValueError):require_scene_scale(evidence,'scene002')
        evidence['identity_review']={'status':'agent_visually_reviewed'}
        self.assertEqual(require_scene_scale(evidence,'scene002'),23.44)
        with self.assertRaises(ValueError):require_scene_scale(evidence,'scene003')

    def test_repeated_views_do_not_outvote_independent_vehicle_dimensions(self):
        from closed_loop_v8.scale_references import reference_scale_consensus
        measurements=[]
        for center,scale,count in [([0,0,0],100,10),([.1,0,0],90,2),([.2,0,0],95,1)]:
            for view in range(count):measurements.append({'center_source':center,'length_source':4.5/scale,'width_source':2/scale,'confidence':.6,'view_pair':view})
        result=reference_scale_consensus(measurements,'source')
        self.assertEqual(result['independent_objects'],3);self.assertAlmostEqual(result['scale'],95)
        self.assertEqual(result['evidence_coverage']['multi_view_vehicles'],2)


if __name__=='__main__':unittest.main()
