import copy
import unittest
import numpy as np
from closed_loop_v8.physical_contract import static_points,validate_contract,metric_status
from closed_loop_v8.metric_calibration import fit_metric_calibration


class TestPhysicalContract(unittest.TestCase):
    def test_source_mesh_transforms_once_baked_mesh_never_twice(self):
        cfg={'scene_orientation':[1,0,0,0],'scene_scale':3.,'scene_translation':[1,2,3],
             'coordinate_frames':{'terrain':'source','obstacles':'world'}}
        p=np.array([[1,2,3]],float)
        np.testing.assert_array_equal(static_points(p,cfg,'terrain'),[[4,8,12]])
        np.testing.assert_array_equal(static_points(p,cfg,'obstacles'),p)
        with self.assertRaises(ValueError):validate_contract(dict(cfg,coordinate_frames={'navigation':'source'}))

    def test_metadata_or_provider_coords_cannot_verify_metric_scale(self):
        self.assertEqual(metric_status({'scene_scale':1.,'scale_evidence':{'metric_calibrated':True}}),'UNVERIFIED_METRIC_SCALE')
        with self.assertRaises(ValueError):validate_contract({'scene_orientation':[2,0,0,0]})

    def fixture(self):
        source=np.array([[0,0,0],[1,0,0],[0,1,0],[0,0,1]],float)
        rotation=np.array([[0,-1,0],[1,0,0],[0,0,1]])
        return {'source_ply_sha256':'synthetic-test-only','reference_provenance':'synthetic test, not scene evidence',
            'source_points':source.tolist(),'world_points_m':(2*source@rotation.T+[3,4,5]).tolist(),
            'independent_lengths':[{'id':str(i),'source_endpoints':[[10+i,2,3],[11+i,2,3]],'length_m':2.,'provenance':'synthetic held-out test'} for i in (0,2)]}

    def test_known_sim3_recovers_and_checks_held_out_dimensions(self):
        result=fit_metric_calibration(self.fixture(),'synthetic-test-only')
        self.assertTrue(result['metric_calibrated']);self.assertAlmostEqual(result['sim3']['scale'],2.)
        self.assertLess(result['fit_rms_m'],1e-10)
        data=self.fixture();data['independent_lengths'][1]['length_m']=3
        self.assertFalse(fit_metric_calibration(data,'synthetic-test-only')['metric_calibrated'])

    def test_wrong_source_collinear_and_recycled_checks_rejected(self):
        data=self.fixture()
        with self.assertRaises(ValueError):fit_metric_calibration(data,'another-scene')
        bad=copy.deepcopy(data);bad['source_points']=[[0,0,0],[1,0,0],[2,0,0]];bad['world_points_m']=bad['source_points']
        with self.assertRaises(ValueError):fit_metric_calibration(bad,'synthetic-test-only')
        bad=copy.deepcopy(data);bad['independent_lengths'][0]['source_endpoints']=data['source_points'][:2]
        with self.assertRaises(ValueError):fit_metric_calibration(bad,'synthetic-test-only')
        bad=copy.deepcopy(data);bad['independent_lengths'][1]['source_endpoints']=bad['independent_lengths'][0]['source_endpoints']
        with self.assertRaises(ValueError):fit_metric_calibration(bad,'synthetic-test-only')
