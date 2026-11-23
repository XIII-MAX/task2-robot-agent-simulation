from concurrent.futures import Future
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from closed_loop_v8.lane_vision import LaneVision, parse_observation, pixel_ray


class LaneVisionTest(unittest.TestCase):
    def test_box_requires_valid_image_coordinates(self):
        self.assertEqual(parse_observation({'status':'blocked','bbox':[10,20,30,40],'reason':'占道'})['status'],'blocked')
        for box in ([1500,0,1000,10], [50,40,30,10], [-1,1,10,30], [0,0,True,100]):
            with self.assertRaises(ValueError):
                parse_observation({'status':'blocked','bbox':box,'reason':'占道'})

    def test_projected_ray_points_at_optical_axis_and_preserves_image_y(self):
        intrinsics = np.array([[10.,0.,50.],[0.,10.,40.],[0.,0.,1.]])
        np.testing.assert_allclose(pixel_ray((50.,40.),intrinsics,np.eye(3)),[0.,0.,-1.])
        self.assertLess(pixel_ray((50.,45.),intrinsics,np.eye(3))[1],0.)

    def test_dispatch_requires_two_observations_of_the_same_rigid_body(self):
        lane = LaneVision.__new__(LaneVision)
        lane.scout = 'G4'
        lane.phase = 'inspecting'
        lane.log = Mock()
        lane.maintenance = Mock()
        lane.confirmation = None
        lane.current_sample = {'image':'frames/G4_900000.jpg','sha256':'native'}
        lane._associate = Mock(side_effect=[
            dict(collider='/World/Object1',position=[0,0,0],range_hits=4),
            dict(collider='/World/Object2',position=[0,0,0],range_hits=3),
            dict(collider='/World/Object2',position=[0,0,0],range_hits=7),
        ])
        actor = SimpleNamespace(start_receipt={'owner':'G4','mode':'live'})
        for tick in (10,20,30):
            lane.future = Future()
            lane.future.set_result(({'status':'blocked','bbox':[10,20,30,40],'reason':'占道'},
                                    {'owner':'G4','mode':'live','response_id':str(tick)}))
            lane._receive(tick/30,tick,actor,{})
            if tick != 30:
                lane.maintenance.deploy.assert_not_called()
        self.assertEqual(lane.maintenance.deploy.call_args.args[0]['collider'],'/World/Object2')
        self.assertEqual(lane.phase,'responding')

    def test_range_vetoes_a_false_clear_reply(self):
        lane = LaneVision.__new__(LaneVision)
        lane.scout, lane.phase, lane.clear_frames = 'G4', 'inspecting', 1
        lane.log, lane.maintenance = Mock(), Mock()
        lane.current_sample = {'image':'frames/G4_900000.jpg','sha256':'native'}
        lane._lane_roi = Mock(return_value=[0,0,20,20])
        lane._associate = Mock(return_value={'collider':'/World/Item'})
        lane.future = Future()
        lane.future.set_result(({'status':'clear','bbox':None,'reason':'空旷'},{'owner':'G4'}))
        lane._receive(1.,30,None,{})
        self.assertEqual(lane.clear_frames,0)
        self.assertEqual(lane.phase,'inspecting')
        lane.maintenance.deploy.assert_not_called()
