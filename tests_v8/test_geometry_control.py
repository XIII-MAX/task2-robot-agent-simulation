import importlib.util
import unittest
import numpy as np


class TestGeometryControl(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('closed_loop_v8.geometry'),'geometry helpers absent')
        from closed_loop_v8 import geometry, controllers
        self.g,self.c=geometry,controllers

    def test_source_transform_is_shared_rotation(self):
        np.testing.assert_allclose(self.g.source_to_world([[1,2,3],[-4,-5,-6]]),[[1,3,-2],[-4,-6,5]])
        np.testing.assert_allclose(self.g.SOURCE_TO_WORLD.T @ self.g.SOURCE_TO_WORLD,np.eye(3))

    def test_camera_local_negative_z_points_to_target_including_vertical(self):
        for eye,target in [([2,-3,4],[0,0,0]),([0,0,10],[0,0,0]),([-4,-5,2],[-1,-2,1])]:
            q=self.g.camera_quaternion(eye,target)
            forward=self.g.quaternion_matrix(q) @ [0,0,-1]
            expected=np.array(target,dtype=float)-eye;expected/=np.linalg.norm(expected)
            np.testing.assert_allclose(forward,expected,atol=1e-7)
        with self.assertRaises(ValueError):self.g.camera_quaternion([0,0,0],[0,0,0])

    def test_ground_turns_before_driving_and_stops_at_target(self):
        ctrl=self.c.DifferentialController(wheel_radius=.1,wheel_base=.4,max_speed=.8)
        left,right=ctrl.command([0,0],np.pi/2,[4,0])
        self.assertGreater(left,0);self.assertLess(right,0)
        left,right=ctrl.command([0,0],0,[4,0])
        self.assertAlmostEqual(left,8);self.assertAlmostEqual(right,8)
        self.assertEqual(ctrl.command([4,0],0,[4,0]),(0.,0.))

    def test_hover_compensates_gravity_and_lateral_error_creates_torque(self):
        ctrl=self.c.FlightController(mass=.03)
        force,torque=ctrl.command([0,0,2],[1,0,0,0],[0,0,0],[0,0,0],[0,0,2])
        np.testing.assert_allclose(force,[0,0,.2943],atol=1e-5)
        np.testing.assert_allclose(torque,[0,0,0],atol=1e-8)
        _,torque=ctrl.command([0,0,2],[1,0,0,0],[0,0,0],[0,0,0],[1,0,2])
        self.assertGreater(torque[1],0)
        with self.assertRaises(ValueError):self.c.FlightController(mass=0)


if __name__=='__main__':unittest.main()
