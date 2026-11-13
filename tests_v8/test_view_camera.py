import math
import unittest
from closed_loop_v8.view_camera import OrbitCamera


class TestViewCamera(unittest.TestCase):
    def test_camera_changes_geometry_without_changing_robot_state(self):
        c=OrbitCamera([0,-20,20],[0,0,0])
        original=c.pose()
        close=c.update({'zoom':.5})
        self.assertAlmostEqual(math.dist(close['eye'],close['target']),math.dist(original['eye'],original['target'])*.5)
        rotated=c.update({'orbit':[.5,-.2]})
        self.assertNotEqual(rotated['eye'],close['eye'])
        panned=c.update({'pan':[.1,.2]})
        self.assertNotEqual(panned['target'],rotated['target'])
        self.assertEqual(c.update({'reset':True}),original)

    def test_invalid_requests_are_atomic_and_limits_are_bounded(self):
        c=OrbitCamera([0,-20,20],[0,0,0]);original=c.pose()
        for body in [{'zoom':float('nan')},{'pan':[0,float('inf')]},{'orbit':[1]},{'focus':[1,2]},{'zoom':0},{'bad':3}]:
            with self.assertRaises(ValueError):c.update(body)
            self.assertEqual(c.pose(),original)
        for _ in range(30):c.update({'zoom':.5})
        self.assertAlmostEqual(math.dist(c.pose()['eye'],c.pose()['target']),.5)


if __name__=='__main__':unittest.main()
