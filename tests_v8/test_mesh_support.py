import unittest
import numpy as np


class TestMeshSupport(unittest.TestCase):
    def test_barycentric_height_uses_triangles_and_keeps_holes_unknown(self):
        from closed_loop_v8.mesh_support import rasterize_ground
        vertices=np.array([[0,0,0],[2,0,.2],[0,2,.4]])
        h=rasterize_ground(vertices,[[0,1,2]],[0,0],.5,(5,5))
        self.assertAlmostEqual(h[1,1],.15,places=5)
        self.assertTrue(np.isnan(h[4,4]))
        self.assertTrue(np.isnan(h[3,3]))

    def test_texture_uv_is_consistent_with_image_top_row(self):
        from closed_loop_v8.mesh_support import planar_uv
        uv=planar_uv(np.array([[2,3,0],[6,9,0],[4,6,0]]),[2,6,3,9])
        np.testing.assert_allclose(uv,[[0,0],[1,1],[.5,.5]])
