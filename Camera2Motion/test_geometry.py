import math
import unittest
import numpy as np
from geometry import GeometryError, compute_correction, invert_transform, rigid_transform


def transform(x=0, y=0, z=0, yaw=0):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return [[c,-s,0,x],[s,c,0,y],[0,0,1,z],[0,0,0,1]]


class GeometryTests(unittest.TestCase):
    def inputs(self):
        return dict(camera_T_brick=transform(.1,0,.5), flange_T_camera=transform(.02,0,0),
                    flange_T_tcp=transform(0,0,.2), base_T_flange=transform(1,2,3,90),
                    brick_T_tcp_target=transform(0,0,.1), capture_time=100, pose_time=100.05,
                    stationary=True, camera_frame='o3r_user', calibration_frame='o3r_user')

    def test_chain_and_tcp_offset(self):
        result=compute_correction(**self.inputs())
        np.testing.assert_allclose(np.array(result['base_T_brick'])[:3,3],[1,2.12,3.5],atol=1e-8)
        np.testing.assert_allclose(np.array(result['base_T_tcp_target'])[:3,3],[1,2.12,3.6],atol=1e-8)
        np.testing.assert_allclose(result['tcp_translation_delta_base_m'],[0,.12,.4],atol=1e-8)
        np.testing.assert_allclose(np.array(result['base_T_flange_target'])[:3,3],[1,2.12,3.4],atol=1e-8)

    def test_rotation_delta_and_inverse(self):
        data=self.inputs(); data['brick_T_tcp_target']=transform(yaw=30)
        result=compute_correction(**data)
        np.testing.assert_allclose(result['tcp_rotation_delta_base_deg'],[0,0,30],atol=1e-6)
        m=np.array(transform(1,2,3,40));np.testing.assert_allclose(m@invert_transform(m),np.eye(4),atol=1e-8)

    def test_half_turn_is_finite(self):
        data=self.inputs();data['brick_T_tcp_target']=transform(yaw=180)
        result=compute_correction(**data)
        self.assertAlmostEqual(np.linalg.norm(result['tcp_rotation_delta_base_deg']),180,places=6)

    def test_invalid_and_stale_inputs_are_rejected(self):
        for updates in ({'stationary':False}, {'stationary':1}, {'pose_time':101},
                        {'camera_frame':'head','calibration_frame':'user'}, {'max_skew_s':-1},
                        {'flange_T_camera':np.zeros((4,4))}, {'capture_time':float('nan')}):
            with self.subTest(updates=updates):
                data=self.inputs();data.update(updates)
                with self.assertRaises(GeometryError): compute_correction(**data)

    def test_reflection_is_not_rigid(self):
        matrix=np.eye(4);matrix[0,0]=-1
        with self.assertRaises(GeometryError): rigid_transform(matrix,'matrix')

if __name__ == '__main__': unittest.main()
