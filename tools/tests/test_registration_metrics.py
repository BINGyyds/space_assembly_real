import unittest,math,tempfile
from pathlib import Path
import test_capture_protocol as capture
matrix=capture.matrix
class RegistrationMetrics(unittest.TestCase):
    def test_physical_translation_and_raw_vs_limited(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);capture.CaptureMetric().fixture(root)
            truth=matrix.interface_metrics.aligned_target(root)
            raw=[row[:] for row in truth];raw[2][3]+=.003
            limited=[row[:] for row in truth];limited[2][3]+=.001
            md={'registration_performed':True,
                'registration_raw_estimate_base_target_row_major':sum(raw,[]),
                'registration_limited_target_row_major':sum(limited,[])}
            out=matrix.registration_pose_metrics(root,md)
            # Saved interface axes flip target z, although world displacement is positive.
            self.assertAlmostEqual(out['registration_raw_z_mm'],-3.)
            self.assertAlmostEqual(out['registration_raw_position_mm'],3.)
            self.assertAlmostEqual(out['registration_limited_position_mm'],1.)
            self.assertAlmostEqual(out['registration_raw_rotation_deg'],0.)
            md['registration_performed']=False
            self.assertEqual(matrix.registration_pose_metrics(root,md),{})
            md['registration_source']='precomputed'
            self.assertAlmostEqual(matrix.registration_pose_metrics(root,md)['registration_raw_position_mm'],3.)
            md['registration_performed']=True;(root/'loaded_parameters.xml').unlink()
            self.assertEqual(matrix.registration_pose_metrics(root,md),{})
    def test_so3_angle_not_component_sum(self):
        from scipy.spatial.transform import Rotation
        import numpy as np
        T=np.eye(4);T[:3,:3]=Rotation.from_rotvec(np.deg2rad([1,2,3])).as_matrix()
        result=matrix.interface_metrics.pose_errors(T.tolist(),np.eye(4).tolist())
        self.assertAlmostEqual(result['rotation_deg'],math.sqrt(14.))
        self.assertEqual(result['position_mm'],0.)
if __name__=='__main__':unittest.main()
