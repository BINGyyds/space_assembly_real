import csv
import importlib.util
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import interface_metrics as metric
import plot_benchmark_results as plot
import test_capture_protocol as capture
matrix = capture.matrix

class InterfaceMetrics(unittest.TestCase):
    def test_rotation_lever_arm_in_capture_rms(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);capture.CaptureMetric().fixture(root)
            p=root/'actual_trajectory.csv'
            with p.open() as f:rows=list(csv.DictReader(f))
            theta=math.radians(2)
            for row in rows:row.update(x='0',y='0',z='0',roll=str(theta))
            with p.open('w',newline='') as f:
                w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
            ep,er=matrix.final_pose_rms(root)
            self.assertAlmostEqual(ep,2*.06455*math.sin(theta/2)*1000)
            self.assertAlmostEqual(er,2)
            target={'position':(0,0,0),'quaternion':(0,0,0,1)}
            data=[{k:float(v) for k,v in row.items()} for row in rows[1100:1301]]
            deviations=plot.target_deviations(data,target,metric.load_interface(root))
            q=deviations[0]
            self.assertAlmostEqual(1000*math.sqrt(sum(q[k]**2 for k in ['ex','ey','ez'])),ep)
            self.assertAlmostEqual(math.degrees(math.sqrt(sum(q[k]**2 for k in ['erx','ery','erz']))),er)
    def test_missing_calibration_is_not_scored(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);capture.CaptureMetric().fixture(root)
            (root/'loaded_parameters.xml').unlink()
            self.assertEqual(matrix.final_pose_rms(root),(None,None))
    def test_quaternion_near_pi(self):
        R=[[1,0,0],[0,-1,0],[0,0,-1]]
        self.assertEqual(plot.quaternion_matrix(metric.quaternion(R)),tuple(tuple(v for v in row) for row in R))

if __name__=='__main__':unittest.main()
