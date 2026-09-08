from pathlib import Path
import csv
import importlib.util
import tempfile
import unittest

spec = importlib.util.spec_from_file_location('matrix', Path(__file__).resolve().parents[1] / 'run_target_matrix.py')
matrix = importlib.util.module_from_spec(spec)
spec.loader.exec_module(matrix)

class CaptureMetric(unittest.TestCase):
    def fixture(self, root, end=20):
        def write(name, fields, rows):
            with (root/name).open('w', newline='') as f:
                writer=csv.writer(f); writer.writerow(fields); writer.writerows(rows)
        import xmlrpc.client
        config={'evaluation_origin':'male_interface','robot':{'docking_interface':{'position_attachment_male':[0.,0.,.06455],'rotation_attachment_male':[1.,0.,0.,0.,-1.,0.,0.,0.,-1.]}}}
        (root/'loaded_parameters.xml').write_text(xmlrpc.client.dumps((config,),methodresponse=True))
        (root/'online_contact_points_metadata.yaml').write_text('capture_protocol: fixed_10s_execute_2s_hold_v1\n')
        write('aligned_attachment_pose.csv', ['x','y','z','qx','qy','qz','qw'], [[0,0,0,0,0,0,1]])
        write('task_events.csv', ['t','task_phase'], [[1,'direct_insert'],[11,'hold']])
        write('actual_trajectory.csv', ['t','x','y','z','roll','pitch','yaw'],
              [[i/100, .0002 if 11<=i/100<=13 else .1,0,0,0,0,0] for i in range(int(end*100)+1)])

    def test_uses_fixed_window_not_recording_tail(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder); self.fixture(root)
            ep,er=matrix.final_pose_rms(root)
            self.assertAlmostEqual(ep,.2); self.assertAlmostEqual(er,0)

    def test_incomplete_window_is_not_scored(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder); self.fixture(root,12.5)
            self.assertEqual(matrix.final_pose_rms(root),(None,None))

    def test_old_protocol_is_not_silently_reinterpreted(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder); self.fixture(root)
            (root/'online_contact_points_metadata.yaml').write_text('observation_duration: 20\n')
            self.assertEqual(matrix.final_pose_rms(root),(None,None))

    def test_both_hold_seconds_contribute(self):
        import math
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder); self.fixture(root)
            p=root/'actual_trajectory.csv'
            with p.open() as f: rows=list(csv.DictReader(f))
            for row in rows:
                if 11 <= float(row['t']) < 12: row['x']='0.0004'
            with p.open('w',newline='') as f:
                w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
            ep,_=matrix.final_pose_rms(root)
            self.assertAlmostEqual(ep,math.sqrt((100*.4**2+101*.2**2)/201))

    def test_four_variants_only(self):
        self.assertEqual(matrix.VALID_VARIANTS, {'benchmark','nr_cmr','wgra_only','nr_cmr_wgc'})
        with self.assertRaises(ValueError):
            matrix.parse_arguments(['experiment_variant:=symmetric_cmr'])

if __name__ == '__main__':
    unittest.main()
