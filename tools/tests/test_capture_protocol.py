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

    def test_contact_relative_protocol_uses_delayed_hold(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder); self.fixture(root,25)
            (root/'online_contact_points_metadata.yaml').write_text(
                'capture_protocol: contact_relative_10s_execute_2s_hold_v2\n')
            (root/'task_events.csv').write_text('t,task_phase\n1,direct_insert\n18.63,hold\n')
            p=root/'actual_trajectory.csv'
            with p.open() as f: rows=list(csv.DictReader(f))
            for row in rows:
                row['x']='0.0003' if 18.63<=float(row['t'])<=20.64 else '0.1'
            with p.open('w',newline='') as f:
                w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
            ep,er=matrix.final_pose_rms(root)
            self.assertAlmostEqual(ep,.3); self.assertAlmostEqual(er,0.)

    def test_entry_clock_protocol_scores_exact_two_seconds(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder); self.fixture(root)
            (root/'online_contact_points_metadata.yaml').write_text(
                'capture_protocol: capture_entry_10s_execute_2s_hold_v3\n')
            ep,er=matrix.final_pose_rms(root)
            self.assertAlmostEqual(ep,.2);self.assertAlmostEqual(er,0.)
            # Late contact must not authorize an extra capture period.
            (root/'task_events.csv').write_text('t,task_phase\n1,direct_insert\n12,hold\n')
            self.assertEqual(matrix.final_pose_rms(root),(None,None))

    def test_preapproach_clock_scores_same_hold_for_early_or_timed_activation(self):
        for adjustment_start in (2., 4., 6.):
            with self.subTest(adjustment_start=adjustment_start), tempfile.TemporaryDirectory() as folder:
                root=Path(folder); self.fixture(root,20)
                (root/'online_contact_points_metadata.yaml').write_text(
                    'capture_protocol: preapproach_fixed_13s_execute_2s_hold_v5\n')
                (root/'task_events.csv').write_text(
                    f't,task_phase\n1,contact_probe\n{adjustment_start},wrench_guide\n14.01,hold\n')
                p=root/'actual_trajectory.csv'
                with p.open() as f: rows=list(csv.DictReader(f))
                for row in rows: row['x']='0.0004' if 14.01<=float(row['t'])<=16.01 else '.1'
                with p.open('w',newline='') as f:
                    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
                self.assertAlmostEqual(matrix.final_pose_rms(root)[0],.4)
                # Wrongly restarting a fresh 13 s at contact is rejected.
                (root/'task_events.csv').write_text(
                    f't,task_phase\n1,contact_probe\n{adjustment_start},wrench_guide\n17,hold\n')
                self.assertEqual(matrix.final_pose_rms(root),(None,None))

    def test_twenty_second_capture_scores_only_the_new_hold(self):
        for phase in ('direct_insert', 'wrench_guide'):
            for adjustment_start in (2., 4., 6.):
                with self.subTest(phase=phase, start=adjustment_start), tempfile.TemporaryDirectory() as folder:
                    root=Path(folder); self.fixture(root,25)
                    (root/'online_contact_points_metadata.yaml').write_text(
                        'capture_protocol: preapproach_fixed_18s_execute_2s_hold_v6\n')
                    events=root/'task_events.csv'
                    events.write_text(f't,task_phase\n1,contact_probe\n{adjustment_start},{phase}\n19.01,hold\n')
                    path=root/'actual_trajectory.csv'
                    with path.open() as f: rows=list(csv.DictReader(f))
                    for row in rows:
                        row['x']='.0004' if 19.01<=float(row['t'])<=21.01 else '.1'
                    def write_rows(values):
                        with path.open('w',newline='') as f:
                            writer=csv.DictWriter(f,fieldnames=list(rows[0]))
                            writer.writeheader();writer.writerows(values)
                    write_rows(rows)
                    self.assertAlmostEqual(matrix.final_pose_rms(root)[0],.4)
                    write_rows([r for r in rows if float(r['t'])<=20.5])
                    self.assertEqual(matrix.final_pose_rms(root),(None,None))
                    write_rows(rows)
                    # Reject both the old 15 s schedule and a clock restarted at contact.
                    for wrong_hold in (14.01, adjustment_start+18.):
                        events.write_text(f't,task_phase\n1,contact_probe\n{adjustment_start},{phase}\n{wrong_hold},hold\n')
                        self.assertEqual(matrix.final_pose_rms(root),(None,None))

    def test_old_protocol_is_not_silently_reinterpreted(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder); self.fixture(root)
            (root/'online_contact_points_metadata.yaml').write_text('observation_duration: 20\n')
            self.assertEqual(matrix.final_pose_rms(root),(None,None))

    def test_final_contact_clock_excludes_descent_but_not_capture_contact_loss(self):
        for phase in ('direct_insert', 'wrench_guide'):
            with self.subTest(phase=phase),tempfile.TemporaryDirectory() as folder:
                root=Path(folder); self.fixture(root,30)
                (root/'online_contact_points_metadata.yaml').write_text(
                    'capture_protocol: final_contact_10s_execute_2s_hold_v4\n')
                # Approach starts at 1 s, but capture starts only at contact, 11 s.
                (root/'task_events.csv').write_text(
                    f't,task_phase\n0,pre_capture_align\n1,contact_probe\n11,{phase}\n21,hold\n')
                p=root/'actual_trajectory.csv'
                with p.open() as f: rows=list(csv.DictReader(f))
                for row in rows:
                    row['x']='0.0003' if 21<=float(row['t'])<=23 else '0.1'
                with p.open('w',newline='') as f:
                    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
                self.assertAlmostEqual(matrix.final_pose_rms(root)[0],.3)
                # A 50 ms timer delay still scores two actual hold seconds.
                (root/'task_events.csv').write_text(
                    f't,task_phase\n1,contact_probe\n11,{phase}\n21.05,hold\n')
                for row in rows:
                    row['x']='0.0003' if 21.05<=float(row['t'])<=23.05 else '0.1'
                with p.open('w',newline='') as f:
                    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
                self.assertAlmostEqual(matrix.final_pose_rms(root)[0],.3)
                # A resumed/extended capture must not be accepted as 10 + 2 s.
                (root/'task_events.csv').write_text(
                    f't,task_phase\n1,contact_probe\n11,{phase}\n22,hold\n')
                self.assertEqual(matrix.final_pose_rms(root),(None,None))
                (root/'task_events.csv').write_text('t,task_phase\n1,contact_probe\n21,failed\n')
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
            self.assertAlmostEqual(ep,math.sqrt((.99*.4**2+.01*(.4**2+.2**2)/2+1.*.2**2)/2))

    def test_four_variants_only(self):
        self.assertEqual(matrix.VALID_VARIANTS, {'compliance','pcf_compliance','rac_only','cmr_rac','pcf_rac'})
        with self.assertRaises(ValueError):
            matrix.parse_arguments(['experiment_variant:=symmetric_cmr'])

    def test_irregular_sampling_is_time_weighted(self):
        import math
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder); self.fixture(root)
            # Tenfold sample density in the second second must not give it
            # tenfold influence. Linear error: analytic RMS is sqrt(13/3) mm.
            times=[10.99]+[11+i*.02 for i in range(51)]+[12+i*.002 for i in range(1,501)]+[13.01]
            with (root/'actual_trajectory.csv').open('w',newline='') as f:
                w=csv.writer(f);w.writerow(['t','x','y','z','roll','pitch','yaw'])
                w.writerows([[t,(t-10)*.001,0,0,0,0,0] for t in times])
            ep,er=matrix.final_pose_rms(root)
            self.assertAlmostEqual(ep,math.sqrt(13/3),delta=2e-5)
            self.assertEqual(er,0.)

    def test_missing_start_or_large_gap_is_not_scored(self):
        for mode in ('missing_start','gap'):
            with self.subTest(mode=mode),tempfile.TemporaryDirectory() as folder:
                root=Path(folder);self.fixture(root)
                p=root/'actual_trajectory.csv'
                with p.open() as f:rows=list(csv.DictReader(f))
                rows=[r for r in rows if (float(r['t'])>11.01 if mode=='missing_start' else not 11.4<float(r['t'])<11.6)]
                with p.open('w',newline='') as f:
                    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
                self.assertEqual(matrix.final_pose_rms(root),(None,None))

if __name__ == '__main__':
    unittest.main()
