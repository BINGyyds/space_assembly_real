"""Shared matrix contract, cache, and resume tests; never starts ROS or robot motion."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

TREE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(TREE/'tools'))
import run_shared_matrix as suite


class SchedulerTests(unittest.TestCase):
    def test_plan_counts_pairing_and_balanced_slots(self):
        options=suite.parse_arguments(['rounds:=5']); plan=suite.make_plan(options)
        self.assertEqual(len(plan),360)
        self.assertEqual(sum(p['mode']=='collect' for p in plan),60)
        self.assertEqual(sum(p['mode']!='collect' for p in plan),300)
        self.assertNotIn('B00',{p['bias'] for p in plan})
        self.assertEqual(plan,suite.make_plan(options))
        for case in suite.matrix.BIAS_IDS[1:]:
            for method in suite.METHODS:
                positions=[t['slot'] for t in plan if t['bias']==case and t['method']==method and t['mode']=='reuse']
                self.assertEqual(len(positions),5)
                self.assertEqual(len(set(positions)),4)
        for i in range(0,len(plan),6):
            block=plan[i:i+6]
            self.assertEqual([t['mode'] for t in block],['direct','collect']+['reuse']*4)
            self.assertEqual(len({t['block_id'] for t in block}),1)
            self.assertEqual({t['method'] for t in block[2:]},set(suite.METHODS))

    def test_explicit_legacy_matrix_keeps_zero_bias_and_original_plan(self):
        options=suite.parse_arguments(['rounds:=5','start_bias:=B00'])
        plan=suite.make_plan(options)
        self.assertEqual(len(plan),390)
        self.assertEqual(sum(p['mode']!='collect' for p in plan),325)
        self.assertEqual({p['bias'] for p in plan},set(suite.matrix.BIAS_IDS))

    def test_dry_run_no_ros_no_files_and_bad_resume_args_rejected(self):
        with patch.object(suite.matrix,'preflight') as preflight,patch.object(suite,'save_state') as save:
            self.assertEqual(suite.main(['rounds:=1','start_bias:=B00','end_bias:=B00','dry_run:=true']),0)
            preflight.assert_not_called(); save.assert_not_called()
        for args in [['resume_round:=2'], ['resume_dir:=relative'], ['resume_dir:=/tmp/a','rounds:=5'], ['seed:=-1']]:
            with self.assertRaises(ValueError): suite.parse_arguments(args)

    def state(self):
        options=suite.parse_arguments(['rounds:=1','start_bias:=B07','end_bias:=B07'])
        return dict(schema=suite.SCHEMA, options=options, plan=suite.make_plan(options), completed=0,
            blocks={},attempts=[],active_configuration={})

    def fake_run(self, batch, event):
        directory=Path(batch['output_root'])/f"batch{len(self.calls):02d}"; directory.mkdir()
        batch['batch_directory']=str(directory); batch['batch_created_callback'](str(directory))
        self.calls.append(copy.copy(batch))
        cache=Path(batch['shared_probe_path'])
        if batch['shared_probe_mode']=='collect':
            cache.parent.mkdir(exist_ok=True); cache.write_text(json.dumps(dict(content_digest='frozen')))
        run=directory/'run';run.mkdir()
        (run/'online_contact_points_metadata.yaml').write_text('registration_diagnostics_json: '+json.dumps(json.dumps(dict(shared_probe_digest='frozen')))+'\n')
        (directory/'manifest.csv').write_text(f'status,run_directory\ncompleted,{run}\n')
        return 0

    def test_suite_summary_keeps_round_and_excludes_probe(self):
        import csv
        with tempfile.TemporaryDirectory() as td:
            directory=Path(td);batch=directory/'batch';batch.mkdir()
            (batch/'matrix_summary.csv').write_text('round,bias_id,accuracy_within_0p5mm_0p5deg\n1,B07,0\n')
            capture=dict(status='completed',mode='reuse',batch_directory=str(batch),round=3,
                block_id='r03_B07',method='pcf_rac',slot=2)
            state=dict(attempts=[dict(capture,mode='collect'),capture,dict(capture,status='stopped')])
            suite.summarize(directory,state)
            with (directory/'matrix_summary.csv').open() as stream:rows=list(csv.DictReader(stream))
            self.assertEqual(len(rows),1);self.assertEqual(rows[0]['round'],'3')
            self.assertEqual(rows[0]['method'],'pcf_rac')
            self.assertEqual(rows[0]['accuracy_within_0p5mm_0p5deg'],'0')

    def test_resume_preserves_probe_and_never_repeats_completed_capture(self):
        with tempfile.TemporaryDirectory() as td:
            directory=Path(td);state=self.state();event=threading.Event();self.calls=[]
            def run(batch,event):
                if len(self.calls)==3:
                    self.calls.append(batch);return 6
                return self.fake_run(batch,event)
            with patch.object(suite,'active_configuration',return_value={}),patch.object(suite.matrix,'validate_run_files',return_value=[]),patch.object(event,'wait',return_value=False):
                with patch.object(suite.matrix,'run_batch',side_effect=run):
                    self.assertEqual(suite.execute_plan(directory,state,event),6)
                self.assertEqual(state['completed'],3)
                cache=state['blocks']['r01_B07']['cache'];bytes_before=Path(cache).read_bytes()
                restored=suite.load_state(directory)
                with patch.object(suite.matrix,'run_batch',side_effect=self.fake_run):
                    self.assertEqual(suite.execute_plan(directory,restored,event),0)
                self.assertEqual(restored['completed'],6)
                self.assertEqual(sum(b['shared_probe_mode']=='collect' for b in self.calls),1)
                self.assertTrue(all(b['shared_probe_path']==cache for b in self.calls if b['shared_probe_mode']=='reuse'))
                self.assertEqual(bytes_before,Path(cache).read_bytes())

    def test_completed_manifest_survives_crash_before_progress_save(self):
        with tempfile.TemporaryDirectory() as td:
            directory=Path(td);state=self.state();self.calls=[];event=threading.Event()
            with patch.object(suite,'active_configuration',return_value={}),patch.object(suite.matrix,'validate_run_files',return_value=[]),patch.object(event,'wait',return_value=False):
                with patch.object(suite.matrix,'run_batch',side_effect=self.fake_run),patch.object(suite,'finish_attempt',side_effect=RuntimeError('simulated crash')):
                    with self.assertRaises(RuntimeError): suite.execute_plan(directory,state,event)
                restored=suite.load_state(directory)
                self.assertEqual(restored['attempts'][0]['status'],'running')
                with patch.object(suite.matrix,'run_batch',side_effect=self.fake_run):
                    self.assertEqual(suite.execute_plan(directory,restored,event),0)
                self.assertEqual(len(self.calls),6) # first completed capture was recovered, not repeated

    def test_mismatch_and_missing_probe_stop_before_robot_launch(self):
        with tempfile.TemporaryDirectory() as td:
            state=self.state()
            with patch.object(suite,'active_configuration',return_value={'changed':True}),patch.object(suite.matrix,'run_batch') as run:
                with self.assertRaises(RuntimeError):suite.execute_plan(Path(td),state,threading.Event())
                run.assert_not_called()
            state['completed']=2
            with patch.object(suite,'active_configuration',return_value={}),patch.object(suite.matrix,'run_batch') as run:
                with self.assertRaises(RuntimeError):suite.execute_plan(Path(td),state,threading.Event())
                run.assert_not_called()


class RecordingTests(unittest.TestCase):
    def test_collection_is_not_scored_as_capture_and_reuse_can_have_no_new_spiral(self):
        import csv
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            for name in ('actual_trajectory.csv','aligned_attachment_pose.csv','contact_wrench.csv',
                         'desired_trajectory.csv','registration_used_observations.csv','trajectory_segments.csv'):
                (root/name).write_text('t\n20\n')
            (root/'metadata.yaml').write_text('valid: true\n')
            (root/'online_spiral_contact_data.csv').write_text('index\n0\n')
            opts=dict(shared_probe_mode='collect',shared_probe_path='/tmp/probe.json',shared_block_id='r01_B00')
            def metadata(mode):
                diag=dict(shared_block_id='r01_B00',shared_probe_path='/tmp/probe.json',shared_observations=True,
                    registration_recomputed=mode=='collect')
                (root/'online_contact_points_metadata.yaml').write_text(
                    'shared_probe_mode: '+mode+'\nshared_probe_path: /tmp/probe.json\nshared_block_id: r01_B00\n'+
                    'capture_protocol: '+suite.matrix.ACTIVE_CAPTURE_PROTOCOL+'\n'+
                    'registration_diagnostics_json: '+json.dumps(json.dumps(diag))+'\n')
            def events(rows):
                with (root/'task_events.csv').open('w',newline='') as stream:
                    writer=csv.writer(stream);writer.writerow(['t','task_phase','registration_completed'])
                    writer.writerows(rows)
            metadata('collect');events([(0,'explore',0),(5,'prepared',0)])
            self.assertEqual(suite.matrix.validate_run_files(root,'pcf_compliance',opts),[])
            events([(0,'explore',0),(5,'hold',1)])
            self.assertIn('collection_only_must_finish_prepared_without_capture',suite.matrix.validate_run_files(root,'pcf_compliance',opts))
            opts['shared_probe_mode']='reuse';metadata('reuse')
            (root/'online_spiral_contact_data.csv').write_text('index\n')
            events([(0,'contact_probe',1),(.4,'direct_insert',1),(18,'hold',1)])
            self.assertEqual(suite.matrix.validate_run_files(root,'pcf_compliance',opts),[])
            events([(-1,'explore',0),(0,'contact_probe',1),(.4,'direct_insert',1),(18,'hold',1)])
            self.assertIn('shared_capture_must_not_explore',suite.matrix.validate_run_files(root,'pcf_compliance',opts))

if __name__=='__main__':unittest.main()
