"""Shared matrix contract, cache, and resume tests; never starts ROS or robot motion."""
import copy
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch, Mock
import numpy as np

TREE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(TREE/'tools'))
sys.path.insert(0, str(TREE/'src/space_assembly_estimation/lib/contact_field_runtime'))
import run_shared_matrix as suite
from shared_probe import SharedProbe, ROLES
import bridge
spec = importlib.util.spec_from_file_location('shared_test_worker', TREE/'src/space_assembly_estimation/scripts/contact_field_worker.py')
worker = importlib.util.module_from_spec(spec); spec.loader.exec_module(worker)


class SharedWorkerTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(); self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name)/'probe.json'
        self.prior = np.eye(4)
        self.obs = np.tile(np.eye(4), (100,1,1)); self.obs[:,0,3] = np.arange(100)*.0001
        self.pcf = np.eye(4); self.pcf[0,3] = .002
        self.cmr = np.eye(4); self.cmr[0,3] = .005
        def process(req):
            return dict(status='ok', request_id=req['request_id'], model_id=bridge.MODEL_ID, method='single60',
                estimate_base_target=self.pcf, solver_seconds=.1, request_processing_seconds=.1,
                diagnostics=dict(solver_version=bridge.SOLVER_VERSION, registration_dof=6, initial_guesses=1,
                    observations=len(req['observations_base_male']), iterations=2, numeric_result_valid=True,
                    input_gate_passed=True, correction_limits_applied=False, final_loss=.01, final_rank=6,
                    condition_is_finite=True, final_condition=2.))
        self.solver = SimpleNamespace(process=Mock(side_effect=process), manifold=None, fields={'single60':None})
        self.cmr_solver = Mock(return_value=(self.cmr, [dict(iteration=0)]))
        def information(obs, target, *a, **kw):
            return dict(estimate_B_F=target, information_target6=np.eye(6)*(1+target[0,3]*1000),
                support=dict(observations=len(obs), all_observations_retained=True, runtime_query_K=60),
                diagnostic_scaled_rank6=6, diagnostic_scaled_singular_values=np.ones(6),
                coordinate='right', residual_unit='height', matrix_units='physical', frozen=True)
        self.info = Mock(side_effect=information)

    def context(self, mode, **kwargs):
        args = dict(path=self.path, mode=mode, block_id='r01_B07', bias_id='B07', base_frame='base', configuration={'gain':4}, model={'model':'test'})
        args.update(kwargs); return SharedProbe(**args)

    def worker(self, mode, variant):
        return worker.Worker(bridge, self.solver, SimpleNamespace, 'base', SimpleNamespace, self.info,
            cmr_solver=self.cmr_solver, shared_probe=self.context(mode), shared_variant=variant)

    def request(self, variant, operation=None):
        return SimpleNamespace(**bridge.CONTRACT, run_id=variant, request_id=variant+'/run1', base_frame_id='base',
            operation=operation or ('cache_prior' if variant=='rac_only' else 'register_cmr' if variant=='cmr_rac' else 'register_pose'),
            observation_count=100, observations_row_major=self.obs.reshape(-1).tolist(), prior_row_major=self.prior.reshape(-1).tolist())

    def prepare(self):
        w = self.worker('collect', 'pcf_compliance'); req = self.request('pcf_compliance')
        response = w.handle(req); self.assertTrue(response.success, response.error)
        return response

    def test_solve_once_reuse_all_four_exact_targets_and_information(self):
        self.prepare(); saved = self.path.read_bytes()
        estimates = {}
        for variant, role in ROLES.items():
            w = self.worker('reuse', variant); req = self.request(variant); reply = w.handle(req)
            self.assertTrue(reply.success, reply.error); estimates[variant] = reply.estimate_row_major
            expected = {'pcf':self.pcf, 'cmr':self.cmr, 'prior':self.prior}[role]
            np.testing.assert_array_equal(reply.estimate_row_major, expected.reshape(-1))
            self.assertFalse(json.loads(reply.diagnostics_json)['registration_recomputed'])
            if variant != 'pcf_compliance':
                anchor = SimpleNamespace(**bridge.CONTRACT, request_id=req.request_id+'/anchor',
                    registration_request_id=req.request_id, observation_token=reply.observation_token,
                    run_id=req.run_id, base_frame_id='base', applied_target_row_major=reply.estimate_row_major)
                ar = w.handle_anchor(anchor); self.assertTrue(ar.success, ar.error)
                np.testing.assert_array_equal(ar.information_target6_row_major,
                    (np.eye(6)*(1+expected[0,3]*1000)).reshape(-1))
                self.assertEqual(ar.information_source,'applied_target')
                self.assertFalse(w.handle_anchor(anchor).success)
        self.assertEqual(estimates['pcf_compliance'], estimates['pcf_rac'])
        self.assertEqual(self.solver.process.call_count, 1)
        self.assertEqual(self.cmr_solver.call_count, 1)
        self.assertEqual(self.info.call_count, 3)
        self.assertEqual(saved, self.path.read_bytes())

    def test_identity_model_frame_configuration_and_content_must_match(self):
        self.prepare()
        for override in [dict(block_id='r02_B07'),dict(bias_id='B08'),dict(base_frame='other'),
                         dict(configuration={'gain':5}),dict(model={'model':'other'})]:
            with self.assertRaises(ValueError): self.context('reuse', **override)
        with self.assertRaises(ValueError): self.context('collect')
        record = json.loads(self.path.read_text()); record['content']['observations_row_major'][0][3]=99
        self.path.write_text(json.dumps(record))
        with self.assertRaises(ValueError): self.context('reuse')

    def test_changed_inputs_roles_and_target_do_not_execute(self):
        self.prepare()
        for field in ('prior_row_major','observations_row_major'):
            w = self.worker('reuse','pcf_rac'); req = self.request('pcf_rac')
            getattr(req,field)[3] += .001
            self.assertFalse(w.handle(req).success)
        w = self.worker('reuse','rac_only')
        self.assertFalse(w.handle(self.request('rac_only','register_pose')).success)
        w = self.worker('reuse','pcf_rac'); req=self.request('pcf_rac'); reply=w.handle(req)
        ar=SimpleNamespace(**bridge.CONTRACT, request_id=req.request_id+'/anchor', registration_request_id=req.request_id,
            observation_token=reply.observation_token, run_id=req.run_id, base_frame_id='base',
            applied_target_row_major=self.prior.reshape(-1).tolist())
        self.assertFalse(w.handle_anchor(ar).success)
        self.assertEqual(self.solver.process.call_count, 1)
        self.assertEqual(self.info.call_count, 3)

    def test_invalid_information_does_not_publish_bundle(self):
        self.info.side_effect = lambda *a,**kw: dict(estimate_B_F=np.eye(4), information_target6=np.eye(6))
        reply=self.worker('collect','pcf_compliance').handle(self.request('pcf_compliance'))
        self.assertFalse(reply.success); self.assertFalse(self.path.exists())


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
