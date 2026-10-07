"""Fixed-input capture planning and recovery; no ROS or hardware is started."""
import copy
import csv
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
import run_capture_replay as replay


class CaptureReplayTests(unittest.TestCase):
    def state(self,directory):
        data,digest=replay.load_inputs()
        (directory/'inputs.json').write_bytes(replay.INPUTS.read_bytes())
        return dict(schema=replay.SCHEMA,input_digest=digest,configuration=data['configuration'],
            plan=replay.make_plan(),completed=0,attempts=[])

    def fake_run(self,batch,event):
        path=Path(batch['output_root'])/f'batch{len(self.calls):03d}'
        path.mkdir();run=path/'run';run.mkdir()
        batch['batch_directory']=str(path);batch['batch_created_callback'](str(path))
        self.calls.append(copy.deepcopy({k:v for k,v in batch.items() if k!='batch_created_callback'}))
        (path/'manifest.csv').write_text(f'status,run_directory\ncompleted,{run}\n')
        (path/'matrix_summary.csv').write_text('bias_id,accuracy_within_0p5mm_0p5deg\n'+batch['bias_ids'][0]+',0\n')
        return 0

    def test_packaged_inputs_and_balanced_130_trial_plan(self):
        data,_=replay.load_inputs()
        self.assertEqual(len(data['records']),39)
        self.assertEqual(data['offline_positions'],20000)
        plan=replay.make_plan();self.assertEqual(len(plan),130)
        self.assertEqual(plan,replay.make_plan())
        for n in range(0,130,2):
            a,b=plan[n:n+2]
            self.assertEqual(a['source_block'],b['source_block'])
            self.assertEqual({a['method'],b['method']},{'pcf_rac','cmr_rac'})
            self.assertEqual(a['source_round'],[1,2,3,1,2][a['round']-1])
            self.assertEqual(a['training_overlap'],a['source_block']=='r01_B07')
        self.assertEqual(sum(t['training_overlap'] for t in plan),4)
        for bias in replay.matrix.BIAS_IDS:
            starts=[p['method'] for p in plan if p['bias']==bias and p['slot']==0]
            self.assertTrue(all(a!=b for a,b in zip(starts,starts[1:])))
        for t in plan:
            b=replay.batch_options(Path('/tmp/example'),t)
            self.assertFalse(b['contact_field_k60'])
            self.assertEqual(len(b['research_arguments']),2)
            self.assertEqual(replay.matrix.continuation_command(b,t['bias']),'tools/run_capture_replay.sh')

    def test_stop_and_resume_never_repeats_complete_trials(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);state=self.state(d);event=threading.Event();self.calls=[]
            def stop(batch,event):
                if len(self.calls)==3:return 6
                return self.fake_run(batch,event)
            with patch.object(replay.shared,'active_configuration',return_value=state['configuration']), \
                    patch.object(replay.matrix,'validate_run_files',return_value=[]), \
                    patch.object(event,'wait',return_value=False):
                with patch.object(replay.matrix,'run_batch',side_effect=stop):
                    self.assertEqual(replay.execute_plan(d,state,event),6)
                self.assertEqual(state['completed'],3)
                restored=replay.load_state(d,state['input_digest'])
                with patch.object(replay.matrix,'run_batch',side_effect=self.fake_run):
                    self.assertEqual(replay.execute_plan(d,restored,event),0)
                self.assertEqual(len(self.calls),130)
                self.assertEqual(restored['completed'],130)
                self.assertEqual(len(restored['attempts']),131)
                with (d/'matrix_summary.csv').open() as f:rows=list(csv.DictReader(f))
                self.assertEqual(len(rows),130)
                self.assertTrue(all(r['accuracy_within_0p5mm_0p5deg']=='0' for r in rows))
                self.assertEqual(sum(r['training_source_overlap']=='True' for r in rows),4)

    def test_completed_record_recovered_after_progress_write_crash(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);s=self.state(d);self.calls=[];event=threading.Event()
            s['completed']=129;t=s['plan'][129]
            attempt=dict(index=129,**t,status='running',attempt=1);s['attempts'].append(attempt)
            b=replay.batch_options(d,t)
            b['batch_created_callback']=lambda p:attempt.update(batch_directory=p)
            self.fake_run(b,event);replay.save_state(d,s)
            with patch.object(replay,'validate_environment'),patch.object(replay.matrix,'validate_run_files',return_value=[]),patch.object(replay.matrix,'run_batch') as run:
                self.assertEqual(replay.execute_plan(d,s,event),0)
                run.assert_not_called()
                self.assertEqual(s['completed'],130)

    def test_configuration_warns_but_input_and_plan_changes_stop(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);s=self.state(d);replay.save_state(d,s)
            with patch.object(replay.shared,'active_configuration',return_value={}):
                self.assertEqual(replay.validate_environment(d,s),{})
            (d/'inputs.json').write_text('{}')
            with self.assertRaises(ValueError):replay.load_state(d,s['input_digest'])
            (d/'inputs.json').write_bytes(replay.INPUTS.read_bytes())
            s['plan'][0]['method']='rac_only';replay.save_state(d,s)
            with self.assertRaises(ValueError):replay.load_state(d,s['input_digest'])

    def test_only_backend_false_rejection_is_recoverable(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);run=d/'runs'/'example';run.mkdir(parents=True)
            (run/'metadata.yaml').write_text('experiment_variant: pcf_rac\nbias_id: B00\n')
            row=dict(bias_id='B00',status='incomplete',terminal_phase='hold',exit_code='0',
                     run_directory=str(run),detail='缺少文件：online_contact_points_metadata.yaml(wrong_registration_backend)')
            batch=replay.batch_options(d,dict(method='pcf_rac',bias='B00',round=1,source_block='r01_B00'))
            batch['batch_directory']=str(d)
            def write():
                with (d/'manifest.csv').open('w') as f:
                    writer=csv.DictWriter(f,fieldnames=list(row));writer.writeheader();writer.writerow(row)
            write();original=(d/'manifest.csv').read_text()
            with patch.object(replay.matrix,'validate_run_files',return_value=['bad_matrix']):
                self.assertFalse(replay.recover_backend_label_record(batch))
            self.assertEqual((d/'manifest.csv').read_text(),original)
            with patch.object(replay.matrix,'validate_run_files',return_value=[]),patch.object(replay.matrix,'write_summary'):
                for field,value in [('exit_code','1'),('terminal_phase','failed'),('status','timeout'),('detail','another_failure')]:
                    saved=row[field];row[field]=value;write()
                    self.assertFalse(replay.recover_backend_label_record(batch))
                    row[field]=saved
                write()
                self.assertTrue(replay.recover_backend_label_record(batch))
                self.assertFalse(replay.recover_backend_label_record(batch))
            self.assertEqual((d/'manifest.before_backend_label_recovery.csv').read_text(),original)
            with (d/'manifest.csv').open() as f:
                self.assertEqual(next(csv.DictReader(f))['status'],'completed')

    def test_finished_suite_exits_without_ros_or_motion(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);s=self.state(d);s['completed']=130;replay.save_state(d,s)
            with patch.object(replay,'DIRECTORY',d),patch.object(replay.matrix,'preflight') as check,patch.object(replay.matrix,'run_batch') as run:
                self.assertEqual(replay.main([]),0)
                check.assert_not_called();run.assert_not_called()
        self.assertEqual(replay.main(['rounds:=1']),2)

    def test_recording_accepts_header_only_exploration_and_checks_fixed_payload(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);data,_=replay.load_inputs();fixed=data['records']['r01_B07'];method=fixed['methods']['pcf_rac']
            for name in ['actual_trajectory.csv','aligned_attachment_pose.csv','contact_wrench.csv','desired_trajectory.csv','trajectory_segments.csv']:
                (d/name).write_text('t\n0\n21.2\n')
            for name in ['online_spiral_contact_data.csv','registration_used_observations.csv']:
                (d/name).write_text('index,xi_x,xi_y,xi_z,xi_rx,xi_ry,xi_rz\n')
            (d/'metadata.yaml').write_text('experiment_variant: pcf_rac\n')
            (d/'task_events.csv').write_text('t,task_phase,registration_completed\n1,contact_probe,1\n2,wrench_guide,1\n19,hold,1\n')
            (d/'capture_anchor_steps.csv').write_text('capture_time,reference_dissipation_j\n1,0\n')
            md=dict(registration_backend='local_normal',capture_controller='registration_anchor',
                registration_method='contact_field_k60',registration_solver_version=method['solver_version'],
                capture_anchor_bound=True,capture_anchor_model='registration_shaped_damping_v1',
                capture_shape_time_s=1,capture_anchor_steps_schema_version=5,capture_damping_row_major=[1.]*25,
                capture_protocol=replay.matrix.ACTIVE_CAPTURE_PROTOCOL,registration_source='precomputed',
                precomputed_capture_path=str(replay.INPUTS),precomputed_capture_block='r01_B07',
                registration_model_id=replay.MODEL,exploration_performed=False,registration_executed=False,
                runtime_manifold_loaded=False,precomputed_source_content_digest=fixed['source_content_digest'],
                precomputed_observation_count=fixed['observations'],model_training_source_overlap=True,
                registration_raw_estimate_base_target_row_major=method['target_row_major'],
                registration_limited_target_row_major=method['target_row_major'],
                capture_anchor_applied_target_row_major=method['target_row_major'],
                capture_anchor_information_target6_row_major=method['information_target6_row_major'])
            def write():
                (d/'online_contact_points_metadata.yaml').write_text(''.join(k+': '+json.dumps(v)+'\n' for k,v in md.items()))
            opts=dict(precomputed_capture_path=str(replay.INPUTS),precomputed_capture_block='r01_B07',
                contact_field_k60=False,capture_controller='registration_anchor',capture_protocol=replay.matrix.ACTIVE_CAPTURE_PROTOCOL)
            write();self.assertEqual(replay.matrix.validate_run_files(d,'pcf_rac',opts),[])
            md['registration_backend']='contact_field_k60';write()
            self.assertEqual(replay.matrix.validate_run_files(d,'pcf_rac',opts),[])
            md['registration_solver_version']='wrong_solver';write()
            self.assertIn('precomputed_capture_solver_mismatch',replay.matrix.validate_run_files(d,'pcf_rac',opts))
            md['registration_solver_version']=method['solver_version']
            md['registration_backend']='local_normal';write()
            online_opts=dict(opts,precomputed_capture_path='',contact_field_k60=True)
            self.assertIn('online_contact_points_metadata.yaml(wrong_registration_backend)',
                          replay.matrix.validate_run_files(d,'pcf_rac',online_opts))
            md['capture_anchor_information_target6_row_major']=list(method['information_target6_row_major'])
            md['capture_anchor_information_target6_row_major'][0]+=1000
            write();self.assertIn('precomputed_capture_target_or_information_mismatch',replay.matrix.validate_run_files(d,'pcf_rac',opts))
            md['capture_anchor_information_target6_row_major']=method['information_target6_row_major'];write()
            with (d/'task_events.csv').open('a') as f:f.write('0,explore,0\n')
            self.assertIn('precomputed_capture_must_not_explore_or_register',replay.matrix.validate_run_files(d,'pcf_rac',opts))
            cmr=fixed['methods']['cmr_rac']
            md.update(registration_backend='symmetric_cmr_nearest_group6_single60',
                registration_method='symmetric_cmr_nearest_group6_single60',
                registration_solver_version=cmr['solver_version'],
                registration_raw_estimate_base_target_row_major=cmr['target_row_major'],
                registration_limited_target_row_major=cmr['target_row_major'],
                capture_anchor_applied_target_row_major=cmr['target_row_major'],
                capture_anchor_information_target6_row_major=cmr['information_target6_row_major'])
            (d/'task_events.csv').write_text('t,task_phase,registration_completed\n1,contact_probe,1\n2,wrench_guide,1\n19,hold,1\n')
            write();self.assertEqual(replay.matrix.validate_run_files(d,'cmr_rac',opts),[])
            md['registration_method']='contact_field_k60';write()
            self.assertIn('precomputed_capture_solver_mismatch',replay.matrix.validate_run_files(d,'cmr_rac',opts))

    def test_launch_does_not_start_worker_for_fixed_input(self):
        root=ET.parse(ROOT/'src/space_assembly_bringup/launch/estimation.launch').getroot()
        value=next(a.attrib['value'] for a in root.findall('arg') if a.attrib['name']=='contact_field_k60')
        expression=value[len('$(eval '):-1]
        for role in ('pcf_rac','cmr_rac'):
            args={'experiment_variant':role,'precomputed_capture_path':'/tmp/fixed.json'}
            self.assertFalse(eval(expression,{'arg':args.__getitem__}))
            args['precomputed_capture_path']=''
            self.assertTrue(eval(expression,{'arg':args.__getitem__}))
        worker=next(n for n in root.findall('node') if n.attrib['type']=='contact_field_worker.py')
        self.assertEqual(worker.attrib['if'],'$(arg contact_field_k60)')

    def test_fixed_capture_run_id_matches_directory_lookup(self):
        root=ET.parse(ROOT/'src/space_assembly_bringup/launch/estimation.launch').getroot()
        value=next(a.attrib['value'] for a in root.findall('arg') if a.attrib['name']=='recording_run_id')
        for role in ('pcf_rac','cmr_rac'):
            args=dict(validated_experiment_variant=role,validated_bias_set='target_matrix',
                      resolved_bias_id='B00',shared_probe_mode='',precomputed_capture_path='/tmp/fixed.json')
            run_id=eval(value[len('$(eval '):-1],{'arg':args.__getitem__})
            options=replay.batch_options(Path('/tmp/example'),dict(method=role,bias='B00',round=1,source_block='r01_B00'))
            self.assertEqual(run_id,role+'_target_matrix_B00'+options['run_suffix'])
            with tempfile.TemporaryDirectory() as tmp:
                runs=Path(tmp);run=runs/('20261007_194450_'+run_id);run.mkdir()
                (run/'metadata.yaml').write_text(f'experiment_variant: {role}\nbias_set: target_matrix\nbias_id: B00\n')
                self.assertEqual(replay.matrix.find_run_directory(runs,role,'B00',None,0,options['run_suffix']),run)
            args['precomputed_capture_path']=''
            self.assertEqual(eval(value[len('$(eval '):-1],{'arg':args.__getitem__}),role+'_target_matrix_B00')
            args['shared_probe_mode']='reuse'
            self.assertEqual(eval(value[len('$(eval '):-1],{'arg':args.__getitem__}),role+'_target_matrix_B00_shared_reuse')


if __name__=='__main__':unittest.main()
