"""Entry validation uses a fake launcher; no ROS nodes or robot commands."""
import importlib.util,os,json,subprocess,tempfile,unittest
from unittest.mock import patch
from pathlib import Path
TREE=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('matrix_entry',TREE/'tools/run_target_matrix.py');matrix=importlib.util.module_from_spec(spec);spec.loader.exec_module(matrix)
class EntryTests(unittest.TestCase):
    def test_retired_options_rejected_before_launch(self):
        for arg in ['paired_target_source:=cmr', 'pair_cache:=/tmp/unused.json',
                    'pair_cache_mode:=create', 'pair_id:=unused',
                    'precomputed_capture_path:=/tmp/retired.json',
                    'precomputed_capture_block:=r01_B07',
                    'contact_field_python:=/opt/contact_field_env/bin/python',
                    'contact_field_backend:=python']:
            with self.subTest(arg=arg):
                result = subprocess.run(['bash', str(TREE/'tools/run_experiment.sh'),
                    'experiment_variant:=pcf_rac', 'bias_set:=target_matrix',
                    'bias_id:=B07', arg], text=True, capture_output=True)
                self.assertEqual(result.returncode, 2)
                self.assertIn('不支持或由正式变体自动确定的参数', result.stderr)

    def test_loaded_protocol_rejects_old_camera_or_gains(self):
        import copy,yaml
        expected=yaml.safe_load((TREE/'src/space_assembly_bringup/config/experiment.yaml').read_text())
        matrix.validate_active_protocol(copy.deepcopy(expected),expected)
        old=copy.deepcopy(expected)
        old['benchmark']['bias_sets']['camera_conjugated']['bias']['rpy_camera_deg']=[.5,-.5,2.]
        with self.assertRaisesRegex(RuntimeError,'终端3'):
            matrix.validate_active_protocol(old,expected)
        old=copy.deepcopy(expected)
        old['online_contact_manifold']['wrench_guided']['moment_velocity_gain']=[5.,5.,5.]
        with self.assertRaises(RuntimeError):matrix.validate_active_protocol(old,expected)
        old=copy.deepcopy(expected)
        old['online_contact_manifold']['common']['capture_protocol']='capture_entry_10s_execute_2s_hold_v3'
        with self.assertRaises(RuntimeError):matrix.validate_active_protocol(old,expected)
        old=copy.deepcopy(expected)
        old['online_contact_manifold']['common']['capture_protocol']='preapproach_fixed_13s_execute_2s_hold_v5'
        old['online_contact_manifold']['common']['capture_execution_duration']=13.
        with self.assertRaises(RuntimeError):matrix.validate_active_protocol(old,expected)
        with self.assertRaises(RuntimeError):matrix.validate_active_protocol(None,expected)

    def test_packaged_model_by_default_and_explicit_model_root(self):
        args=['experiment_variant:=rac_only','bias_set:=target_matrix','bias_id:=B00']
        result=self.invoke(*args)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertNotIn('contact_field_model_root:=',result.stdout)
        override=self.invoke(*args,'contact_field_model_root:=/custom/model')
        self.assertEqual(override.returncode,0,override.stderr)
        self.assertIn('contact_field_model_root:=/custom/model',override.stdout)
        opts=matrix.parse_arguments(['experiment_variant:=rac_only','dry_run:=true'])
        self.assertEqual(opts['research_arguments'],[])
        opts=matrix.parse_arguments(['experiment_variant:=rac_only','dry_run:=true','contact_field_model_root:=/custom/model'])
        self.assertEqual(opts['research_arguments'],['contact_field_model_root:=/custom/model'])
    def invoke(self,*args):
        with tempfile.TemporaryDirectory() as td:
            fake=Path(td)/'roslaunch';fake.write_text('#!/bin/sh\nprintf "%s\n" "$@"\n');fake.chmod(0o755)
            return subprocess.run(['bash',str(TREE/'tools/run_experiment.sh'),*args],env=dict(os.environ,PATH=td+os.pathsep+os.environ['PATH']),capture_output=True,text=True)
    def test_roles_bind_algorithms_without_installation_configuration(self):
        for role in ['compliance','pcf_compliance','rac_only','pcf_rac']:
            args=['experiment_variant:='+role,'bias_set:=target_matrix','bias_id:=B00']
            self.assertEqual(self.invoke(*args).returncode,0)
            for extra in ['capture_controller:=wgra','contact_field_k60:=false','registration_knn_neighbors:=20']:
                self.assertNotEqual(self.invoke(*args,extra).returncode,0)
    def test_all_matrix_expands_four_independent_protocols(self):
        batches=matrix.expand_batches(['experiment_variant:=all','dry_run:=true'])
        self.assertEqual([o['variant'] for o in batches],list(matrix.VARIANT_ORDER))
        self.assertEqual(sum(len(o['bias_ids']) for o in batches),48)
        for o in batches:
            single=matrix.parse_arguments(['experiment_variant:='+o['variant'],'dry_run:=true'])
            single["round"]=1
            self.assertEqual({k:v for k,v in o.items() if k!="resume_arguments"},single)
        limited=matrix.expand_batches(['experiment_variant:=all','start_bias:=B10','end_bias:=B12'])
        self.assertTrue(all(o['bias_ids']==['B10','B11','B12'] for o in limited))

    def test_all_matrix_stops_on_error_and_interrupt(self):
        from threading import Event
        batches=matrix.expand_batches(['experiment_variant:=all'])
        # Use a mock wait so successful sequencing costs no wall time.
        from unittest.mock import Mock
        event=Mock();event.is_set.return_value=False;event.wait.return_value=False
        with patch.object(matrix,'run_batch',return_value=0) as run:
            self.assertEqual(matrix.run_batches(batches,event),0)
            self.assertEqual([c.args[0]['variant'] for c in run.call_args_list],list(matrix.VARIANT_ORDER))
        for code in [5,6,7,130]:
            with patch.object(matrix,'run_batch',side_effect=[0,code]) as run:
                self.assertEqual(matrix.run_batches(batches,event),code)
                self.assertEqual(run.call_count,2)
        event.wait.return_value=True
        with patch.object(matrix,'run_batch',return_value=0) as run:
            self.assertEqual(matrix.run_batches(batches,event),130)
            self.assertEqual(run.call_count,1)
        stopped=Event();stopped.set()
        with patch.object(matrix,'run_batch') as run:
            self.assertEqual(matrix.run_batches(batches,stopped),130)
            run.assert_not_called()

    def test_all_dry_run_never_initializes_ros_or_creates_batches(self):
        with patch.object(matrix.sys,'argv',['run_target_matrix.py','experiment_variant:=all','dry_run:=true']), patch.object(matrix,'preflight') as preflight, patch.object(matrix,'create_batch_directory') as create:
            self.assertEqual(matrix.main(),0)
            preflight.assert_not_called();create.assert_not_called()

    def test_three_suites_counts_and_no_duplicate_nominal_scale(self):
        for scenario,count in [('matrix',240),('camera',20),('camera_scale',50)]:
            batches=matrix.expand_batches(['test:='+scenario,'rounds:=5','dry_run:=true'])
            self.assertEqual(sum(len(o['bias_ids']) for o in batches),count)
            self.assertEqual({o['round'] for o in batches},{1,2,3,4,5})
            if scenario=='camera_scale':
                self.assertEqual({o['camera_scale'] for o in batches},{.75,1.25,1.5,1.75,2.0})
                self.assertEqual({o['variant'] for o in batches},{'rac_only','pcf_rac'})
            else:self.assertTrue(all(o['camera_scale']==1 for o in batches))
        for args in [['test:=bad'],['rounds:=0'],['rounds:=6'],['test:=camera','start_bias:=B01'],['test:=camera_scale','experiment_variant:=compliance']]:
            with self.assertRaises(ValueError):matrix.expand_batches(args)

    def test_camera_scale_is_forwarded_and_used_to_match_records(self):
        with patch.object(matrix.subprocess,'Popen') as launch:
            matrix.run_command('pcf_rac','',Path('/tmp/runs'),None,(), 'camera_conjugated',1.5)
            args=launch.call_args.args[0]
            self.assertIn('camera_bias_scale:=1.5',args)
            self.assertFalse(any(a.startswith('bias_id:=') for a in args))
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);run=root/'date_pcf_rac_camera_conjugated';run.mkdir()
            (run/'metadata.yaml').write_text('experiment_variant: pcf_rac\nbias_set: camera_conjugated\nbias_id: ""\ncamera_bias_scale: 1.5\n')
            self.assertEqual(matrix.find_run_directory(root,'pcf_rac','',str(run),0,'','camera_conjugated',1.5),run)
            self.assertIsNone(matrix.find_run_directory(root,'pcf_rac','',str(run),0,'','camera_conjugated',2.))

    def test_duration_minimum_approach_hold_once_and_all_gaps(self):
        import yaml
        config=yaml.safe_load((TREE/'src/space_assembly_bringup/config/experiment.yaml').read_text())
        expected={'matrix':240,'camera':20,'camera_scale':50}
        for scenario,count in expected.items():
            batches=matrix.expand_batches(['test:='+scenario,'rounds:=5'])
            total,by_method=matrix.estimated_duration(batches,config)
            motion=sum(by_method[o['variant']]*len(o['bias_ids']) for o in batches)
            self.assertAlmostEqual(total,motion+2*(count-1))
        batches=matrix.expand_batches(['test:=camera','rounds:=1'])
        before,times=matrix.estimated_duration(batches,config)
        spiral=config['trajectory']['profiles']['online_contact_probe']['spiral']
        lift=1.875*(spiral['preapproach_z']-min(spiral['stage1']['z'],spiral['stage2']['z']))/spiral['transfer_max_translation_speed']
        delay=config['trajectory']['planner']['trajectory_start_delay']
        self.assertAlmostEqual(times['pcf_rac']-times['compliance'],
            spiral['transfer_min_duration']+spiral['approach_duration']+
            spiral['contact_establish_duration']+20+max(lift,spiral['retract_duration'])+
            spiral['recenter_duration']+spiral['settle_duration']+3*delay)
        config['trajectory']['profiles']['contact_manifold_preapproach']['approach_min_duration']+=3
        after,_=matrix.estimated_duration(batches,config)
        self.assertAlmostEqual(after-before,12.)
        for o in batches:o['post_terminal_duration']+=1
        later,_=matrix.estimated_duration(batches,config)
        self.assertAlmostEqual(later-after,4.)

    def test_twenty_second_protocol_and_duration_for_all_four_methods(self):
        import copy,yaml
        config=yaml.safe_load((TREE/'src/space_assembly_bringup/config/experiment.yaml').read_text())
        batches=matrix.expand_batches(['test:=camera','rounds:=1'])
        self.assertEqual(config['online_contact_manifold']['common']['capture_protocol'],matrix.ACTIVE_CAPTURE_PROTOCOL)
        self.assertEqual(config['online_contact_manifold']['common']['capture_execution_duration'],18.)
        self.assertTrue(all(o['capture_protocol']==matrix.ACTIVE_CAPTURE_PROTOCOL for o in batches))
        old=copy.deepcopy(config)
        old['online_contact_manifold']['common']['capture_execution_duration']=13.
        previous,old_times=matrix.estimated_duration(batches,old)
        current,new_times=matrix.estimated_duration(batches,config)
        self.assertAlmostEqual(current-previous,20.)
        for role in matrix.VARIANT_ORDER:
            self.assertAlmostEqual(new_times[role]-old_times[role],5.)

    def test_new_record_deadline_validation_rejects_old_schedule(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            for name in ['aligned_attachment_pose.csv','contact_wrench.csv','desired_trajectory.csv',
                         'online_spiral_contact_data.csv','registration_used_observations.csv','trajectory_segments.csv']:
                (root/name).write_text('t\n0\n22\n')
            (root/'metadata.yaml').write_text('experiment_variant: compliance\n')
            (root/'actual_trajectory.csv').write_text('t\n0\n22\n')
            (root/'online_contact_points_metadata.yaml').write_text(
                f'capture_protocol: {matrix.ACTIVE_CAPTURE_PROTOCOL}\n')
            options={'capture_protocol':matrix.ACTIVE_CAPTURE_PROTOCOL}
            events=root/'task_events.csv'
            events.write_text('t,task_phase,registration_backend\n1,contact_probe,none\n6,direct_insert,none\n19,hold,none\n')
            self.assertEqual(matrix.validate_run_files(root,'compliance',options),[])
            for wrong_hold in (14.,24.):
                events.write_text(f't,task_phase,registration_backend\n1,contact_probe,none\n6,direct_insert,none\n{wrong_hold},hold,none\n')
                self.assertIn('task_events.csv(capture_deadline_mismatch)',
                              matrix.validate_run_files(root,'compliance',options))

    def test_resume_matrix_only_truncates_first_batch(self):
        args=['test:=matrix','rounds:=5','resume_round:=3','resume_method:=rac_only','resume_bias:=B05']
        batches=matrix.expand_batches(args)
        self.assertEqual((batches[0]['round'],batches[0]['variant']),(3,'rac_only'))
        self.assertEqual(batches[0]['bias_ids'],matrix.BIAS_IDS[5:])
        self.assertEqual(sum(len(o['bias_ids']) for o in batches),116)
        self.assertTrue(all(o['bias_ids']==matrix.BIAS_IDS[1:] for o in batches[1:]))
        self.assertEqual((batches[-1]['round'],batches[-1]['variant']),(5,'pcf_rac'))

    def test_resume_camera_and_scale_follow_original_order(self):
        camera=matrix.expand_batches(['test:=camera','rounds:=5','resume_round:=3','resume_method:=pcf_rac'])
        self.assertEqual(len(camera),9)
        scaled=matrix.expand_batches(['test:=camera_scale','rounds:=5','resume_round:=3','resume_method:=pcf_rac','resume_scale:=1.25'])
        self.assertEqual(len(scaled),27)
        self.assertEqual([(o['round'],o['camera_scale'],o['variant']) for o in scaled[:3]],[(3,1.25,'pcf_rac'),(3,1.5,'rac_only'),(3,1.5,'pcf_rac')])
        self.assertTrue(all(o['camera_scale']!=1 for o in scaled))
        import shlex
        custom=['test:=matrix','rounds:=5','experiment_variant:=rac_only','start_bias:=B02','trial_timeout:=200']
        original=matrix.expand_batches(custom)[2]
        command=matrix.continuation_command(original,'B05')
        resumed=matrix.expand_batches(shlex.split(command)[1:])
        self.assertTrue(all(o['variant']=='rac_only' and o['trial_timeout']==200 for o in resumed))
        self.assertEqual(resumed[0]['round'],3)
        self.assertEqual(resumed[0]['bias_ids'][0],'B05')
        self.assertEqual(resumed[1]['bias_ids'][0],'B02')
        for args in [['rounds:=5','resume_round:=6'],['test:=camera','resume_bias:=B01'],['test:=camera_scale','resume_scale:=1'],['test:=camera_scale','resume_method:=compliance']]:
            with self.assertRaises(ValueError):matrix.expand_batches(args)

    def test_single_camera_has_no_profile_id(self):
        for role in ['compliance','pcf_compliance','rac_only','pcf_rac']:
            args=['experiment_variant:='+role,'bias_set:=camera_conjugated']
            result=self.invoke(*args)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertNotIn('bias_id:=',result.stdout)
            for extra in ['bias_id:=B00','bias_id:=B11','bias_id:=C11','bias_scale:=2']:
                self.assertNotEqual(self.invoke(*args,extra).returncode,0)
        self.assertNotEqual(self.invoke('experiment_variant:=compliance','bias_set:=target_matrix').returncode,0)

    def test_old_names_and_duplicate_parameters_rejected(self):
        for role in ['benchmark','nr_cmr','wgra_only','nr_cmr_wgc']:
            self.assertNotEqual(self.invoke('experiment_variant:='+role,'bias_set:=target_matrix','bias_id:=B00').returncode,0)
        self.assertNotEqual(self.invoke('experiment_variant:=compliance','bias_set:=target_matrix','bias_id:=B00','bias_id:=B01').returncode,0)
    def test_matrix_uses_same_four_system_identity(self):
        for role in ['compliance','pcf_compliance','rac_only','pcf_rac']:
            args=['experiment_variant:='+role,'dry_run:=true']
            o=matrix.parse_arguments(args)
            self.assertEqual(o['contact_field_k60'],role!='compliance')
            self.assertEqual(o['capture_controller'],'registration_anchor' if role in ['rac_only','pcf_rac'] else 'none')
            self.assertEqual(o['run_suffix'],'')
            self.assertGreaterEqual(o['post_terminal_duration'],2.2)
            with self.assertRaises(ValueError):matrix.parse_arguments(args+['capture_controller:=wgra'])
    def test_old_run_directory_cannot_be_mistaken_for_new(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);old=root/'date_nr_cmr_wgc_target_matrix_B00';old.mkdir()
            (old/'metadata.yaml').write_text('experiment_variant: nr_cmr_wgc\nbias_set: target_matrix\nbias_id: B00\n')
            self.assertIsNone(matrix.find_run_directory(root,'pcf_rac','B00',str(old),0))

    def test_damping_recording_gate_rejects_old_kernel_and_missing_log(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            for name in ['actual_trajectory.csv','aligned_attachment_pose.csv','contact_wrench.csv','desired_trajectory.csv','online_spiral_contact_data.csv','registration_used_observations.csv','trajectory_segments.csv']:
                (root/name).write_text('t\n0\n12.1\n')
            (root/'metadata.yaml').write_text('experiment_variant: pcf_rac\n')
            (root/'task_events.csv').write_text('t,task_phase,registration_completed\n0,wrench_guide,1\n10,hold,1\n')
            md='registration_backend: contact_field_k60\ncapture_controller: registration_anchor\ncapture_anchor_bound: true\ncapture_anchor_model: registration_shaped_damping_v1\ncapture_shape_time_s: 1\ncapture_anchor_steps_schema_version: 5\n'
            md += 'capture_damping_row_major: [' + ','.join(['1']*25) + ']\n'
            (root/'online_contact_points_metadata.yaml').write_text(md)
            (root/'capture_anchor_steps.csv').write_text('capture_time,reference_dissipation_j\n1,0\n')
            options={'contact_field_k60':True,'capture_controller':'registration_anchor'}
            self.assertEqual(matrix.validate_run_files(root,'pcf_rac',options),[])
            strict=dict(options,capture_protocol='final_contact_10s_execute_2s_hold_v4')
            self.assertIn('online_contact_points_metadata.yaml(wrong_capture_protocol_rebuild_required)',
                          matrix.validate_run_files(root,'pcf_rac',strict))
            (root/'online_contact_points_metadata.yaml').write_text(md+'capture_protocol: final_contact_10s_execute_2s_hold_v4\n')
            self.assertEqual(matrix.validate_run_files(root,'pcf_rac',strict),[])
            (root/'online_contact_points_metadata.yaml').write_text(md.replace('registration_shaped_damping_v1','dissipative_moving_anchor_v1'))
            self.assertTrue(any('expected_shaped_damping' in x for x in matrix.validate_run_files(root,'pcf_rac',options)))
            (root/'online_contact_points_metadata.yaml').write_text(md)
            (root/'capture_anchor_steps.csv').write_text('capture_time\n1\n')
            self.assertIn('capture_anchor_steps.csv(missing_viscous_dissipation)',matrix.validate_run_files(root,'pcf_rac',options))

if __name__=='__main__':unittest.main()
