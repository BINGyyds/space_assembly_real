"""Opt-in state-machine test with fake robot/sensor/planner and estimator services.

Run only inside an isolated, network-disabled container with a private roscore:
SPACE_ASSEMBLY_MOCK_ONLY=1 python3 tools/tests/test_final_contact_ros.py
This exercises the compiled task node, not contact physics or hardware accuracy.
"""
import os
import unittest
from pathlib import Path

@unittest.skipUnless(os.environ.get('SPACE_ASSEMBLY_MOCK_ONLY') == '1', 'isolated ROS mock test only')
class FinalContactROS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import rospy
        rospy.init_node('final_contact_protocol_mock', anonymous=True)

    def run_case(self, role, never_contact=False, late_contact=False, stale_solver=False, shared_mode="", precomputed=False):
        import copy, math, signal, subprocess, tempfile, time, json
        import numpy as np
        import rospy, yaml
        from tf.transformations import quaternion_from_matrix, quaternion_matrix, rotation_matrix
        from geometry_msgs.msg import PoseStamped
        from franka_msgs.msg import FrankaState
        from std_msgs.msg import String, Empty
        from space_assembly_msgs.msg import TrajectoryCommand, ContactState, FtWrenchStamped, ContactManifoldReference
        from space_assembly_estimation.srv import RegisterContactField, RegisterContactFieldResponse, EvaluateCaptureAnchor, EvaluateCaptureAnchorResponse
        root=Path(os.environ.get('SPACE_ASSEMBLY_TEST_WORKSPACE',str(Path(__file__).resolve().parents[2])))
        robot=yaml.safe_load((root/'src/space_assembly_bringup/config/robot.yaml').read_text())
        config=yaml.safe_load((root/'src/space_assembly_bringup/config/experiment.yaml').read_text())
        # Shorten mock-only positioning/exploration; leave the real 5/18/20 s deadlines unchanged.
        common=config['online_contact_manifold']['common']
        common['observation_duration']=1.5
        common['approach_settle_duration']=.02
        common['manifold_path']=str(root/'src/space_assembly_estimation/lib/offline_data.csv')
        profiles=config['trajectory']['profiles']
        profiles['contact_manifold_preapproach']['approach_min_duration']=.1
        for name in ('online_contact_probe',):
            sp=profiles[name]['spiral']
            sp.update(transfer_min_duration=.05,approach_duration=.1,contact_establish_duration=.1,
                      retract_duration=.1,recenter_duration=.1,settle_duration=.05,
                      transfer_max_translation_speed=5.,transfer_max_rotation_speed=5.)
        probe=profiles['online_contact_probe']['spiral']
        probe['exploration_duration']=1.5
        probe['stage1']['duration']=.75;probe['stage2']['duration']=.75
        config['trajectory']['planner']['trajectory_start_delay']=.01
        # Exact orthogonal rotations in fake state generation.
        robot['tcp']['rotation_ee_tcp']=[1.,0.,0.,0.,1.,0.,0.,0.,1.]
        def transform(rot,pos):
            t=np.eye(4);t[:3,:3]=np.asarray(rot).reshape(3,3);t[:3,3]=pos;return t
        ee_tcp=transform(robot['tcp']['rotation_ee_tcp'],robot['tcp']['position_ee_tcp'])
        male=transform(robot['docking_interface']['rotation_attachment_male'],robot['docking_interface']['position_attachment_male'])
        aligned=config['benchmark']['aligned_attachment_pose']
        rv=np.asarray(aligned['orientation_rotation_vector']);theta=np.linalg.norm(rv)
        attachment=rotation_matrix(theta,rv/theta);attachment[:3,3]=aligned['position']
        prior=attachment@male
        pre=prior.copy();pre[:3,3]+=prior[:3,2]*.03
        state={'pose':pre@np.linalg.inv(male),'phase':'waiting','phase_time':time.monotonic(),
               'events':[],'commands':[],'operations':[],'cancel':0,'capture_start':None,
               'count':0,'last_reference':None}
        def set_phase(msg):
            if msg.data!=state['phase']:
                state['phase']=msg.data;state['phase_time']=time.monotonic()
                state['events'].append((msg.data,time.monotonic()))
                if msg.data in ('direct_insert','wrench_guide'):state['capture_start']=time.monotonic()
        def command(msg):
            state['commands'].append(msg)
            if msg.command_id in ('shared_matrix_reset_retract','contact_manifold_retract','contact_manifold_return_common_preapproach'):
                po=msg.waypoints[-1].pose
                t=quaternion_matrix([po.orientation.x,po.orientation.y,po.orientation.z,po.orientation.w])
                t[:3,3]=[po.position.x,po.position.y,po.position.z];state['pose']=t;state['command_pose']=t.copy()
        def reference(msg):
            if msg.active:state['last_reference']=copy.deepcopy(msg)
        def cancel(_):state['cancel']+=1
        def registration(req):
            state['operations'].append(req.operation);state['count']=req.observation_count
            response=RegisterContactFieldResponse()
            for key in ('request_id','operation','run_id','model_id','base_frame_id'):setattr(response,key,getattr(req,key))
            response.success=True;response.observation_token='mock-observations';response.observations=req.observation_count
            response.solver_version='old_five_dof' if stale_solver else 'symmetric_cmr_nearest_group6_single60_v1' if role=='cmr_rac' else 'pcf_se3_single60_v1'
            response.registration_dof=6 if req.operation in ('register_pose','register_cmr') else 0
            response.initial_guesses=1 if req.operation in ('register_pose','register_cmr') else 0
            t=np.asarray(req.prior_row_major).reshape(4,4)
            if req.operation in ('register_pose','register_cmr'):
                correction=rotation_matrix(.01,[0,0,1]);correction[:3,3]=[.002,-.001,.003]
                t=t@correction;response.iterations=1;response.final_rank=6
            response.estimate_row_major=t.reshape(-1).tolist();response.diagnostics_json='{}'
            return response
        def information(req):
            response=EvaluateCaptureAnchorResponse()
            for key in ('request_id','registration_request_id','observation_token','run_id','model_id','base_frame_id'):
                setattr(response,key,getattr(req,key))
            response.success=True;response.applied_target_row_major=req.applied_target_row_major
            response.information_source="applied_target"
            response.information_target_row_major=req.applied_target_row_major
            response.information_target6_row_major=np.diag([100.,100.,100.,1.,1.,1.]).reshape(-1).tolist()
            response.information_coordinates='target_local_right_x_y_z_rx_ry_rz'
            response.information_units='standardized_height_squared_per_m_rad_outer_product'
            response.observations=state['count'];response.diagnostics_json='{}';return response
        stem='/space_assembly'
        handles=[rospy.Subscriber(stem+'/estimation/state',String,set_phase),
                 rospy.Subscriber(stem+'/planner/command',TrajectoryCommand,command),
                 rospy.Subscriber(stem+'/estimation/contact_manifold_reference',ContactManifoldReference,reference),
                 rospy.Subscriber(stem+'/control/cancel',Empty,cancel)]
        services=[] if precomputed else [rospy.Service(stem+'/registration/contact_field_k60',RegisterContactField,registration),
                  rospy.Service(stem+'/registration/contact_field_k60/anchor',EvaluateCaptureAnchor,information)]
        pubs=[rospy.Publisher('/franka_states',FrankaState,queue_size=1),
              rospy.Publisher(stem+'/ft_sensor/contact_wrench',FtWrenchStamped,queue_size=1),
              rospy.Publisher(stem+'/data/contact_state',ContactState,queue_size=1),
              rospy.Publisher(stem+'/data/trajectory_tracking_output_directory',String,queue_size=1,latch=True)]
        rospy.set_param(stem+'/config/robot',robot);rospy.set_param(stem+'/config/experiment',config)
        private='/contact_manifold_task'
        rospy.set_param(private,dict(experiment_variant=role,bias_set='target_matrix',bias_id='B00',
                                    contact_field_run_id='mock_'+role,
                                    contact_field_model_id='hardware_20260909_wrench_single60_frozen'))
        with tempfile.TemporaryDirectory(prefix='capture_ros_') as tmp:
            if precomputed:
                # No estimator services or manifold file exist in this branch.
                rospy.set_param(private+'/manifold_path','/nonexistent/fixed_capture_must_not_load.csv')
                fixed=json.loads((root/'src/space_assembly_estimation/lib/precomputed_capture/inputs.json').read_text())
                b=fixed['records']['r01_B00']
                b['prior_row_major']=prior.reshape(-1).tolist()
                b['base_frame']=robot['base_frame_id']
                correction=rotation_matrix(.01,[0,0,1]);correction[:3,3]=[.002,-.001,.003]
                target=prior@correction
                for m in b['methods'].values():
                    m['target_row_major']=m['information_target_row_major']=target.reshape(-1).tolist()
                    m['information_target6_row_major']=np.diag([100.,100.,100.,1.,1.,1.]).reshape(-1).tolist()
                path=Path(tmp)/'fixed.json';path.write_text(json.dumps(fixed))
                rospy.set_param(private+'/precomputed_capture_path',str(path))
                rospy.set_param(private+'/precomputed_capture_block','r01_B00')
            if shared_mode:
                probe_path=Path(tmp)/'probe.json'
                rospy.set_param(private+'/shared_probe_mode',shared_mode)
                rospy.set_param(private+'/shared_probe_path',str(probe_path))
                rospy.set_param(private+'/shared_block_id','mock_B00')
                if shared_mode=='reuse':
                    observations=[]
                    for x in np.linspace(0,2,300):
                        local=rotation_matrix(.05*math.sin(x*17),[1,1,1])
                        local[:3,3]=[.01*math.sin(x*19),.01*math.cos(x*13),.003]
                        observations.append((prior@local).reshape(-1).tolist())
                    probe_path.write_text(json.dumps(dict(content=dict(
                        identity=dict(schema='shared_target_matrix_probe_v1',block_id='mock_B00',bias_id='B00',base_frame=robot['base_frame_id']),
                        prior_row_major=prior.reshape(-1).tolist(),observations_row_major=observations))))
            log_path=Path(tmp)/'task.log'
            with log_path.open('w') as log:
                node=subprocess.Popen([str(root/'devel/lib/space_assembly_estimation/contact_manifold_task')],stdout=log,stderr=subprocess.STDOUT)
            try:
                pubs[3].publish(String(tmp));deadline=time.monotonic()+35;seq=0
                while time.monotonic()<deadline:
                    if node.poll() is not None:
                        time.sleep(.05);self.fail(log_path.read_text() or 'task exited before motion')
                    phase=state['phase'];elapsed=time.monotonic()-state['phase_time']
                    pose=state.get('command_pose',state['pose']).copy() if phase in ('reset_retract','register','pre_capture_align','contact_probe') else state['pose'].copy();force=0.
                    if phase=='explore':
                        local=rotation_matrix(.05*math.sin(elapsed*17),[1,1,1])
                        local[:3,3]=[.01*math.sin(elapsed*19),.01*math.cos(elapsed*13),.003]
                        pose=prior@local@np.linalg.inv(male);state['pose']=pose;force=-2.
                    elif phase=='contact_probe' and not never_contact and not late_contact and elapsed>.30:
                        force=-1.
                    elif phase in ('direct_insert','wrench_guide','hold'):
                        # Missing/late contact and contact loss must not shift the 18 s deadline.
                        force=0. if never_contact or (late_contact and elapsed<1.) or 2.<elapsed<3. else -2.
                    stamp=rospy.Time.now();seq+=1
                    paired=PoseStamped();paired.header.stamp=stamp;paired.header.frame_id=robot['base_frame_id']
                    p=pose[:3,3];q=quaternion_from_matrix(pose)
                    paired.pose.position.x,paired.pose.position.y,paired.pose.position.z=p
                    paired.pose.orientation.x,paired.pose.orientation.y,paired.pose.orientation.z,paired.pose.orientation.w=q
                    fs=FrankaState();fs.O_T_EE=(pose@np.linalg.inv(ee_tcp)).T.reshape(-1).tolist();pubs[0].publish(fs)
                    ft=FtWrenchStamped();ft.header.stamp=stamp;ft.header.frame_id='attachment';ft.source_frame_number=seq
                    ft.paired_tcp_pose=paired;ft.wrench.force.z=force;pubs[1].publish(ft)
                    cs=ContactState();cs.header=ft.header;cs.source_frame_number=seq;cs.paired_tcp_pose=paired
                    cs.valid=True;cs.in_contact=phase=='explore';cs.force_norm=abs(force);pubs[2].publish(cs)
                    if phase=='failed' or phase=='prepared':break
                    if phase=='hold' and elapsed>=2.05:break
                    time.sleep(.004)
                phases=[p for p,_ in state['events']]
                if stale_solver:
                    self.assertIn('failed',phases,log_path.read_text())
                    self.assertNotIn('contact_probe',phases)
                    self.assertIn('invalid diagnostics',log_path.read_text())
                    return
                if shared_mode=='collect':
                    self.assertIn('prepared',phases,log_path.read_text());self.assertNotIn('failed',phases)
                    self.assertIn('explore',phases);self.assertNotIn('contact_probe',phases)
                    self.assertNotIn('hold',phases);self.assertEqual(state['operations'],['register_pose'])
                    return
                if shared_mode or precomputed:
                    self.assertIn('reset_retract',phases)
                    self.assertLess(phases.index('reset_retract'),phases.index('approach'))
                    self.assertNotIn('explore',phases)
                self.assertIn('hold',phases,log_path.read_text());self.assertNotIn('failed',phases)
                self.assertLess(phases.index('pre_capture_align'),phases.index('contact_probe'))
                ts=dict(state['events']);capture='wrench_guide' if 'rac' in role else 'direct_insert'
                self.assertGreater(ts[capture]-ts['contact_probe'],.30)
                self.assertAlmostEqual(ts['hold']-ts['contact_probe'],18.,delta=.15)
                if never_contact or late_contact:
                    self.assertAlmostEqual(ts[capture]-ts['contact_probe'],5.,delta=.15)
                else:
                    self.assertLess(ts[capture]-ts['contact_probe'],1.)
                self.assertIsNotNone(state['last_reference']);self.assertEqual(state['last_reference'].task_phase,'hold')
                self.assertEqual(state['operations'],[] if role=='compliance' or precomputed else ['cache_prior' if role=='rac_only' else 'register_cmr' if role=='cmr_rac' else 'register_pose'])
                descent=[c for c in state['commands'] if c.command_id=='contact_manifold_final_descent'][0]
                p=descent.waypoints[0].pose;descent_t=quaternion_matrix([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])
                descent_t[:3,3]=[p.position.x,p.position.y,p.position.z]
                local=np.linalg.inv(prior)@descent_t@male
                self.assertAlmostEqual(local[2,3],.003 if role.startswith('pcf') or role=='cmr_rac' else 0.,places=8)
                self.assertAlmostEqual(local[0,3],.002 if role.startswith('pcf') or role=='cmr_rac' else 0.,delta=2e-5)
                md=yaml.safe_load((Path(tmp)/'online_contact_points_metadata.yaml').read_text())
                self.assertEqual(md['capture_protocol'],'preapproach_fixed_18s_execute_2s_hold_v6')
                self.assertEqual(md['final_contact_established'],not never_contact)
                self.assertEqual(md['capture_clock_origin'],'preapproach_final_descent_command')
                self.assertEqual(md['capture_evaluation_window_relative_to_capture'],[18,20])
                self.assertEqual(md['capture_plot_time_origin'],'contact_probe_event')
                if role!='compliance':
                    self.assertEqual(md['registration_solver_version'],'symmetric_cmr_nearest_group6_single60_v1' if role=='cmr_rac' else 'pcf_se3_single60_v1')
                    self.assertEqual(md['registration_dof'],6 if role.startswith('pcf') or role=='cmr_rac' else 0)
                    self.assertEqual(md['registration_initial_guesses'],1 if role.startswith('pcf') or role=='cmr_rac' else 0)
                if precomputed:
                    self.assertNotIn('register',phases)
                    self.assertFalse(md['exploration_performed'])
                    self.assertFalse(md['registration_executed'])
                    self.assertFalse(md['runtime_manifold_loaded'])
                    self.assertEqual(md['registration_source'],'precomputed')
                    self.assertEqual(md['registration_model_id'],'hardware_b07_add157_20000_unbalanced')
                    self.assertTrue(np.allclose(np.asarray(md['capture_approach_frame_base_row_major']).reshape(4,4),prior,atol=1e-12))
                if role!='compliance' and not precomputed:
                    ret=[c for c in state['commands'] if c.command_id=='contact_manifold_return_common_preapproach'][0]
                    pp=ret.waypoints[-1].pose
                    rt=quaternion_matrix([pp.orientation.x,pp.orientation.y,pp.orientation.z,pp.orientation.w]);rt[:3,3]=[pp.position.x,pp.position.y,pp.position.z]
                    self.assertTrue(np.allclose(rt@male,pre,atol=1e-8))
            finally:
                node.send_signal(signal.SIGINT)
                try:node.wait(timeout=5)
                except subprocess.TimeoutExpired:node.kill();node.wait()
                for h in handles:h.unregister()
                for p in pubs:p.unregister()
                for service in services:service.shutdown()
                print('ROS mock:',role,'never_contact=',never_contact,'phases=',[p for p,_ in state['events']],flush=True)

    def test_fixed_results_capture_without_manifold_or_services(self):
        for role in ('pcf_rac','cmr_rac'):
            with self.subTest(role=role):self.run_case(role,precomputed=True)

    def test_shared_collection_finishes_without_capture(self):
        self.run_case('pcf_compliance',shared_mode='collect')

    def test_shared_matrix_capture_roles_skip_exploration(self):
        for role in ('compliance','pcf_compliance','rac_only','cmr_rac','pcf_rac'):
            with self.subTest(role=role):
                self.run_case(role,shared_mode='direct' if role=='compliance' else 'reuse')

    def test_stale_solver_is_rejected_before_capture(self):
        self.run_case('pcf_compliance',stale_solver=True)

    def test_four_roles_final_contact_clock(self):
        for role in ('compliance','pcf_compliance','rac_only','pcf_rac'):
            with self.subTest(role=role):self.run_case(role)

    def test_missing_contact_starts_at_five_seconds_and_preserves_hold(self):
        self.run_case('compliance',never_contact=True)

    def test_late_contact_does_not_restart_clock(self):
        self.run_case('rac_only',late_contact=True)

if __name__=='__main__':unittest.main()
