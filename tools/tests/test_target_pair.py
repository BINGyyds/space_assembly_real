"""No ROS or robot processes; exercise scheduling, stop, resume and cache provenance."""
import copy
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

TREE=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(TREE/'tools'))
import run_target_pair as pair
RUNTIME=TREE/'src/space_assembly_estimation/lib/contact_field_runtime'
sys.path.insert(0,str(RUNTIME))
from paired_capture import PairInformation
import numpy as np

class PairTests(unittest.TestCase):
    def setUp(self):
        patcher=patch.object(pair,'trial_damping',return_value=[1.]*25)
        patcher.start();self.addCleanup(patcher.stop)

    def test_balanced_complete_plan_and_default_unchanged(self):
        opts=pair.parse_arguments([]);plan=pair.make_plan(opts)
        self.assertEqual(len(plan),30)
        for i in range(0,30,2):
            a,b=plan[i:i+2]
            self.assertEqual(a['pair_id'],b['pair_id']);self.assertEqual({a['source'],b['source']},{'cmr','pcf'})
        self.assertEqual(sum(t['source']=='cmr' for t in plan if t['slot']==0),8)
        baseline=pair.matrix.expand_batches(['rounds:=5'])
        self.assertEqual(sum(len(b['bias_ids']) for b in baseline),260)
        for t in plan:
            b=pair.batch_options(opts,t)
            self.assertEqual(b['variant'],'pcf_rac');self.assertEqual(b['capture_protocol'],pair.matrix.ACTIVE_CAPTURE_PROTOCOL)
            self.assertEqual(b['trial_timeout'],150)

    def test_invalid_plan(self):
        for args in [['cases:=B07,B07'],['cases:=B13'],['rounds:=0'],['resume_dir:=relative'],
                     ['resume_dir:=/tmp/a','rounds:=5'],['gain:=5']]:
            with self.assertRaises(ValueError):pair.parse_arguments(args)

    def test_dry_run_never_imports_ros_or_writes(self):
        with patch.object(pair.matrix,'preflight') as preflight,patch.object(pair,'save_state') as save:
            self.assertEqual(pair.main(['dry_run:=true']),0)
            preflight.assert_not_called();save.assert_not_called()

    def state(self):
        opts=pair.parse_arguments(['rounds:=1','cases:=B07'])
        return dict(schema=pair.SCHEMA,options=opts,plan=pair.make_plan(opts),completed=0,pairs={},attempts=[],active_configuration={})

    def test_stop_resume_reuses_exact_cache(self):
        with tempfile.TemporaryDirectory() as td:
            directory=Path(td);state=self.state();calls=[]
            def run(batch,event):
                calls.append(batch)
                if len(calls)==1:
                    Path(batch['pair_cache']).parent.mkdir();Path(batch['pair_cache']).write_text('{}')
                return 0 if len(calls)==1 else 6
            event=threading.Event()
            with patch.object(pair,'active_configuration',return_value={}),patch.object(pair.matrix,'run_batch',side_effect=run),patch.object(event,'wait',return_value=False):
                self.assertEqual(pair.execute_plan(directory,state,event),6)
            self.assertEqual(state['completed'],1)
            self.assertEqual(calls[0]['pair_cache'],calls[1]['pair_cache'])
            self.assertIn('pair_cache_mode:=reuse',calls[1]['research_arguments'])
            restored=pair.load_state(directory)
            with patch.object(pair,'active_configuration',return_value={}),patch.object(pair.matrix,'run_batch',return_value=0) as run:
                self.assertEqual(pair.execute_plan(directory,restored,event),0)
                self.assertEqual(run.call_count,1)
                self.assertEqual(run.call_args.args[0]['pair_cache'],calls[0]['pair_cache'])

    def test_missing_cache_and_config_stop_before_launch(self):
        with tempfile.TemporaryDirectory() as td:
            state=self.state();state['completed']=1
            with patch.object(pair,'active_configuration',return_value={}),patch.object(pair.matrix,'run_batch') as run:
                with self.assertRaises(RuntimeError):pair.execute_plan(Path(td),state,threading.Event())
                run.assert_not_called()
            state=self.state()
            with patch.object(pair,'active_configuration',return_value={'changed':True}),patch.object(pair.matrix,'run_batch') as run:
                with self.assertRaises(RuntimeError):pair.execute_plan(Path(td),state,threading.Event())
                run.assert_not_called()

    def test_failed_first_preserved_new_attempt(self):
        with tempfile.TemporaryDirectory() as td:
            directory=Path(td);state=self.state();caches=[]
            def failed(batch,event):
                path=Path(batch['pair_cache']);path.parent.mkdir(exist_ok=True);path.write_text('{}');caches.append(path);return 6
            with patch.object(pair,'active_configuration',return_value={}),patch.object(pair.matrix,'run_batch',side_effect=failed):
                self.assertEqual(pair.execute_plan(directory,state,threading.Event()),6)
                self.assertEqual(pair.execute_plan(directory,state,threading.Event()),6)
            self.assertEqual(state['completed'],0);self.assertNotEqual(caches[0],caches[1]);self.assertTrue(all(p.is_file() for p in caches))

    def test_cache_exact_numeric_reuse_rejects_identity_and_tampering(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'pair.json';prior=np.eye(4);target=prior.copy();target[0,3]=.003
            initial=np.diag([1.,2.,3.,4.,5.,6.]);config={'G':[.04,.04,4,4,4]};model={'id':'same'}
            writer=PairInformation(path,'create','r1_B07',config,model)
            a,t,d=writer.bind(prior,initial,target,'r/first','token1')
            reader=PairInformation(path,'reuse','r1_B07',config,model)
            b,t2,d2=reader.bind(prior,2*initial,np.eye(4),'r/second','token2')
            np.testing.assert_array_equal(a,b);np.testing.assert_array_equal(t,t2)
            self.assertEqual(d['cache_digest'],d2['cache_digest'])
            self.assertEqual(d2['source_request_id'],'r/first')
            self.assertEqual(d2['live_shadow_information_target6_row_major'],(2*initial).reshape(-1).tolist())
            for other in [PairInformation(path,'reuse','wrong',config,model),
                          PairInformation(path,'reuse','r1_B07',{'G':[5]},model),
                          PairInformation(path,'reuse','r1_B07',config,{'id':'other'})]:
                with self.assertRaises(ValueError):other.bind(prior,initial,target,'r/second','token2')
            changed=prior.copy();changed[1,3]=.001
            with self.assertRaises(ValueError):reader.bind(changed,initial,target,'r/second','token2')
            with self.assertRaises(ValueError):PairInformation(path,'create','r1_B07',config,model)
            record=json.loads(path.read_text());record['content']['information_target6_row_major'][0]=0;path.write_text(json.dumps(record))
            with self.assertRaises(ValueError):reader.bind(prior,initial,target,'r/second','token2')


class WorkerPairTests(unittest.TestCase):
    def test_pair_operation_target_binding_and_numeric_metric_reuse(self):
        from types import SimpleNamespace
        import bridge
        spec=importlib.util.spec_from_file_location('pair_boundary_worker',TREE/'src/space_assembly_estimation/scripts/contact_field_worker.py')
        worker=importlib.util.module_from_spec(spec);spec.loader.exec_module(worker)
        pcf=np.eye(4);pcf[0,3]=.002
        cmr=np.eye(4);cmr[0,3]=.004
        class Solver:
            manifold=None;fields={'single60':None}
            def process(self,request):
                return dict(status='ok',request_id=request['request_id'],model_id=bridge.MODEL_ID,method='single60',
                    estimate_base_target=pcf,solver_seconds=.1,request_processing_seconds=.1,
                    diagnostics=dict(solver_version=bridge.SOLVER_VERSION,registration_dof=6,initial_guesses=1,
                        observations=len(request['observations_base_male']),iterations=2,numeric_result_valid=True,
                        input_gate_passed=True,correction_limits_applied=False,final_loss=.01,final_rank=5,
                        condition_is_finite=True,final_condition=2.))
        def info(obs,target,*args,**kwargs):
            return dict(estimate_B_F=target,information_target6=np.eye(6)*len(obs),
                support=dict(observations=len(obs),all_observations_retained=True,runtime_query_K=60),
                diagnostic_scaled_rank6=6,diagnostic_scaled_singular_values=np.ones(6),
                coordinate='right',residual_unit='height',matrix_units='physical',frozen=True)
        def request(source,count=100):
            return SimpleNamespace(**bridge.CONTRACT,operation='paired_'+source,run_id='r',request_id='r/'+source,
                base_frame_id='base',observation_count=count,
                observations_row_major=np.tile(np.eye(4),(count,1,1)).reshape(-1).tolist(),
                prior_row_major=np.eye(4).reshape(-1).tolist())
        def anchor(req,res):
            return SimpleNamespace(**bridge.CONTRACT,request_id=req.request_id+'/anchor',registration_request_id=req.request_id,
                run_id='r',base_frame_id='base',observation_token=res.observation_token,
                applied_target_row_major=res.estimate_row_major,pcf_target_row_major=res.pcf_estimate_row_major)
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'cache.json';replies=[]
            for source,mode,count in [('cmr','create',100),('pcf','reuse',200)]:
                context=PairInformation(path,mode,'r_B07',{}, {})
                w=worker.Worker(bridge,Solver(),SimpleNamespace,'base',SimpleNamespace,info,
                    paired_source=source,pair_information=context,cmr_solver=lambda *args:(cmr,[dict(iteration=0)]))
                req=request(source,count);res=w.handle(req);self.assertTrue(res.success,res.error)
                np.testing.assert_array_equal(res.estimate_row_major,(cmr if source=='cmr' else pcf).reshape(-1))
                ar=anchor(req,res)
                if source=='cmr':
                    invalid=copy.deepcopy(ar);invalid.pcf_target_row_major=cmr.reshape(-1).tolist()
                    self.assertFalse(w.handle_anchor(invalid).success)
                    ar.request_id += '_retry'
                reply=w.handle_anchor(ar);self.assertTrue(reply.success,reply.error)
                replies.append(reply);self.assertFalse(w.handle_anchor(ar).success)
            np.testing.assert_array_equal(replies[0].information_target6_row_major,replies[1].information_target6_row_major)
            self.assertFalse(json.loads(replies[1].diagnostics_json)['all_observations_from_registration_cache'])
            ordinary=worker.Worker(bridge,Solver(),SimpleNamespace,'base')
            self.assertFalse(ordinary.handle(request('cmr')).success)

if __name__=='__main__':unittest.main()
