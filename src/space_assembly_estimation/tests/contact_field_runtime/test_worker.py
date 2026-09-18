#!/usr/bin/env python3
"""ROS-independent boundary tests plus one actual 0909 frozen solve/info parity.

Inputs and reference raw estimate are explicit arguments; no truth is loaded.
"""
from pathlib import Path
from types import SimpleNamespace
import argparse,ast,copy,importlib.util,json,sys,time
import numpy as np

PKG=Path(__file__).resolve().parents[2]
RUNTIME=PKG/'lib/contact_field_runtime'


def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);obj=importlib.util.module_from_spec(spec)
    sys.modules[name]=obj;spec.loader.exec_module(obj);return obj


class Message(SimpleNamespace):
    def __init__(self,**kwargs):super().__init__(**kwargs)


class Clock:
    value=0.
    def __call__(self):return self.value


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--input',required=True,type=Path)
    parser.add_argument('--expected-estimate',required=True,type=Path)
    parser.add_argument('--reference-information',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args();args.output.parent.mkdir(parents=True,exist_ok=True)
    worker=module('tested_contact_worker',PKG/'scripts/contact_field_worker.py')
    bridge=module('tested_frozen_bridge',RUNTIME/'bridge.py')
    information=module('tested_runtime_information',RUNTIME/'information.py')
    data=np.load(args.input,allow_pickle=False)
    if set(data.files)!={'observations','prior'}:raise ValueError('Exact pose-only input schema required')
    obs=data['observations'];prior=data['prior'];expected=np.load(args.expected_estimate,allow_pickle=False)['estimate']
    initialized=time.perf_counter();solver=bridge.FrozenHardwareRegistration();init_time=time.perf_counter()-initialized
    def registration(name='r/register'):
        return Message(**bridge.CONTRACT,request_id=name,run_id='r',operation='register_pose',base_frame_id='test_taught_alignment',
            observation_count=len(obs),observations_row_major=obs.reshape(-1,order='C').tolist(),
            prior_row_major=prior.reshape(-1,order='C').tolist())
    def anchor(request,response,target,name='r/anchor'):
        return Message(**bridge.CONTRACT,request_id=name,registration_request_id=request.request_id,
            observation_token=response.observation_token,run_id=request.run_id,base_frame_id=request.base_frame_id,
            applied_target_row_major=target.reshape(-1,order='C').tolist())
    live=worker.Worker(bridge,solver,Message,'test_taught_alignment',Message,information.extract_information)
    request=registration();started=time.perf_counter();response=live.handle(request);solve_time=time.perf_counter()-started
    assert response.success,response.error
    raw=np.array(response.estimate_row_major).reshape(4,4)
    estimate_error=float(np.max(abs(raw-expected)))
    assert estimate_error<1e-11,estimate_error
    # Caller supplies a target deliberately distinct from raw. This tests the
    # service identity boundary, not an emulation of the actual C++ limiter.
    applied=prior@solver.SE3.exp_se3(.45*solver.SE3.log_se3(np.linalg.inv(prior)@raw))
    ar=anchor(request,response,applied)
    # Mutating the caller's old wire array must not alter cached observations.
    request.observations_row_major[3]+=1.
    started=time.perf_counter();answer=live.handle_anchor(ar);info_time=time.perf_counter()-started
    assert answer.success,answer.error
    assert np.array_equal(np.array(answer.applied_target_row_major).reshape(4,4),applied)
    assert answer.information_coordinates==worker.INFORMATION_COORDINATES and answer.information_units==worker.INFORMATION_UNITS
    assert answer.observations==len(obs)
    reference=module('independent_research_information',args.reference_information)
    # Same byte-frozen numerical model, independent reference extractor file;
    # avoid mixing two packages with the same import name in this process.
    expected_info=reference.extract_information(obs,applied,'hardware',manifold=solver.manifold,field=solver.fields['single60'])
    expected_raw_info=reference.extract_information(obs,raw,'hardware',manifold=solver.manifold,field=solver.fields['single60'])
    I=np.array(answer.information_target6_row_major).reshape(6,6)
    relative=float(np.linalg.norm(I-expected_info['information_target6'])/np.linalg.norm(expected_info['information_target6']))
    raw_difference=float(np.linalg.norm(I-expected_raw_info['information_target6'])/np.linalg.norm(I))
    assert relative<1e-12,relative
    assert raw_difference>1e-4,raw_difference
    # The service's successful token is consumed exactly once.
    repeated=live.handle_anchor(ar);assert not repeated.success and 'cache' in repeated.error
    class NoPoseSolver:
        manifold=solver.manifold;fields=solver.fields
        validate_observations=solver.validate_observations
        def process(self,request):raise AssertionError('RAC-only called the pose solver')
    prior_worker=worker.Worker(bridge,NoPoseSolver(),Message,'test_taught_alignment',Message,information.extract_information)
    rq=registration('r/prior');rq.operation='cache_prior';rr=prior_worker.handle(rq)
    assert rr.success,rr.error
    assert rr.solver_seconds==0 and rr.iterations==0 and rr.operation=='cache_prior'
    assert np.array_equal(np.array(rr.estimate_row_major).reshape(4,4),prior)
    bad=anchor(rq,rr,applied);rejected=prior_worker.handle_anchor(bad)
    assert not rejected.success and 'unchanged visual prior' in rejected.error
    good=anchor(rq,rr,prior);answer=prior_worker.handle_anchor(good);assert answer.success,answer.error
    expected_prior=information.extract_information(obs,prior,'hardware',manifold=solver.manifold,field=solver.fields['single60'])
    assert np.allclose(np.array(answer.information_target6_row_major).reshape(6,6),expected_prior['information_target6'],atol=1e-12,rtol=1e-12)
    native_result=solver.process(bridge.request_from_frozen_npz(args.input,'stub'))
    assert native_result['diagnostics']['registration_dof']==6
    assert native_result['diagnostics']['initial_guesses']==1
    assert native_result['diagnostics']['solver_version']==bridge.SOLVER_VERSION
    assert response.registration_dof==6 and response.initial_guesses==1
    assert rr.registration_dof==0 and rr.initial_guesses==0
    # Rank six is accepted; stale five-DOF solvers and impossible ranks are rejected.
    for changed, accept in [({'final_rank':6},True),({'final_rank':7},False),
                            ({'registration_dof':5},False),({'initial_guesses':5},False),
                            ({'solver_version':'old'},False)]:
        fixture=copy.deepcopy(native_result);fixture['request_id']=request.request_id
        fixture['diagnostics'].update(changed)
        try:
            worker.response_values(request,fixture,bridge)
        except ValueError:
            assert not accept,changed
        else:
            assert accept,changed
    # From this point only stubs; no more numerical solves are needed.
    class StubSolver:
        manifold=solver.manifold;fields=solver.fields
        def process(self,request):
            value=copy.deepcopy(native_result);value['request_id']=request['request_id'];return value
    def fresh(clock=None,fn=information.extract_information):
        return worker.Worker(bridge,StubSolver(),Message,'test_taught_alignment',Message,fn,
            clock=clock if clock is not None else time.monotonic)
    checks=['actual_single60_estimate_parity','applied_target_information_parity','raw_target_information_not_reused',
        'caller_mutation_does_not_change_cached_observations','row_major_echo_exact','successful_token_consumed',
        'rac_only_never_calls_pose_solver','rac_only_keeps_exact_visual_prior',
        'rac_only_rejects_changed_target','rac_only_information_at_prior_matches_reference']
    def reject(mutator,term):
        w=fresh();r=registration();s=w.handle(r);assert s.success
        a=anchor(r,s,applied);mutator(a);out=w.handle_anchor(a)
        assert not out.success and term in out.error,out
    for key,value,term in [('registration_request_id','r/old','identity'),('observation_token','oldtoken','token'),
        ('run_id','wrong','run_id'),('model_id','wrong','model_id'),
        ('base_frame_id','wrong','base_frame_id'),('coordinate_convention','wrong','coordinate_convention'),
        ('target_definition','wrong','target_definition'),('units','mm_deg','units')]:
        reject(lambda a,k=key,v=value:setattr(a,k,v),term);checks.append('reject_'+key)
    reject(lambda a:setattr(a,'applied_target_row_major',[0.]*16),'homogeneous');checks.append('reject_bad_applied_transform')
    reject(lambda a:setattr(a,'applied_target_row_major',[float('nan')]*16),'nonfinite');checks.append('reject_nonfinite_applied_transform')
    w=fresh();r1=registration();s1=w.handle(r1);r2=registration('r/new');s2=w.handle(r2)
    assert s1.success and s2.success
    assert not w.handle_anchor(anchor(r1,s1,applied)).success;checks.append('new_registration_invalidates_old_cache')
    duplicate=w.handle(r2);assert not duplicate.success and 'stale' in duplicate.error;checks.append('reject_duplicate_registration_id')
    clock=Clock();w=fresh(clock);rr=registration();rs=w.handle(rr);clock.value=31.
    result=w.handle_anchor(anchor(rr,rs,applied));assert not result.success and 'timeout' in result.error;checks.append('reject_full_chain_timeout_before_information')
    clock=Clock()
    def late_info(*a,**kw):
        result=information.extract_information(*a,**kw);clock.value=31.;return result
    w=fresh(clock,late_info);rr=registration();rs=w.handle(rr);result=w.handle_anchor(anchor(rr,rs,applied))
    assert not result.success and 'late result' in result.error;checks.append('reject_late_information_result')
    w=fresh();w.lock.acquire()
    try:
        assert not w.handle(registration()).success
        assert not w.handle_anchor(ar).success
    finally:w.lock.release()
    checks.append('busy_register_and_evaluate_rejected')
    # Check Python 3.8 syntax without claiming the absent 3.8 SciPy runtime.
    for path in list(RUNTIME.rglob('*.py'))+[PKG/'scripts/contact_field_worker.py']:
        ast.parse(path.read_text(),feature_version=(3,8))
    checks.append('python38_syntax')
    # This portable tree intentionally contains no evaluation input or references
    # to the original workstation source roots in executable Python modules.
    for path in RUNTIME.rglob('*.py'):
        text=path.read_text()
        assert '/home/lrb-galbot/' not in text,path
    checks.append('no_workstation_absolute_paths_in_runtime')
    out=dict(passed=True,checks=checks,observations=len(obs),initialization_seconds=init_time,
        registration_call_seconds=solve_time,information_call_seconds=info_time,
        max_abs_estimate_difference=estimate_error,relative_information_difference=relative,
        relative_information_difference_from_wrong_raw_target=raw_difference,
        source_input=str(args.input),reference_raw_estimate=str(args.expected_estimate),
        reference_information_implementation=str(args.reference_information),
        actual_numeric_solves=2,target_truth_reads=0,robot_commands=0,ROS_started=False,
        numerical_python=sys.version,code_scope='Python worker services and self-contained runtime')
    args.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))


if __name__=='__main__':main()
