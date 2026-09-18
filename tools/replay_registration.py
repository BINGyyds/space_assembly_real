#!/usr/bin/env python3
"""Paired single-start six-DOF K60 replay of saved hardware observations.

No ROS or robot connection. Model preparation is excluded from solver time.
Saved alignment decodes the historical lambda_fm log and scores raw estimates;
neither solver accepts the scoring target. No capture/execution clipping.
"""
import os
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','BLIS_NUM_THREADS'):
    os.environ[key]='1'
import argparse,csv,json,sys,time
from pathlib import Path
sys.dont_write_bytecode=True
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/space_assembly_estimation/lib/contact_field_runtime'))
import numpy as np
import bridge
from space_assembly.estimator.registration import estimate_socket_pose_symmetric_cmr,LocalNormalRegistrationConfig
from run_target_matrix import read_flat_yaml
from interface_metrics import aligned_target,pose_errors


def load_input(run,solver):
    md=read_flat_yaml(run/'online_contact_points_metadata.yaml')
    if (md.get('coordinate')!='lambda_fm' or md.get('coordinate_convention')!='taught_alignment_is_identity'
            or md.get('registration_model_id')!=bridge.MODEL_ID):
        raise ValueError('Saved frame/model convention does not match the frozen hardware model')
    target=bridge.check_se3(aligned_target(run),'scoring target')
    with (run/'registration_used_observations.csv').open() as stream:
        reader=csv.DictReader(stream)
        if reader.fieldnames!=['index','xi_x','xi_y','xi_z','xi_rx','xi_ry','xi_rz']:
            raise ValueError('Unexpected selected-observation CSV schema')
        values=np.array([[float(row[k]) for k in reader.fieldnames[1:]] for row in reader])
    obs=np.array([target@solver.SE3.exp_se3(x) for x in values])
    if len(obs)!=md.get('registration_selected_observations'):
        raise ValueError('Saved selected sample count mismatch')
    prior=bridge.check_se3(np.array(md['registration_prior_base_target_row_major']).reshape(4,4),'prior')
    request={**bridge.CONTRACT,'request_id':'replay','observations_base_male':obs,'prior_base_target':prior}
    solver.validate_observations(request)  # Same input gate for both methods.
    return obs,prior,target


def solve(method,obs,prior,solver):
    if method=='pcf':
        return solver.api.solve('single60',obs,prior,solver.manifold,solver.fields)
    result=estimate_socket_pose_symmetric_cmr(obs,prior,solver.manifold,
        config=LocalNormalRegistrationConfig(knn_neighbors=60,iterations=100),optimize_axial=True)
    return result.base_t_socket,result.history


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--runs',type=Path,nargs='+',required=True)
    p.add_argument('--output',type=Path,required=True,help='New paired-results CSV; existing files are not overwritten')
    a=p.parse_args()
    if a.output.exists():p.error('Output already exists')
    if len({r.resolve() for r in a.runs})!=len(a.runs):p.error('Duplicate runs')
    solver=bridge.FrozenHardwareRegistration()
    rows=[];warmed=False
    for index,run in enumerate(a.runs):
        common=dict(run_directory=str(run.resolve()),model_id=bridge.MODEL_ID,registration_dof=6,K=60,initial_guesses=1)
        try:
            obs,prior,target=load_input(run,solver)
            if not warmed:
                for method in ('symmetric_cmr','pcf'):solve(method,obs[:100],prior,solver)
                warmed=True
        except Exception as exc:
            for method in ('symmetric_cmr','pcf'):
                rows.append(dict(common,method=method,status='input_failed',error=str(exc)))
            continue
        order=('symmetric_cmr','pcf') if index%2==0 else ('pcf','symmetric_cmr')
        for method in order:
            row=dict(common,method=method,observations=len(obs),solver_version=bridge.SOLVER_VERSION if method=='pcf' else 'symmetric_cmr_se3_single_v1')
            try:
                start=time.perf_counter();estimate,history=solve(method,obs,prior,solver);seconds=time.perf_counter()-start
                bridge.check_se3(estimate,'raw estimate')
                row.update(status='ok',solver_seconds=seconds,iterations=len(history),
                    estimate_row_major=json.dumps(estimate.reshape(-1).tolist()),**pose_errors(estimate,target))
            except Exception as exc:row.update(status='solver_failed',error=str(exc))
            rows.append(row)
            print(run.name,method,row['status'],row.get('position_mm'),row.get('rotation_deg'),flush=True)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with a.output.open('x',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader();writer.writerows(rows)
    return int(any(r['status']!='ok' for r in rows))

if __name__=='__main__':raise SystemExit(main())
