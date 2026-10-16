"""Score the current C++ replay after solving, and package the paper evidence."""
from pathlib import Path
import csv
import hashlib
import json
import os
import statistics as stats
from collections import defaultdict
from datetime import datetime, timezone
for key in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','BLIS_NUM_THREADS']:
    os.environ[key]='1'
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parent
METHODS=['symmetric_cmr_nearest_group','pcf','cmr_mean','pcf_min_cost','poses_only','pca_matched','zero_gradient']


def write_csv(path,rows):
    with path.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader();writer.writerows(rows)


def dump(path,value):
    path.write_text(json.dumps(value,indent=2)+'\n')


def score(row,truth):
    index=row['index']
    target=np.array(row['estimate_row_major'],dtype=float).reshape(4,4)
    assert np.isfinite(target).all()
    assert np.max(abs(target[3]-[0,0,0,1]))<1e-9
    assert np.max(abs(target[:3,:3].T@target[:3,:3]-np.eye(3)))<1e-8
    assert abs(np.linalg.det(target[:3,:3])-1)<1e-8
    error=np.linalg.solve(truth[index],target)
    pos=float(np.linalg.norm(error[:3,3])*1000)
    angle=float(np.rad2deg(Rotation.from_matrix(error[:3,:3]).magnitude()))
    return dict(index=index,round=index//12+1,case=f'B{index%12+1:02}',
                input=f'round{index//12+1:02}/B{index%12+1:02}',method=row['method'],
                observations=row['observations'],position_mm=pos,rotation_deg=angle,
                x_mm=float(error[0,3]*1000),y_mm=float(error[1,3]*1000),z_mm=float(error[2,3]*1000),
                within_05=int(pos<=.5 and angle<=.5),iterations=row['iterations'],
                estimate_row_major=json.dumps(target.reshape(-1).tolist()))


def main():
    accuracy=json.loads((ROOT/'accuracy.json').read_text())
    assert accuracy['status']=='completed'
    assert len(accuracy['records'])==60*7
    with np.load(ROOT/'data/registration/data/hardware/evaluation.npz',allow_pickle=False) as archive:
        truth=archive['truth']
        old={k:archive[k] for k in ['pcf','cmr']}
    rows=[];per_start=[]
    for source in accuracy['records']:
        row=score(source,truth)
        rows.append(row)
        if source['method']=='cmr_mean':
            rows.append(score(dict(source,method='cmr_min_cost',estimate_row_major=source['cmr_min_cost_estimate']),truth))
        for child in source['per_start']:
            scored=score(dict(source,**{k:child[k] for k in ['estimate_row_major','iterations']}),truth)
            scored.update(start=child['start'],final_cost=child['cost'],diagnostic_solver_seconds=child['solver_seconds'])
            per_start.append(scored)
    assert len({(r['index'],r['method']) for r in rows})==480
    assert len(per_start)==960
    groups={method:[r for r in rows if r['method']==method] for method in METHODS+['cmr_min_cost']}
    assert all(len(v)==60 for v in groups.values())
    selected=min(['cmr_mean','cmr_min_cost'],key=lambda key:stats.mean(r['position_mm'] for r in groups[key]))
    summary=[]
    for method,items in groups.items():
        result=dict(method=method,n=len(items),within_05=sum(r['within_05'] for r in items))
        for metric in ['position_mm','rotation_deg']:
            values=[r[metric] for r in items]
            result.update({metric+'_mean':stats.mean(values),metric+'_median':stats.median(values),
                           metric+'_p95':float(np.percentile(values,95)),metric+'_max':max(values)})
        summary.append(result)
    package=ROOT/'package'
    package.mkdir(exist_ok=True)
    write_csv(package/'per_input.csv',rows)
    write_csv(package/'per_start.csv',per_start)
    write_csv(package/'summary.csv',summary)
    # This selection follows the original paper's table rule; within-input
    # PCF/CMR candidate selection above never uses truth.
    dump(ROOT/'accuracy_summary.json',dict(selected_cmr_aggregation=selected,summary=summary))
    plan=json.loads((ROOT/'timing_plan.json').read_text())
    plan['methods'][2]=selected
    dump(ROOT/'timing_plan.json',plan)
    print(json.dumps(dict(selected_cmr_aggregation=selected,means={r['method']:[round(r['position_mm_mean'],3),round(r['rotation_deg_mean'],3)] for r in summary}),indent=2))
    if not (ROOT/'timing.json').exists(): return
    timed=json.loads((ROOT/'timing.json').read_text())
    assert timed['status']=='completed'
    assert len(timed['records'])==36*3*7
    assert timed['plan']['methods']==plan['methods']
    by_input={(r['index'],r['method']):r for r in rows}
    times=[];diagnostics=[];grouped=defaultdict(list)
    maximum=0.
    for source in timed['records']:
        row=score(source,truth)
        reference=by_input[(row['index'],row['method'])]
        difference=float(np.max(abs(np.array(source['estimate_row_major'])-np.array(json.loads(reference['estimate_row_major'])))))
        # Check repeat determinism against this new C++ replay, not historical outputs.
        assert difference<1e-10,(row['input'],row['method'],difference)
        assert row['iterations']==reference['iterations']
        maximum=max(maximum,difference)
        row.update(domain='hardware',repeat=source['repeat'],method_order=source['method_order'],
                   solver_seconds=source['solver_seconds'],replay_max_abs=difference)
        times.append(row)
        grouped[(row['method'],row['index'])].append(row['solver_seconds'])
        diagnostics.append({k:source[k] for k in ['index','method','repeat','process_cpu_seconds','cpu_to_wall_ratio',
                                                 'other_busy_cores','sibling_busy_fraction','process_threads']})
    assert all(len(v)==3 for v in grouped.values()) and len(grouped)==36*7
    spreads=[(max(v)-min(v))/stats.median(v) for v in grouped.values()]
    assert all(row['process_threads']==1 for row in diagnostics)
    windows=timed['load_windows']
    assert sum(w['calls'] for w in windows)==len(times)
    assert abs(sum(w['measured_seconds'] for w in windows)-sum(r['solver_seconds'] for r in times))<1e-8
    assert windows and all(w['cpu_to_wall_ratio']>=.95 and w['other_busy_cores']<1
                           for w in windows if w['enforced'])
    write_csv(package/'timing_load_windows.csv',windows)
    time_summary=[]
    for method in plan['methods']:
        values=[stats.median(v) for (name,_),v in grouped.items() if name==method]
        assert len(values)==36
        time_summary.append(dict(method=method,inputs=36,repeats=3,mean_seconds=stats.mean(values),
                                 median_seconds=stats.median(values),p95_seconds=float(np.percentile(values,95))))
    write_csv(package/'timing.csv',times)
    write_csv(package/'timing_summary.csv',time_summary)
    write_csv(package/'timing_diagnostics.csv',diagnostics)
    previous_differences={method:max(float(np.max(abs(np.array(json.loads(row['estimate_row_major'])).reshape(4,4)-
                          old[key][row['index']]))) for row in groups[method])
                          for method,key in [('pcf','pcf'),('symmetric_cmr_nearest_group','cmr')]}
    dump(package/'verification.json',dict(status='passed',accuracy_rows=480,timing_rows=756,
         primitive_accuracy_solver_calls=60*21,primitive_timing_solver_calls=36*3*21,
         per_start_accuracy_records=960,max_repeat_matrix_difference=maximum,
         comparison_with_historical_main_estimates_diagnostic_only=previous_differences,
         sustained_load_windows=len(windows),
         maximum_sustained_other_busy_cores=max(w['other_busy_cores'] for w in windows if w['enforced']),
         minimum_sustained_cpu_to_wall_ratio=min(w['cpu_to_wall_ratio'] for w in windows if w['enforced']),
         maximum_other_busy_cores=max(d['other_busy_cores'] for d in diagnostics),
         maximum_sibling_busy_fraction=max(d['sibling_busy_fraction'] for d in diagnostics),
         minimum_cpu_to_wall_ratio=min(d['cpu_to_wall_ratio'] for d in diagnostics),
         repeat_relative_spread_median=stats.median(spreads),
         repeat_relative_spread_p95=float(np.percentile(spreads,95)),
         repeat_relative_spread_max=max(spreads),
         control_validation=(json.loads((ROOT/'validation.json').read_text()) if (ROOT/'validation.json').exists() else None)))
    print(json.dumps(time_summary,indent=2))


if __name__=='__main__': main()
