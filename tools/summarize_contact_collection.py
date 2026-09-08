#!/usr/bin/env python3
"""Summarize recorded collection quality; never controls the robot."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import median
import xmlrpc.client

AXES=['xi_x','xi_y','xi_z','xi_rx','xi_ry','xi_rz']

def summarize(run):
    with (run/'offline_contact_samples.csv').open() as f:
        rows=list(csv.DictReader(f))
    with (run/'offline_data.csv').open() as f:
        poses=list(csv.DictReader(f))
    if len(rows)!=len(poses): raise ValueError('Detail and manifold row counts differ')
    seen=set();groups={}
    for i,(row,pose) in enumerate(zip(rows,poses)):
        if int(row['index'])!=i or int(pose['index'])!=i: raise ValueError('Nonmatching indices')
        key=tuple(int(row[k]) for k in ['source_sec','source_nsec','source_frame_number'])
        if key in seen: raise ValueError('Duplicate contact source identity')
        seen.add(key)
        if not all(math.isfinite(float(row[k])) for k in AXES+['force_norm','fx','fy','fz','nx','ny','nz']):
            raise ValueError('Nonfinite accepted sample')
        if any(abs(float(row[k])-float(pose[k]))>1e-8 for k in AXES):
            raise ValueError('Detail and manifold poses differ')
        groups.setdefault(int(row['episode']),[]).append(row)
    report=[]
    for episode,part in sorted(groups.items()):
        times=[int(x['source_sec'])+int(x['source_nsec'])*1e-9 for x in part]
        gaps=[b-a for a,b in zip(times,times[1:])]
        forces=[float(x['force_norm']) for x in part]
        item=dict(episode=episode,accepted_points=len(part),source_span_s=max(times)-min(times),
                  force_min_N=min(forces),force_median_N=median(forces),force_max_N=max(forces),
                  accepted_gap_over_0p1s=sum(x>.1 for x in gaps),nonincreasing_source_steps=sum(x<=0 for x in gaps))
        for k in AXES:
            v=[float(x[k]) for x in part]
            scale=1000 if k in AXES[:3] else 180/math.pi
            item[k+('_span_mm' if k in AXES[:3] else '_span_deg')]=(max(v)-min(v))*scale
        report.append(item)
    snapshot=run/'loaded_parameters.xml'
    config=None
    if snapshot.exists():config=xmlrpc.client.loads(snapshot.read_bytes())[0][0]
    output={'accepted_points':len(rows),'episodes_with_samples':len(groups),
            'loaded_configuration_available':config is not None,
            'interpretation':'xi spans are SE3-log component ranges, not physical xyz/Euler coverage; accepted sample gaps are not proven contact losses',
            'per_episode':report}
    (run/'collection_quality.json').write_text(json.dumps(output,ensure_ascii=False,indent=2)+'\n')
    if report:
        with (run/'collection_quality.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(report[0]));writer.writeheader();writer.writerows(report)
    return output

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('run',type=Path)
    args=parser.parse_args();print(json.dumps(summarize(args.run),ensure_ascii=False,indent=2))
