"""Freeze the production sources and archived inputs before a paper benchmark."""
import argparse
import io
import json
import shutil
import subprocess
import tarfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]


def archive(repository, revision, paths, destination):
    commit = subprocess.check_output(['git','rev-parse',revision or 'HEAD'],cwd=repository,text=True).strip()
    if revision is None:
        destination.mkdir()
        for name in paths:
            source, target = repository/name, destination/name
            target.parent.mkdir(parents=True, exist_ok=True)
            if source.is_dir():
                shutil.copytree(source, target)
            else:
                shutil.copy2(source, target)
        return dict(commit=commit, input_source='local working tree')
    payload = subprocess.check_output(['git','archive',commit,'--',*paths],cwd=repository)
    destination.mkdir()
    with tarfile.open(fileobj=io.BytesIO(payload)) as stream:
        # Members are from explicitly selected tracked repository paths.
        for member in stream.getmembers():
            path = Path(member.name)
            if path.is_absolute() or '..' in path.parts or member.issym() or member.islnk():
                raise ValueError(f'Unsafe archive member: {member.name}')
        stream.extractall(destination)
    return dict(commit=commit)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-root',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--source-revision',default='HEAD')
    parser.add_argument('--data-revision',help='Use a committed dataset; otherwise snapshot the local data files')
    parser.add_argument('--runtime-root',help='Snapshot path as seen inside the build/run container')
    parser.add_argument('--cpu',type=int,default=6)
    parser.add_argument('--sibling',type=int,default=14)
    args=parser.parse_args()
    output=args.output.resolve()
    output.mkdir(parents=True,exist_ok=False)
    source=archive(REPO,args.source_revision,['src/space_assembly_estimation','src/space_assembly_common'],output/'source')
    data=archive(args.data_root.resolve(),args.data_revision,
                 ['hardware/registration/lotus/inputs.npz','hardware/registration/lotus/evaluation.npz',
                  'hardware/registration/lotus/model'],output/'data')
    # Numerical models follow the selected dataset, not the robot repository's bundled default.
    model=output/'source/src/space_assembly_estimation/lib/contact_field_models/lotus'
    shutil.rmtree(model)
    (model/'models').mkdir(parents=True)
    for path in (output/'data/hardware/registration/lotus/model').iterdir():
        shutil.copy2(path,model if path.name=='model_manifest.json' else model/'models')
    shutil.copytree(output/'source',output/'benchmark_source')
    for name in ['CMakeLists.txt','benchmark_registration.cpp','prepare_controls.py','summarize_results.py','controls.patch']:
        shutil.copy2(HERE/name,output/name)
    subprocess.run(['git','apply','-p2','--directory=benchmark_source',str(output/'controls.patch')],cwd=output,check=True)
    (output/'snapshot.json').write_text(json.dumps({'space_assembly_real':source,'PCF-Compliant-Docking-Data':data},indent=2)+'\n')
    runtime_root=args.runtime_root or str(output)
    methods=['symmetric_cmr_nearest_group','pcf','cmr_mean','pcf_min_cost','poses_only','pca_matched','zero_gradient']
    for name,indices,repeats,formal in [('pilot',[0,29,59],1,False),('accuracy',list(range(60)),1,False),
                                      ('timing',[i for i in range(60) if i//12 in [0,2,4]],3,True)]:
        plan=dict(cpu=args.cpu,sibling=args.sibling,indices=indices,repeats=repeats,formal=formal,methods=methods,
                  controls_root=runtime_root+'/controls')
        (output/(name+'_plan.json')).write_text(json.dumps(plan,indent=2)+'\n')
    print(output)


if __name__=='__main__': main()
