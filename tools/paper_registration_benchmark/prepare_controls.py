"""Prepare offline ablation fields and eight shared starts; no truth is read."""
from pathlib import Path
import os
for name in ['OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'BLIS_NUM_THREADS']:
    os.environ[name] = '1'
import json
import shutil
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.distance import cdist
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
def starts(prior, count, sigma_mm, sigma_deg, seed):
    """Original shared-start protocol, including the SE(3) exponential."""
    rng = np.random.default_rng(seed)
    delta = np.zeros((count,6))
    delta[1:,:3] = rng.normal(0.,sigma_mm/1000.,size=(count-1,3))
    delta[1:,3:] = rng.normal(0.,np.deg2rad(sigma_deg),size=(count-1,3))
    v,w = delta[:,:3],delta[:,3:]
    theta = np.linalg.norm(w,axis=1);t2=theta**2;small=theta<1e-5
    denominator=np.where(small,1,t2)
    a=np.where(small,.5-t2/24+t2*t2/720,(1-np.cos(theta))/denominator)
    b=np.where(small,1/6-t2/120+t2*t2/5040,(theta-np.sin(theta))/(np.where(small,1,theta)*denominator))
    transforms=np.tile(np.eye(4),(count,1,1))
    transforms[:,:3,:3]=Rotation.from_rotvec(w).as_matrix()
    transforms[:,:3,3]=v+a[:,None]*np.cross(w,v)+b[:,None]*np.cross(w,np.cross(w,v))
    return prior[None]@transforms


def main():
    base = ROOT / 'source/src/space_assembly_estimation/lib/contact_field_models/lotus'
    with np.load(base/'models/local_field.npz', allow_pickle=False) as archive:
        local = {k: archive[k] for k in archive.files}
    with np.load(base/'models/smooth_field.npz', allow_pickle=False) as archive:
        smooth = {k: archive[k] for k in archive.files}
    x, y = local['x'], local['height']
    n, centers, width = len(x), smooth['centers'], float(smooth['width'])
    ridge, alpha = float(smooth['ridge']), float(smooth['alpha'])
    assert ridge == 1.0 and width == 4.0 and alpha == .1
    axes = [0, 1, 3, 4, 5]
    physical = local['normal'].copy()
    physical *= np.where(physical[:, 2] < 0, -1., 1.)[:, None]
    mask = local['usable']
    gradient = np.zeros_like(x)
    gradient[mask] = -physical[mask][:, axes] / physical[mask, 2, None]
    q = np.empty((n, 6))
    q[:, axes], q[:, 2] = x, y
    tree = cKDTree(q)
    normal = np.empty_like(q)
    for first in range(0, n, 1024):
        ids = tree.query(q[first:first+1024], k=60)[1]
        patch = q[ids]
        centered = patch - patch.mean(1)[:, None]
        normal[first:first+len(ids)] = np.linalg.eigh(
            np.einsum('nki,nkj->nij', centered, centered)/59)[1][:, :, 0]
    normal *= np.where(normal[:, 2] < 0, -1., 1.)[:, None]
    pca_good = np.isfinite(normal).all(1) & (abs(normal[:, 2]) >= .1)
    matched = mask & pca_good
    pca_gradient = np.zeros_like(x)
    pca_gradient[matched] = -normal[matched][:, axes] / normal[matched, 2, None]
    assert (int(mask.sum()), int(pca_good.sum()), int(matched.sum())) == (10577, 15518, 8769)
    size = 6 + len(centers)
    H = np.zeros((size, size)); rhs = np.zeros(size)
    derivatives = {key: [np.zeros_like(H), np.zeros(size)] for key in ['physical', 'pca_matched']}
    for first in range(0, n, 2048):
        xx, yy = x[first:first+2048], y[first:first+2048]
        squared = cdist(xx, centers, 'sqeuclidean')
        t = squared / width**2
        phi = np.c_[np.ones(len(xx)), xx, .5*t*np.log(np.maximum(t, 1e-30))]
        H += phi.T @ phi
        rhs += phi.T @ yy
        for key, valid, slopes in [('physical',mask,gradient),('pca_matched',matched,pca_gradient)]:
            keep = valid[first:first+len(xx)]
            points = xx[keep]
            factor = (np.log(np.maximum(t[keep], 1e-30)) + 1) / width**2
            for axis in range(5):
                J = np.zeros((len(points), size)); J[:, axis+1] = 1.
                J[:, 6:] = (points[:, axis, None] - centers[None, :, axis])*factor
                derivatives[key][0] += J.T @ J
                derivatives[key][1] += J.T @ slopes[first:first+len(xx)][keep, axis]
    penalty = np.diag(np.r_[np.repeat(1e-8, 6), np.repeat(ridge, len(centers))])
    hp, rp = derivatives['physical']
    physical_hessian = H + penalty + alpha*n/int(mask.sum())*hp
    physical_coef = np.linalg.solve(physical_hessian, rhs + alpha*n/int(mask.sum())*rp)
    reconstruction = float(np.max(np.abs(physical_coef - smooth['coef'])))
    assert reconstruction < 1e-7, reconstruction
    matrices = {
        'poses_only': (H + penalty, rhs),
        'pca_matched': (H + penalty + alpha*n/int(matched.sum())*derivatives['pca_matched'][0],
                        rhs + alpha*n/int(matched.sum())*derivatives['pca_matched'][1]),
        'zero_gradient': (physical_hessian, rhs),
    }
    output = ROOT/'controls'
    output.mkdir(exist_ok=False)
    report = dict(offline_points=n, physical_eligible=int(mask.sum()), pca_eligible=int(pca_good.sum()),
                  matched_eligible=int(matched.sum()), ridge=ridge, width=width, global_weight=alpha,
                  local_weight=float(local['alpha']), physical_coefficient_reconstruction_max_abs=reconstruction,
                  training_inputs='current hardware offline model only; no online inputs or truth', methods={})
    for name, (matrix, right) in matrices.items():
        directory = output/name
        shutil.copytree(base, directory)
        coef = np.linalg.solve(matrix, right)
        new_local = local.copy()
        if name == 'pca_matched':
            new_local.update(normal=normal, usable=matched)
        elif name == 'poses_only':
            new_local.update(normal=np.zeros_like(physical), usable=np.zeros(n,dtype=bool))
        # Zero-gradient retains normal keys and masks; C++ only zeros slope targets.
        # Poses-only uses an explicit full-rank unregularized local least-squares branch.
        new_smooth = dict(smooth, coef=coef, n_derivatives=np.array(0 if name=='poses_only' else int(
            matched.sum() if name=='pca_matched' else mask.sum()), dtype=np.int64))
        np.savez_compressed(directory/'models/local_field.npz', **new_local)
        np.savez_compressed(directory/'models/smooth_field.npz', **new_smooth)
        manifest = json.loads((directory/'model_manifest.json').read_text())
        manifest.update(model_id=f'hardware_current_cpp_{name}', ablation=name)
        (directory/'model_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
        report['methods'][name] = dict(relative_equation_residual=float(np.linalg.norm(matrix@coef-right)/np.linalg.norm(right)))
    with np.load(ROOT/'data/hardware/registration/lotus/inputs.npz',allow_pickle=False) as inputs:
        assert [str(x) for x in inputs['id']] == [f'round{r:02}/B{c:02}' for r in range(1,6) for c in range(1,13)]
        initial = np.stack([starts(prior,8,3.,1.,[20261011,2,i]) for i,prior in enumerate(inputs['prior'])])
        assert np.array_equal(initial[:,0],inputs['prior'])
    np.savez_compressed(output/'starts.npz',starts=initial)
    (output/'training.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__ == '__main__':
    main()
