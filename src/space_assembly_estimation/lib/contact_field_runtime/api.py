"""Portable frozen hardware single60 solve; no evaluation or alternate models."""
from pathlib import Path
from functools import lru_cache
import hashlib,json,sys,time
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from contact_field_registration import ContactField,estimate
from contact_field_registration.model import fit_single_all
from space_assembly.estimator.manifold import ContactManifold
K=60
REGISTRATION_DOF=6
SOLVER_VERSION="pcf_se3_single60_v1"
INITIAL_GUESSES=1


class SingleField(ContactField):
    """Exactly the frozen K60 query, retaining canonical neighbor order."""
    def query(self,x):
        x=np.atleast_2d(np.asarray(x,float))
        distances,members=self.local.tree.query(x,k=self.local.knn_neighbors)
        out=dict(center=x.copy(),single_offset=np.full(len(x),np.nan),
            single_slope=np.full((len(x),5),np.nan),single_valid=np.zeros(len(x),bool),
            two_sheet_used=np.zeros(len(x),bool),
            neighborhood_radius=distances.max(1),neighbors=members)
        for i,(query,original_ids) in enumerate(zip(x,members)):
            ids=original_ids[self.local.canonical_order(original_ids)]
            good=self.local.usable[ids]
            if good.any():
                coef=fit_single_all(self.local.x[ids],self.local.y[ids],self.local.gradient[ids][good],query)
                out['single_valid'][i]=True
                out['single_offset'][i]=coef[0]
                out['single_slope'][i]=coef[1:]
        return out


def verify_model_files():
    manifest=json.loads((HERE/'model_manifest.json').read_text())
    if manifest['model_id']!='hardware_20260909_wrench_single60_frozen':
        raise RuntimeError('Frozen model manifest identity mismatch')
    for rel,expected in manifest['artifact_digests'].items():
        path=HERE/rel
        if path.resolve().parent!= (HERE/'models').resolve():raise RuntimeError('Invalid model artifact path')
        if hashlib.sha256(path.read_bytes()).hexdigest()!=expected:raise RuntimeError('Frozen model content mismatch: '+rel)


@lru_cache(maxsize=1)
def resources(domain):
    if domain!='hardware':raise ValueError('Only hardware frozen model is installed')
    started=time.perf_counter();verify_model_files()
    model_dir=HERE/'models';manifold=ContactManifold.load(model_dir/'manifold.npz')
    manifold.tree
    field=SingleField(model_dir,knn_neighbors=K)
    if field.local.knn_neighbors!=K:raise RuntimeError('K60 required')
    if not np.array_equal(field.reference_pose,manifold.reference_pose) or not np.array_equal(field.feature_scale,manifold.feature_scale):
        raise RuntimeError('Model chart mismatch')
    q=manifold.normalized_features_from_transforms(manifold.transforms)
    if not np.allclose(q[:,[0,1,3,4,5]],field.local.x,atol=1e-12,rtol=0) or not np.allclose(q[:,2],field.local.y,atol=1e-12,rtol=0):
        raise RuntimeError('Offline input/model position mismatch')
    metadata=dict(domain=domain,offline_points=len(manifold.transforms),
        model_directory=str(model_dir),manifold=str(model_dir/'manifold.npz'),
        preparation_seconds=time.perf_counter()-started,runtime_query_k=K,original_model_query_k=200)
    return manifold,dict(single60=field),metadata


def solve(method,observations,prior,manifold,fields):
    if method!='single60':raise ValueError('Only fixed single60 is deployed')
    return estimate(observations,prior,manifold,fields['single60'],mode='single',iterations=20,support_mode='all',optimize_axial=True)
