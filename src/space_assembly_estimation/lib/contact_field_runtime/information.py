"""Frozen single60 geometric Gauss--Newton information; never a covariance.

Target columns use a local RIGHT SE(3) perturbation with SI translation (m)
and rotation (rad), ordered [x,y,z,rx,ry,rz]. The local K60 model, blend weight,
and Huber IRLS weights are frozen at the supplied registration estimate.
No target truth, controller trajectory, or accuracy metric is accepted.
"""
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import importlib.util,sys
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from space_assembly.common.se3_lie import SE3LieGroup
from space_assembly.estimator.registration import _normalized_observation_features
L=SE3LieGroup()
FIVE=np.array([0,1,3,4,5])
TARGET_STEPS=np.array([1e-5,1e-5,1e-5,1e-4,1e-4,1e-4])


@lru_cache(maxsize=1)
def resources(domain):
    if domain!='hardware':raise ValueError('Only the frozen hardware installation is deployed')
    spec=importlib.util.spec_from_file_location('capture_information_local_api',HERE/'api.py')
    api=importlib.util.module_from_spec(spec);spec.loader.exec_module(api)
    manifold,fields,metadata=api.resources('hardware')
    return manifold,fields['single60'],metadata


def _check_pose(T):
    a=np.asarray(T,float)
    if a.shape!=(4,4) or not np.isfinite(a).all():raise ValueError('Finite 4x4 pose required')
    if not np.allclose(a[3],[0,0,0,1],atol=1e-10,rtol=0):raise ValueError('Invalid homogeneous row')
    if not np.allclose(a[:3,:3].T@a[:3,:3],np.eye(3),atol=1e-8,rtol=0) or np.linalg.det(a[:3,:3])<0:
        raise ValueError('Proper orthonormal rotation required')
    return a


@dataclass
class FrozenResidualModel:
    observations: np.ndarray
    target: np.ndarray
    manifold: object
    field: object
    local: dict
    normalized_features: np.ndarray
    residual: np.ndarray
    gradient: np.ndarray
    weights: np.ndarray
    support: dict

    def evaluate(self,target):
        """Re-evaluate frozen local planes + original fixed H at trial target.

        No neighbor reselection, plane refitting, H re-training, or weight
        recomputation. This is the local model whose GN matrix is extracted.
        """
        q=_normalized_observation_features(_check_pose(target),self.observations,self.manifold)
        height,gradient,valid=self.field.evaluate_fixed(self.local,q[:,FIVE],mode='single')
        residual=q[:,2]-height
        if not np.all(valid & np.isfinite(residual)):raise ValueError('Nonfinite frozen residual')
        return residual


def freeze_residual_model(observations_B_M,estimate_B_F,domain='sim',*,manifold=None,field=None):
    target=_check_pose(estimate_B_F).copy();obs=np.asarray(observations_B_M,float)
    if obs.ndim!=3 or obs.shape[1:]!=(4,4) or not np.isfinite(obs).all():
        raise ValueError('Finite Nx4x4 observations required')
    if not np.allclose(obs[:,3,:],np.array([0.,0.,0.,1.]),atol=1e-10,rtol=0):
        raise ValueError('Invalid observation homogeneous rows')
    rotations=obs[:,:3,:3]
    if not np.allclose(np.swapaxes(rotations,1,2)@rotations,np.eye(3),atol=1e-8,rtol=0) or np.any(np.linalg.det(rotations)<0):
        raise ValueError('Proper observation rotations required')
    if len(obs)<20:raise ValueError('single60 all-observation contract requires at least 20 observations')
    if (manifold is None)!=(field is None):raise ValueError('Supply both manifold and single60 field or neither')
    if manifold is None:manifold,field,_=resources(domain)
    if field.local.knn_neighbors!=60:raise ValueError('Frozen physical single60 requires K60')
    if not np.array_equal(field.feature_scale,manifold.feature_scale) or not np.array_equal(field.reference_pose,manifold.reference_pose):
        raise ValueError('Field/manifold chart mismatch')
    q=_normalized_observation_features(target,obs,manifold)
    local=field.query(q[:,FIVE])
    if 'single_valid' not in local or 'single_slope' not in local:
        raise ValueError('single60 local-plane query required')
    height,gradient,valid=field.evaluate_fixed(local,q[:,FIVE],mode='single')
    residual=q[:,2]-height
    valid=valid&np.isfinite(residual)&np.isfinite(gradient).all(1)
    if not np.all(valid):raise ValueError('All-observation contract refuses invalid residuals')
    weights=np.minimum(1.,.1/np.maximum(abs(residual),1e-12));weights/=weights.sum()
    radius=np.asarray(local['neighborhood_radius'])
    eligible=np.sum(field.local.usable[np.asarray(local['neighbors'])],axis=1)
    support=dict(observations=len(obs),all_observations_retained=True,runtime_query_K=60,
        local_single_valid_count=int(np.sum(local['single_valid'])),
        H_only_fallback_count=int(np.sum(~local['single_valid'])),
        eligible_normals_per_neighborhood_min=int(eligible.min()),
        eligible_normals_per_neighborhood_median=float(np.median(eligible)),
        neighborhood_radius_max=float(radius.max()),neighborhood_radius_median=float(np.median(radius)),
        fraction_radius_above_1_5=float(np.mean(radius>1.5)),
        radius_1_5_is_diagnostic_only=True,solver_support_mode='all',
        huber_transition_standardized_height=.1,blend_lambda=float(field.weight),
        weight_effective_count=float(1./np.sum(weights**2)),
        normalized_residual_rms=float(np.sqrt(np.mean(residual**2))),
        reliability_certified=False,covariance_interpretation=False)
    return FrozenResidualModel(obs.copy(),target,manifold,field,local,q,residual,gradient,weights,support)


def extract_information(observations_B_M,estimate_B_F,domain='sim',*,manifold=None,field=None):
    """Return physical 6D/5D target information with frozen single60 semantics.

    information_target6 is d r/d xi_F.T @ W @ d r/d xi_F, xi_F right-
    multiplies the target. No damping, eigenvalue floor, ridge, posterior noise
    model, normalization, or control stiffness is inserted by this function.
    """
    model=freeze_residual_model(observations_B_M,estimate_B_F,domain,manifold=manifold,field=field)
    J=np.empty((len(model.residual),6))
    for j,step in enumerate(TARGET_STEPS):
        delta=np.zeros(6);delta[j]=step
        qp=_normalized_observation_features(model.target@L.exp_se3(delta),model.observations,model.manifold)
        qm=_normalized_observation_features(model.target@L.exp_se3(-delta),model.observations,model.manifold)
        dq=(qp-qm)/(2*step)
        J[:,j]=dq[:,2]-np.einsum('ni,ni->n',model.gradient,dq[:,FIVE])
    I=J.T@(model.weights[:,None]*J);I=(I+I.T)/2
    if not np.isfinite(I).all():raise ValueError('Nonfinite information')
    scales=np.r_[.001,.001,.001,np.deg2rad([1.,1.,1.])]
    scaled_J=np.sqrt(model.weights)[:,None]*J*scales
    singular=np.linalg.svd(scaled_J,compute_uv=False)
    rank=int(np.sum(singular>singular[0]*1e-6)) if singular[0]>0 else 0
    return dict(information_target6=I,information_target5=I[np.ix_(FIVE,FIVE)],
        jacobian_target6=J,residual=model.residual,weights=model.weights,
        estimate_B_F=model.target,support=model.support,
        diagnostic_scaled_singular_values=singular,diagnostic_scaled_rank6=rank,
        diagnostic_parameter_scale6=scales,
        coordinate='target-local RIGHT twist [x,y,z,rx,ry,rz], translation m and rotation rad',
        residual_unit='standardized chart height, dimensionless',
        matrix_units='translation-translation 1/m^2; translation-rotation 1/(m rad); rotation-rotation 1/rad^2',
        frozen='K60 membership/local plane; offline H and lambda; Huber weights at estimate',
        not_covariance=True,truth_used=False)


def right_jacobian_so3(phi):
    v=np.asarray(phi,float).reshape(3);x,y,z=v;S=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    theta=float(np.linalg.norm(v))
    if theta<1e-6:return np.eye(3)-.5*S+S@S/6
    return np.eye(3)-(1-np.cos(theta))/theta**2*S+(theta-np.sin(theta))/theta**3*(S@S)


def pullback_to_capture(information_target6,T_F_reference,phi=None):
    """Pull target-pose sensitivity to local capture q=[F.xy, Log Rc].

    For dT_reference=T_reference Exp(B dq), the equivalent target-right
    increment is dxi_F=-Ad(T_F_reference) B dq. At an identity nominal goal
    and zero correction this is exactly -E5. At a nonidentity goal use all
    six target columns; rotating about an offset origin can create axial
    components, so slicing a 5x5 matrix first is generally incorrect.

    Evaluate once at the fixed nominal goal (phi=0) and freeze for an anchored
    potential. Re-evaluating during capture introduces metric time variation.
    This coordinate identity does not assert a capture contact stiffness.
    """
    I=np.asarray(information_target6,float)
    if I.shape!=(6,6) or not np.isfinite(I).all():raise ValueError('Finite 6x6 target information required')
    T=_check_pose(T_F_reference);phi=np.zeros(3) if phi is None else np.asarray(phi,float).reshape(3)
    E=np.eye(3)[:,:2];B=np.zeros((6,5))
    B[:3,:2]=T[:3,:3].T@E;B[3:,2:]=right_jacobian_so3(phi)
    A=-L.adjoint(T)@B
    Iq=A.T@I@A;Iq=(Iq+Iq.T)/2
    return dict(information_q5=Iq,target_from_capture_jacobian6x5=A,
                capture_body_jacobian6x5=B,reference=T.copy(),phi=phi.copy(),
                coordinate='q=[target-frame lateral xy in m, Log Rc in rad]',
                covariance_interpretation=False,capture_stiffness_interpretation=False)
