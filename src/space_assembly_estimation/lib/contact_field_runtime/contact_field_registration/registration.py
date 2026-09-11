"""Pose-only registration with the frozen research contact field.

Every observation is retained. Target truth is not an accepted input.
Updates are iterated right five-DOF increments, as in the matched research
control; cumulative axial log drift can occur and is not hidden.
"""
import numpy as np
from space_assembly.estimator.registration import (
    _normalized_observation_features,_right_update_five_dof,
    _solve_scaled_damped_least_squares,_limit_vector_norm)
from .model import evaluate_fixed_planes
AX=[0,1,3,4,5]

def estimate(obs,prior,m,field,mode='max',iterations=20,support_mode='all'):
    p=prior.copy();damping=.005;history=[]
    steps=np.array([1e-5,1e-5,1e-4,1e-4,1e-4])
    scales=np.array([.002,.002,*np.deg2rad([1,1,1])])
    def state(p):
        q=_normalized_observation_features(p,obs,m)
        local=field.query(q[:,AX])
        if hasattr(field,'evaluate_fixed'):
            h,g,valid=field.evaluate_fixed(local,q[:,AX],mode)
        else:
            h,g,valid=evaluate_fixed_planes(local,q[:,AX],mode)
        r=q[:,2]-h
        good=valid & np.isfinite(r)
        if support_mode=='adaptive':good &= local['neighborhood_radius']<1.5
        elif support_mode!='all':raise ValueError(support_mode)
        if good.sum()<20:good=valid & np.isfinite(r)
        ix=np.flatnonzero(good)
        if len(ix)<20:raise RuntimeError(f'Only {len(ix)} usable model queries; no invented residuals')
        if support_mode=='adaptive':ix=ix[np.argsort(abs(r[ix]))[:max(20,int(.9*len(ix)))]]
        elif len(ix)!=len(q):raise RuntimeError('All-observation mode refuses to drop invalid queries')
        keep=np.zeros(len(q),bool);keep[ix]=True
        r=np.where(valid & np.isfinite(r),r,0.)
        g=np.where((valid & np.isfinite(g).all(1))[:,None],g,0.)
        w=np.minimum(1.,.1/np.maximum(abs(r),1e-12))*keep
        w/=max(w.sum(),1e-12)
        a=abs(r[keep]);loss=np.mean(np.where(a<=.1,.5*a*a,.1*(a-.05)))
        return q,local,r,g,w,float(loss),int(keep.sum())
    q,local,r,g,w,loss,nkeep=state(p)
    for it in range(iterations):
        J=np.zeros((len(r),5))
        for j,e in enumerate(steps):
            d=np.zeros(5);d[j]=e
            qp=_normalized_observation_features(_right_update_five_dof(p,d),obs,m)
            qm=_normalized_observation_features(_right_update_five_dof(p,-d),obs,m)
            dq=(qp-qm)/(2*e)
            J[:,j]=dq[:,2]-np.einsum('ni,ni->n',g,dq[:,AX])
        accepted=False;oldloss=loss
        for trial in range(6):
            u,rank,cond=_solve_scaled_damped_least_squares(jacobian=J,residuals=r,weights=w,
                parameter_scales=scales,damping=damping,relative_cutoff=1e-6)
            _limit_vector_norm(u[:2],.003);_limit_vector_norm(u[2:],np.deg2rad(1))
            candidate=_right_update_five_dof(p,u)
            ns=state(candidate)
            if ns[-2]<loss:
                p=candidate;q,local,r,g,w,loss,nkeep=ns
                damping=max(damping*.3,1e-12);accepted=True;break
            damping*=10
        history.append(dict(iteration=it,loss=loss,accepted=accepted,rank=rank,condition=cond,
            used=nkeep,two_sheet_fraction=float(np.mean(local['two_sheet_used'])),
            mean_neighborhood_radius=float(np.mean(local['neighborhood_radius']))))
        if (not accepted or (np.linalg.norm(u[:2])<1e-6 and np.linalg.norm(u[2:])<np.deg2rad(.01))
            or (oldloss-loss)/max(oldloss,1e-12)<1e-5):break
    return p,history
