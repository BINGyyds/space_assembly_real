"""Audited nearest-pose K60 Symmetric CMR, shared with the simulation audit.

Six DoF, one supplied prior, 100 iterations. Offline normals are cached at
stored points; online PCA and chart-consistent group updates use all observations.
This is an explicit reproduction convention, not unavailable author code.
"""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
VERSION = "symmetric_cmr_nearest_group6_single60_v1"

def exp_batch(x):
 x=np.atleast_2d(x);v,w=x[:,:3],x[:,3:];theta=np.linalg.norm(w,axis=1);t2=theta**2
 small=theta<1e-5;den=np.where(small,1,t2)
 A=np.where(small,.5-t2/24+t2*t2/720,(1-np.cos(theta))/den)
 B=np.where(small,1/6-t2/120+t2*t2/5040,(theta-np.sin(theta))/(np.where(small,1,theta)*den))
 p=v+A[:,None]*np.cross(w,v)+B[:,None]*np.cross(w,np.cross(w,v))
 T=np.tile(np.eye(4),(len(x),1,1));T[:,:3,:3]=Rotation.from_rotvec(w).as_matrix();T[:,:3,3]=p
 return T

def log_batch(T):
 T=np.asarray(T);w=Rotation.from_matrix(T[:,:3,:3]).as_rotvec();p=T[:,:3,3];theta=np.linalg.norm(w,axis=1);t2=theta**2
 small=theta<1e-5;safe=np.where(small,1,theta)
 C=np.where(small,1/12+t2/720+t2*t2/30240,(1-safe/(2*np.tan(safe/2)))/safe**2)
 v=p-.5*np.cross(w,p)+C[:,None]*np.cross(w,np.cross(w,p))
 return np.column_stack([v,w])

def inv_batch(T):
 T=np.asarray(T);O=np.tile(np.eye(4),(len(T),1,1));O[:,:3,:3]=T[:,:3,:3].transpose(0,2,1)
 O[:,:3,3]=-np.einsum('nij,nj->ni',O[:,:3,:3],T[:,:3,3]);return O

def group_mean(T):
 U=exp_batch(log_batch(T).mean(0))[0]
 for _ in range(20):
  d=log_batch(np.linalg.solve(U,T)).mean(0)
  U=U@exp_batch(d)[0]
  if np.max(abs(d))<1e-11:break
 return U

def setup(ctx):
 from space_assembly.common.transformations import matrix_from_pose6
 m=ctx['manifold'];ref=m.normalized_features_from_transforms(m.transforms);normals=[]
 for lo in range(0,len(ref),1000):
  z=ref[m.tree.query(ref[lo:lo+1000],k=60)[1]];z=z-z.mean(1)[:,None,:]
  normals.append(np.linalg.eigh(np.einsum('nki,nkj->nij',z,z)/59)[1][:,:,0])
 return ref,np.concatenate(normals),matrix_from_pose6(m.reference_pose)

def solve(ctx,obs,prior,ref,normals,chart):
 T=prior.copy();m=ctx['manifold'];hist=[]
 for iteration in range(100):
  q=ctx['features'](obs,T);ids=m.tree.query(q,k=1)[1];nr=normals[ids]
  z=q[cKDTree(q).query(q,k=60)[1]];z=z-z.mean(1)[:,None,:]
  no=np.linalg.eigh(np.einsum('nki,nkj->nij',z,z)/59)[1][:,:,0]
  diff=q-ref[ids];projection=.5*((diff*nr).sum(1)[:,None]*nr+(diff*no).sum(1)[:,None]*no)
  X=np.linalg.solve(T,obs)
  Xnew=chart@exp_batch((q-projection)*m.feature_scale)
  # U^-1 X = Xnew, hence U = X Xnew^-1, all in current target frame.
  candidate=X@inv_batch(Xnew);delta=log_batch(group_mean(candidate)[None])[0]
  for part,cap in [(slice(0,3),.003),(slice(3,6),np.deg2rad(1.))]:
   mag=np.linalg.norm(delta[part])
   if mag>cap:delta[part]*=cap/mag
  T=T@exp_batch(delta)[0]
  hist.append(dict(iteration=iteration,step_translation=float(np.linalg.norm(delta[:3])),step_rotation=float(np.linalg.norm(delta[3:]))))
  if np.linalg.norm(delta[:3])<=1e-6 and np.linalg.norm(delta[3:])<=np.deg2rad(.01):break
 return T,hist


class SymmetricCMR:
    def __init__(self, manifold):
        from space_assembly.estimator.registration import _normalized_observation_features
        self.context = dict(manifold=manifold, features=lambda obs, target:
            _normalized_observation_features(target, obs, manifold))
        self.reference, self.normals, self.chart = setup(self.context)

    def __call__(self, observations, prior):
        if len(observations) < 60:
            raise ValueError("K60 requires at least 60 observations")
        return solve(self.context, observations, prior, self.reference, self.normals, self.chart)
