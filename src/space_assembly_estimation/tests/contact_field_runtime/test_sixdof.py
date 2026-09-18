"""The target height is estimated independently of the field's five inputs."""
import sys,unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'lib/contact_field_runtime'))
from contact_field_registration.registration import estimate
from space_assembly.common.se3_lie import SE3LieGroup
L=SE3LieGroup()
class PlaneChart:
    def normalized_features_from_transforms(self,T):
        return np.array([L.log_se3(t) for t in T])/np.r_[.002,.002,.002,np.deg2rad([1,1,1])]
class FlatField:
    def query(self,u):
        return dict(neighborhood_radius=np.zeros(len(u)),two_sheet_used=np.zeros(len(u),bool))
    def evaluate_fixed(self,local,u,mode):
        return np.zeros(len(u)),np.zeros_like(u),np.ones(len(u),bool)
class SixDof(unittest.TestCase):
    def test_height_and_frame_equivariance(self):
        obs=np.repeat(np.eye(4)[None],25,axis=0)
        obs[:,:2,3]=[(x,y) for x in np.linspace(-.004,.004,5) for y in np.linspace(-.004,.004,5)]
        world=np.eye(4);world[:3,:3]=Rotation.from_euler('xyz',[.4,-.3,.8]).as_matrix();world[:3,3]=[.3,-.2,.6]
        for z in [-.003,.003]:
            prior=np.eye(4);prior[2,3]=z
            free,history=estimate(obs,prior,PlaneChart(),FlatField(),mode='single')
            self.assertLess(abs(free[2,3]),1e-6)
            self.assertLess(history[-1]['rank'],6)  # Plane is genuinely underconstrained laterally.
            changed,_=estimate(world@obs,world@prior,PlaneChart(),FlatField(),mode='single')
            np.testing.assert_allclose(changed,world@free,atol=1e-7)
if __name__=='__main__':unittest.main()
