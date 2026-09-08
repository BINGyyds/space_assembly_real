"""Interface-origin evaluation using only the run's saved calibration."""
import math
import xmlrpc.client

def load_interface(run):
    path=run/'loaded_parameters.xml'
    values=xmlrpc.client.loads(path.read_bytes())[0][0]
    if values.get('evaluation_origin')!='male_interface':
        raise ValueError('Run lacks an explicitly recorded interface evaluation convention')
    d=values['robot']['docking_interface']
    p=[float(v) for v in d['position_attachment_male']]
    flat=[float(v) for v in d['rotation_attachment_male']]
    if len(p)!=3 or len(flat)!=9 or not all(math.isfinite(v) for v in p+flat):
        raise ValueError('Invalid recorded attachment-to-male transform')
    R=[flat[i:i+3] for i in (0,3,6)]
    if any(abs(sum(R[k][i]*R[k][j] for k in range(3))-(i==j))>1e-6 for i in range(3) for j in range(3)):
        raise ValueError('Recorded interface rotation is not orthonormal')
    det=R[0][0]*(R[1][1]*R[2][2]-R[1][2]*R[2][1])-R[0][1]*(R[1][0]*R[2][2]-R[1][2]*R[2][0])+R[0][2]*(R[1][0]*R[2][1]-R[1][1]*R[2][0])
    if abs(det-1)>1e-6:raise ValueError('Invalid rotation determinant')
    return p,R

def point(position,rotation,offset):
    return tuple(position[i]+sum(rotation[i][j]*offset[j] for j in range(3)) for i in range(3))

def multiply(a,b):
    return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]

def quaternion(R):
    # Branch on the largest quaternion component, including rotations near pi.
    candidates=[1+R[0][0]-R[1][1]-R[2][2],1-R[0][0]+R[1][1]-R[2][2],1-R[0][0]-R[1][1]+R[2][2],1+R[0][0]+R[1][1]+R[2][2]]
    i=max(range(4),key=lambda j:candidates[j]);q=[0.0]*4;q[i]=.5*math.sqrt(max(0,candidates[i]));s=4*q[i]
    if i==3:q[:3]=[(R[2][1]-R[1][2])/s,(R[0][2]-R[2][0])/s,(R[1][0]-R[0][1])/s]
    else:
        j=(i+1)%3;k=(i+2)%3
        q[j]=(R[j][i]+R[i][j])/s;q[k]=(R[k][i]+R[i][k])/s;q[3]=(R[k][j]-R[j][k])/s
    return tuple(q)
