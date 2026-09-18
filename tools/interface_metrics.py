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


def aligned_target(run):
    """Saved taught target at the male origin; evaluation/log decoding only."""
    import csv
    with (run/'aligned_attachment_pose.csv').open() as stream:
        row=list(csv.DictReader(stream))[-1]
    x,y,z,w=(float(row[k]) for k in ('qx','qy','qz','qw'))
    norm=math.sqrt(x*x+y*y+z*z+w*w)
    if not math.isfinite(norm) or abs(norm-1)>1e-6:
        raise ValueError('Invalid recorded alignment quaternion')
    R=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
       [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
       [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    offset,rotation=load_interface(run)
    p=point([float(row[k]) for k in ('x','y','z')],R,offset)
    Rt=multiply(R,rotation)
    return [Rt[i]+[p[i]] for i in range(3)]+[[0.,0.,0.,1.]]


def pose_errors(estimate,target):
    """Physical translation in target axes (not Log translation), SO(3) angle."""
    for T in (estimate,target):
        if len(T)!=4 or any(len(row)!=4 for row in T) or not all(math.isfinite(v) for row in T for v in row):
            raise ValueError('Invalid evaluation transform')
        if max(abs(T[3][j]-(j==3)) for j in range(4))>1e-8:
            raise ValueError('Invalid homogeneous row')
        if any(abs(sum(T[k][i]*T[k][j] for k in range(3))-(i==j))>1e-6 for i in range(3) for j in range(3)):
            raise ValueError('Invalid evaluation rotation')
        det=(T[0][0]*(T[1][1]*T[2][2]-T[1][2]*T[2][1])
             -T[0][1]*(T[1][0]*T[2][2]-T[1][2]*T[2][0])
             +T[0][2]*(T[1][0]*T[2][1]-T[1][1]*T[2][0]))
        if abs(det-1)>1e-6:
            raise ValueError('Evaluation rotation is not SO(3)')
    Rinv=[[target[j][i] for j in range(3)] for i in range(3)]
    p=[1000*sum(Rinv[i][j]*(estimate[j][3]-target[j][3]) for j in range(3)) for i in range(3)]
    Re=multiply(Rinv,[list(row[:3]) for row in estimate[:3]])
    cosine=max(-1.,min(1.,(sum(Re[i][i] for i in range(3))-1)/2))
    return dict(x_mm=p[0],y_mm=p[1],z_mm=p[2],xy_mm=math.hypot(*p[:2]),
                position_mm=math.sqrt(sum(v*v for v in p)),rotation_deg=math.degrees(math.acos(cosine)))
