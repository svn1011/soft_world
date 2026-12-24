"""SI-unit port of the supplied October 21 pressure-to-torque handoff."""
from dataclasses import dataclass
import numpy as np

AREA = np.pi*(.013/2)**2
ARM = .013
STIFFNESS = .19223750  # N m/rad, provisional effective stiffness
MAX_PA = 350000.
ZERO = 1e-8
MAP = AREA*ARM*np.array([[0., np.sqrt(3)/2, -np.sqrt(3)/2], [-1., .5, .5]])


@dataclass
class PressureState:
    pa: np.ndarray
    clipped: np.ndarray
    moment: np.ndarray
    theta: np.ndarray
    phi: np.ndarray


def pressure_map(pressure, previous=0., *, bounded=True):
    """Map a triplet or a batch of triplets. Only reference checks bypass bounds."""
    p = np.asarray(pressure, dtype=float)
    if p.ndim not in (1,2) or p.shape[-1]!=3 or not np.isfinite(p).all():
        raise ValueError("Expected finite pressure triplets in pascals")
    applied = np.clip(p, 0., MAX_PA) if bounded else p
    moment = applied @ MAP.T
    mx, my = moment[...,0], moment[...,1]
    mag = np.hypot(mx, my)
    delta = np.arctan2(-mx, my)-previous
    theta = np.where(mag>ZERO, previous+np.arctan2(np.sin(delta),np.cos(delta)),previous)
    return PressureState(applied, applied!=p, moment, theta, mag/STIFFNESS)


def allocate(phi, theta):
    """Minimum common pressure realizing the moment before actuator clipping."""
    m = STIFFNESS*np.asarray(phi)[...,None]*np.stack((-np.sin(theta),np.cos(theta)),axis=-1)
    p = (m @ MAP)*(2/(3*(AREA*ARM)**2))
    return p-p.min(axis=-1,keepdims=True)


def reference_jacobian(theta, phi, n=29, length=.29):
    """Tip-frame Jacobian [angular; linear], joint order +Z,Y,Y,-Z."""
    def rz(a):
        c,s = np.cos(a),np.sin(a)
        return np.array([[c,-s,0],[s,c,0],[0,0,1]])
    a = phi/(2*n)
    c,s = np.cos(a),np.sin(a)
    ry = np.array([[c,0,s],[0,1,0],[-s,0,c]])
    R, pos = np.eye(3), np.zeros(3)
    axes, origins, disks = [], [], []
    for _ in range(n):
        for j,rot in enumerate((rz(theta),ry,ry,rz(-theta))):
            axes.append(R[:,2] if j==0 else -R[:,2] if j==3 else R[:,1])
            origins.append(pos)
            R = R @ rot
            if j==1:
                pos = pos + (length/n)*R[:,2]
                disks.append(pos)
    axes, origins = np.array(axes), np.array(origins)
    J = np.column_stack((axes @ R, np.cross(axes,pos-origins) @ R)).T
    return J,axes,origins,np.array(disks)


def reference(p, theta_meas, phi_meas, previous=0., correction=0., R_WB=None):
    """Original unbounded 30-disc MATLAB geometry, first phi joint per interval."""
    if np.shape(p)!=(3,):
        raise ValueError("Reference requires one pressure triplet")
    state = pressure_map(p,previous,bounded=False)
    theta = float(state.theta) if abs(phi_meas)<1e-6 else theta_meas
    J,axes,origins,disks = reference_jacobian(theta,phi_meas)
    R_MK = np.array([[1,0,0],[0,0,1],[0,-1,0]])
    rotation = R_MK if R_WB is None else np.asarray(R_WB) @ R_MK
    weight = (.100/30)*(rotation.T @ [0.,0.,-9.80665])
    idx = np.arange(1,116,4)
    pressure = J[:2,idx].T @ state.moment
    pd = J[:2,idx].T @ (correction*np.array([-np.sin(state.theta),np.cos(state.theta)]))
    gravity = np.array([-axes[j] @ np.cross(disks[i:]-origins[j],weight).sum(0)
                        for i,j in enumerate(idx)])
    return state,pressure,pd,gravity,pressure+pd+gravity


def gravity_compensation(bend, theta, side, pitch, mass, quat):
    """Gravity opposing effort in downward-positive coordinates about midpoint hinges."""
    # Rotate gravity into trunk coordinates. The hip steering rotates around trunk Y.
    w,x,y,z = quat
    gravity = -9.81*np.array([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)])
    # Positive depth is the steered downward unit vector. Positive reach is side*Y.
    gd = -np.sin(theta)*gravity[0]-np.cos(theta)*gravity[2]
    gr = side*gravity[1]
    angle = bend.cumsum(axis=1)
    # A post-hinge segment contributes to all distal masses, half to its own disc.
    n = bend.shape[1]
    weights = np.arange(n,0,-1)-.5
    load = mass*pitch*weights*(gd[:,None]*np.cos(angle)-gr[:,None]*np.sin(angle))
    return -np.cumsum(load[:,::-1],axis=1)[:,::-1]


class PneumaticLegs:
    """Adapt the reference to a single steering axis and N parallel bends per leg."""
    def __init__(self,side,pitch,mass,gain):
        self.side, self.pitch, self.mass, self.gain = side,pitch,mass,gain
        self.previous = np.zeros(len(side))

    def step(self, pa, profile, joint_angles, axial, quat):
        state = pressure_map(pa,self.previous)
        self.previous = state.theta.copy()
        bend = -self.side[:,None]*joint_angles
        measured_phi = bend.sum(axis=1)
        measured_theta = self.side*axial
        model = np.where(abs(measured_phi)<1e-6,state.theta,measured_theta)
        # For parallel bends, every angular column projects onto the same axis.
        pressure = -state.moment[:,0]*np.sin(model)+state.moment[:,1]*np.cos(model)
        target = np.clip(self.side*state.theta,-np.deg2rad(65),np.deg2rad(65))
        gravity = gravity_compensation(bend,axial,self.side,self.pitch,self.mass,quat)
        # Series stiffness: N identical hinges at total stiffness K have stiffness NK each.
        elastic = -STIFFNESS*bend.shape[1]*bend
        feedback = self.gain*(state.phi[:,None]*profile-bend)
        net = pressure[:,None]+elastic+feedback+gravity
        applied = -self.side[:,None]*np.clip(net,-1.5,1.5)
        return target,applied,(state,measured_phi,measured_theta,pressure,elastic,feedback,gravity,net)
