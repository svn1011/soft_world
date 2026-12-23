"""Foot planning and inverse bending for four compliant disc chains (SI units)."""
import numpy as np

PITCH = .025
N = 11
SIDE = np.array([1., -1., 1., -1.])
HIP = np.column_stack(([.1375, .1375, -.1375, -.1375], np.zeros(4)))
SEQUENCE = (2, 0, 3, 1)
STRIDE = .032
PERIOD = 1.  # simulated seconds per step
K = 80.  # active torque feedback gain per hinge, N m/rad
MASS = .010  # kg per disc, including the end discs
DISC_RADIUS = .015
DISC_THICKNESS = .007
TRUNK_X = (np.arange(N+1)-N/2)*PITCH
TRUNK_MASS = MASS*len(TRUNK_X)
# Parallel-axis sum for coaxial uniform discs on the rigid trunk.
_transverse = (TRUNK_MASS*(3*DISC_RADIUS**2+DISC_THICKNESS**2)/12
               + MASS*(TRUNK_X @ TRUNK_X))
TRUNK_INERTIA = (TRUNK_MASS*DISC_RADIUS**2/2, _transverse, _transverse)
BASIS = np.column_stack((np.ones(N), np.exp(-np.arange(N)/1.2)))
LEVER = np.vstack((np.zeros(2), BASIS.cumsum(axis=0)))
WEIGHTS = PITCH*np.r_[.5, np.ones(N-1), .5]
REST = np.pi/(2*N)
REACH = WEIGHTS @ np.cos(np.arange(N+1)*REST)
STANCE = HIP + np.column_stack((np.zeros(4), SIDE*REACH))


def ramp(x):
    s = min(1., max(0., x))
    return s**3*(10.-15.*s+6.*s*s)


def targets(t):
    """Return desired hip-relative tip vectors and swing index."""
    elapsed = max(0., t-5.)
    count, part = divmod(elapsed, PERIOD)
    count = int(count)
    swing = SEQUENCE[count % 4]
    feet = STANCE.copy()
    feet[:, 0] += STRIDE*(count//4)
    for leg in SEQUENCE[:count % 4]:
        feet[leg, 0] += STRIDE
    # Keep the trunk moving across foot handoffs, including the cycle wrap.
    phase = np.pi*elapsed/PERIOD
    center = np.array([STRIDE*elapsed/(4*PERIOD)+.008*np.sin(phase),
                       -.026*np.sin(phase/2)])
    u = part/PERIOD
    feet[swing, 0] += STRIDE*ramp(u)
    # A constant working height leaves room for the chains to reach laterally.
    depth = np.full(4, REACH-.012)
    depth[swing] -= .018*(4*u*(1-u))**3
    goal = np.column_stack((feet-HIP-center, -depth))
    if elapsed<PERIOD/2:
        standing = np.column_stack((STANCE-HIP, np.full(4,-REACH)))
        goal = standing + ramp(2*elapsed/PERIOD)*(goal-standing)
    return goal, swing if u>0 else -1


def commands(t):
    """Solve two planar shape coefficients and axial steering per leg."""
    if t <= 5.:
        return np.full((4,N), REST*ramp(t/3.5)), np.zeros(4), -1
    goal, swing = targets(t)
    theta = np.arctan2(goal[:,0], -goal[:,2])
    yz = np.column_stack((SIDE*goal[:,1], np.hypot(goal[:,0],goal[:,2])))
    ab = np.tile([REST, 0.], (4,1))
    for _ in range(5):
        angles = ab @ LEVER.T
        c = np.cos(angles)*WEIGHTS
        s = np.sin(angles)*WEIGHTS
        residual = yz - np.column_stack((c.sum(1),s.sum(1)))
        jac = np.stack((-s @ LEVER, c @ LEVER), axis=1)
        ab += np.linalg.solve(jac, residual[...,None])[...,0]
    return ab @ BASIS.T, theta, swing
