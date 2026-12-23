"""Continuous kinematic crawl with a separate reference for PhysX calibration."""
import time
import numpy as np

ORDER = ("RearLeft", "FrontLeft", "RearRight", "FrontRight")
LENGTH = 0.275
STEP = 0.032
UP = np.array([0., 0., 1.])
X = np.array([1., 0., 0.])
S = np.linspace(0., 1., 12)[:, None]


def ease(u):
    u = np.clip(u, 0., 1.)
    return u*u*(3-2*u)


def calibration_pose(t, floor=0.015, end=0.003):
    """Original timed transfer used by the dynamic controller."""
    # Quarter circle at full stand. Use the limiting straight pose at zero.
    angle = np.pi/2 * ease(t/2)
    reach = LENGTH*np.sinc(angle/np.pi)
    rise = LENGTH*np.sin(angle/2)*np.sinc(angle/(2*np.pi))
    z = floor + (end-floor)*np.sin(angle)
    cycle, rem = divmod(max(0., t-2), 12.)
    index, phase = divmod(rem, 3.)
    index = int(index)
    feet = {}
    for i, name in enumerate(ORDER):
        side = 1 if name.endswith("Left") else -1
        x = LENGTH/2 if name.startswith("Front") else -LENGTH/2
        advance = float(i < index)
        lift = 0.
        if i == index:
            advance = ease((phase-1)/1.5)
            lift = .018*np.sin(np.pi*advance)**2
        feet[name] = np.array([x+STEP*(cycle+advance), side*reach, z+lift])

    # Transfer toward the interior of the next three-tip triangle.
    center = np.mean(list(feet.values()), axis=0)
    center[2] = rise+z
    support = np.mean([p for n,p in feet.items() if n != ORDER[index]], axis=0)
    center[:2] += .36*(support-center)[:2]*ease(phase)*ease((3-phase)/.5)
    return disc_paths(center, feet)


def smooth(u):
    """Quintic interpolation with zero endpoint velocity and acceleration."""
    u = np.clip(u, 0., 1.)
    return u**3*(10 + u*(6*u-15))


def pose(t, floor=0.015, end=0.003):
    angle = np.pi/2 * smooth(t/2)
    reach = LENGTH*np.sinc(angle/np.pi)
    rise = LENGTH*np.sin(angle/2)*np.sinc(angle/(2*np.pi))
    z = floor + (end-floor)*np.sin(angle)
    walking = max(0., t-2)
    cycle, phase = divmod(walking, 12.)
    feet = {}
    for i, name in enumerate(ORDER):
        u = np.clip((phase-3*i)/3, 0., 1.)
        advance = smooth(u)
        lift = .018*(4*u*(1-u))**3
        x = LENGTH/2 if name.startswith("Front") else -LENGTH/2
        y = reach if name.endswith("Left") else -reach
        feet[name] = np.array([x+STEP*(cycle+advance), y, z+lift])

    # One continuous weight shift across foot handoffs, including the wrap.
    center = np.array([STEP*walking/12 + .008*np.sin(np.pi*phase/3),
                       -.026*np.sin(np.pi*phase/6), 0.]) * smooth(walking/1.5)
    center[2] = rise+z
    return disc_paths(center, feet)


def disc_paths(center, feet):
    paths = {"Body": (center+(S-.5)*LENGTH*X, np.tile(X,(12,1)))}
    for name, tip in feet.items():
        root = center + (.5 if name.startswith("Front") else -.5)*LENGTH*X
        axis = np.array([0., 1. if name.endswith("Left") else -1., 0.])
        delta = tip-root
        along = delta @ axis
        normal = delta-along*axis
        offset = np.linalg.norm(normal)
        normal /= max(offset, 1e-12)
        bend = 2*np.arctan2(offset, along)
        half = S*bend/2
        chord = S*np.linalg.norm(delta)*np.sinc(half/np.pi)/np.sinc(bend/(2*np.pi))
        paths[name] = (root+chord*(np.cos(half)*axis+np.sin(half)*normal),
                       np.cos(2*half)*axis+np.sin(2*half)*normal)
    return paths


def replay(stage, app, body, legs, limit):
    from pxr import Gf, UsdGeom, UsdPhysics
    from isaacsim.core.utils.viewports import set_camera_view
    ops = {}
    for name, path in {"Body": body, **legs}.items():
        for child in ("Joints", "VirtualLinks"):
            stage.GetPrimAtPath(path+"/"+child).SetActive(False)
        ops[name] = []
        for i in range(12):
            prim = stage.GetPrimAtPath(f"{path}/Disk_{i:02d}")
            UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr().Set(False)
            xf = UsdGeom.Xformable(prim)
            ops[name].append(xf.MakeMatrixXform())
            xf.SetResetXformStack(True)
    disk = UsdGeom.Cylinder(prim)
    radius = disk.GetRadiusAttr().Get()
    end = disk.GetHeightAttr().Get()/2
    print("REFERENCE WALK: prescribed USD poses, physics disabled", flush=True)
    previous = None
    t = 0.
    frame = 0
    while app.is_running() and (not limit or frame < limit):
        now = time.monotonic()
        if limit:
            t = frame/60
        elif previous is not None:
            # A stalled render should slow playback instead of skipping poses.
            t += min(now-previous, 1/30)
        previous = now
        paths = pose(t, radius, end)
        for name, (positions, axes) in paths.items():
            for op, p, axis in zip(ops[name], positions, axes):
                # Bend from the root frame to avoid a twist flip near -Z.
                root_axis = Gf.Vec3d(*axes[0])
                rotation = Gf.Rotation(Gf.Vec3d(0,0,1), root_axis) * Gf.Rotation(root_axis, Gf.Vec3d(*axis))
                op.Set(Gf.Matrix4d(1).SetRotate(rotation).SetTranslateOnly(Gf.Vec3d(*p)))
        walking = max(t-2,0)
        focus = np.array([STEP*walking/12*smooth(walking/1.5), 0., .09])
        set_camera_view(eye=focus+np.array([.65,-.85,.48]), target=focus)
        app.update()
        frame += 1
    print(f"Reference frames: {frame}", flush=True)
