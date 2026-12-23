"""Free-base, effort-actuated Isaac Sim quadruped. Run with Isaac Sim Python."""
import argparse
import numpy as np
from torque_gait_working import (HIP, K, MASS, N, PITCH, SIDE, commands,
                                 DISC_RADIUS, DISC_THICKNESS, TRUNK_X,
                                 TRUNK_MASS, TRUNK_INERTIA)

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--seconds", type=float, default=0.)
parser.add_argument("--stand", action="store_true", help="stop the gait clock after rising")
args = parser.parse_args()
from isaacsim import SimulationApp
app = SimulationApp({"headless": args.headless})
from isaacsim.core.api import World
from isaacsim.core.prims import Articulation, RigidPrim
from isaacsim.core.utils.viewports import set_camera_view
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from walking_support_working import SupportView

ROOT = "/World/Walker"
HZ = 480
Z = .016
BLUE = (.02, .16, .65)
RED = (.88, .045, .03)
GRAY = (.64, .72, .8)


def link(stage, name, xyz, mass, radius, hit=True):
    path = ROOT+"/"+name
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    x.AddOrientOp().Set(Gf.Quatf(1))
    prim = x.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    m = UsdPhysics.MassAPI.Apply(prim)
    m.CreateMassAttr(mass)
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(.4*mass*radius**2))
    m.CreateCenterOfMassAttr(Gf.Vec3f(0))
    m.CreatePrincipalAxesAttr(Gf.Quatf(1))
    if hit:
        ball = UsdGeom.Sphere.Define(stage, path+"/Contact")
        ball.CreateRadiusAttr(radius)
        ball.MakeInvisible()
        UsdPhysics.CollisionAPI.Apply(ball.GetPrim())
    return path


def disc(stage, parent, name, axis, color, offset=0.):
    shape = UsdGeom.Cylinder.Define(stage,parent+"/"+name)
    shape.CreateAxisAttr(axis)
    shape.CreateHeightAttr(DISC_THICKNESS)
    shape.CreateRadiusAttr(DISC_RADIUS)
    shape.CreateDisplayColorAttr([color])
    shape.AddTranslateOp().Set(Gf.Vec3d(offset,0.,0.))


def foot_pad(stage, parent, side):
    """The outward local Y axis rotates toward the floor during stand-up."""
    radius, rings, slices = .015, 10, 32
    points, faces = [], []
    for j in range(rings):
        a = j*np.pi/(2*rings)
        for i in range(slices):
            b = 2*np.pi*i/slices
            points.append((radius*np.cos(a)*np.cos(b), side*radius*np.sin(a),
                           -side*radius*np.cos(a)*np.sin(b)))
    pole = len(points)
    points.append((0.,side*radius,0.))
    faces.append(list(reversed(range(slices))))
    for j in range(rings):
        for i in range(slices):
            a = j*slices+i
            b = j*slices+(i+1)%slices
            faces.append([a,b,pole] if j==rings-1 else [a,b,b+slices,a+slices])
    pad = UsdGeom.Mesh.Define(stage,parent+"/Pad")
    pad.CreatePointsAttr(points)
    pad.CreateFaceVertexCountsAttr([len(face) for face in faces])
    pad.CreateFaceVertexIndicesAttr([v for face in faces for v in face])
    pad.CreateSubdivisionSchemeAttr("none")
    pad.CreateDisplayColorAttr([RED])
    UsdPhysics.CollisionAPI.Apply(pad.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(pad.GetPrim()).CreateApproximationAttr("convexHull")


def hinge(stage, name, a, b, left, right, axis, stiffness, damping, limit):
    j = UsdPhysics.RevoluteJoint.Define(stage,ROOT+"/joints/"+name)
    j.CreateBody0Rel().SetTargets([a])
    j.CreateBody1Rel().SetTargets([b])
    j.CreateAxisAttr(axis)
    j.CreateLocalPos0Attr(Gf.Vec3f(*left))
    j.CreateLocalPos1Attr(Gf.Vec3f(*right))
    j.CreateLowerLimitAttr(-limit)
    j.CreateUpperLimitAttr(limit)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateArmatureAttr(.002)
    drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(),"angular")
    drive.CreateTypeAttr("force")
    # USD angular drives use degrees. Phi has damping only, no position drive.
    drive.CreateStiffnessAttr(float(np.deg2rad(stiffness)))
    drive.CreateDampingAttr(float(np.deg2rad(damping)))
    drive.CreateTargetPositionAttr(0.)
    return name


def build(stage):
    root = UsdGeom.Xform.Define(stage,ROOT).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root)
    solver = PhysxSchema.PhysxArticulationAPI.Apply(root)
    solver.CreateEnabledSelfCollisionsAttr(False)
    solver.CreateSolverPositionIterationCountAttr(32)
    solver.CreateSolverVelocityIterationCountAttr(4)
    body = link(stage,"Trunk",(0.,0.,Z),TRUNK_MASS,DISC_RADIUS,False)
    UsdPhysics.MassAPI(stage.GetPrimAtPath(body)).GetDiagonalInertiaAttr().Set(Gf.Vec3f(*TRUNK_INERTIA))
    for i,x in enumerate(TRUNK_X):
        disc(stage,body,f"Rib{i}","X",BLUE if i in (0,11) else GRAY,x)
        ball = UsdGeom.Sphere.Define(stage,body+f"/Hull{i}")
        ball.AddTranslateOp().Set(Gf.Vec3d(x,0.,0.))
        ball.CreateRadiusAttr(.015)
        ball.MakeInvisible()
        UsdPhysics.CollisionAPI.Apply(ball.GetPrim())
    phi, theta = [], []
    for leg, side in enumerate(SIDE):
        y = side*PITCH/2
        for i in range(N+1):
            end = i==N
            name = f"Foot{leg}" if end else f"L{leg}_{i}"
            path = link(stage,name,(HIP[leg,0],2*i*y,Z),MASS,.015 if end else .010,hit=not end)
            disc(stage,path,"Disc","Y",RED if end else GRAY if i else BLUE)
            if end:
                foot_pad(stage,path,side)
            if i==0:
                theta.append(hinge(stage,f"theta{leg}",body,path,(HIP[leg,0],0.,0.),(0.,0.,0.),"Y",45.,.5,65.))
            else:
                phi.append(hinge(stage,f"phi{leg}_{i}",prev,path,(0.,y,0.),(0.,-y,0.),"X",0.,.8,30.))
            prev = path
    return phi, theta


def run():
    world = World(stage_units_in_meters=1.,physics_dt=1/HZ,rendering_dt=1/60)
    world.scene.add_default_ground_plane(static_friction=1.3,dynamic_friction=1.,restitution=0.)
    phi, theta = build(world.stage)
    robot = world.scene.add(Articulation(ROOT,name="walker"))
    feet = world.scene.add(RigidPrim(ROOT+"/Foot.*",name="pads",track_contact_forces=True,
                                    reset_xform_properties=False))
    world.reset()
    support = SupportView(world.stage, robot, feet)
    print(f"PhysX total mass (kg) {robot.get_body_masses().sum():.3f}",flush=True)
    ip, it = (np.array([robot.dof_names.index(n) for n in names]) for names in (phi,theta))
    print("DOFS",robot.num_dof,feet.prim_paths,flush=True)
    set_camera_view(eye=np.array([.75,-.95,.6]),target=np.array([.07,0.,.1]))
    tick = 0
    stopped = False
    paused = False
    peak = 0.
    print("WALK seconds swing trunk_mm quaternion_wxyz loads_N pad_z_mm pad_x_mm", flush=True)
    while app.is_running() and (not args.seconds or tick < args.seconds*HZ):
        if not world.is_playing():
            stopped = stopped or world.is_stopped()
            paused = True
            world.render()
            continue
        if stopped:
            # Stop destroys the physics views and resets the free base to the floor.
            world.reset()
            support.reset()
            tick = 0
            peak = 0.
            print("Timeline restarted. Standing up from the initial pose.", flush=True)
        elif paused:
            print("Resuming gait at",tick/HZ,"s",flush=True)
        stopped = paused = False
        if tick%4==0:
            t = tick/HZ
            q, steering, swing = commands(min(t,5.) if args.stand else t)
            desired = (-SIDE[:,None]*q).reshape(1,-1)
            robot.set_joint_position_targets((-steering[None,:]).astype(np.float32),joint_indices=it)
        measured = robot.get_joint_positions(joint_indices=ip)
        effort = np.clip(K*(desired-measured),-1.5,1.5)
        if not np.isfinite(effort).all():
            raise RuntimeError("Nonfinite joint feedback")
        peak = max(peak, float(np.abs(effort).max()))
        robot.set_joint_efforts(effort.astype(np.float32),joint_indices=ip)
        world.step(render=False)
        tick += 1
        if tick%8==0:
            support.update(1/HZ, tick/HZ, tick%120==0)
        if tick%120==0:
            p,r = robot.get_world_poses()
            f = feet.get_net_contact_forces(dt=1/HZ)[:,2]
            tips = feet.get_world_poses()[0]
            if tick>5*HZ and (p[0,2]<.1 or np.linalg.norm(r[0,1:3])>.35):
                raise RuntimeError("Lost upright stance")
            print("WALK",tick/HZ,swing,(1000*p[0]).round(1),r[0].round(3),
                  f.round(2),(1000*tips[:,2]).round(1),(1000*tips[:,0]).round(1),flush=True)
        # GUI events can invalidate tensor handles. Check playback before the next read.
        if tick%8==0 and not args.headless:
            world.render()
    print("Peak commanded phi torque (Nm)",peak,flush=True)


try:
    run()
finally:
    app.close()
