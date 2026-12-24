"""Display the measured whole-robot mass center and loaded pad footprint."""
import numpy as np


def footprint(xy):
    """Counterclockwise convex hull, including point and line degeneracies."""
    points = sorted(set(map(tuple, xy)))
    if len(points) < 3:
        return np.asarray(points).reshape(-1, 2)

    def chain(seq):
        out = []
        for p in seq:
            while len(out) >= 2:
                a, b = out[-2:]
                if (b[0]-a[0])*(p[1]-a[1]) > (b[1]-a[1])*(p[0]-a[0]):
                    break
                out.pop()
            out.append(p)
        return out

    return np.array(chain(points)[:-1]+chain(reversed(points))[:-1])


def clearance(hull, xy):
    if len(hull) < 3:
        return None
    edge = np.roll(hull, -1, axis=0)-hull
    normals = np.column_stack((-edge[:,1], edge[:,0]))
    return float(np.min(np.sum(normals*(xy-hull), axis=1)/np.linalg.norm(edge,axis=1)))


class SupportView:
    def __init__(self, stage, robot, feet):
        from pxr import Gf, UsdGeom
        self.robot = robot
        self.feet = feet
        self.reset()
        root = "/World/WalkingSupport"
        UsdGeom.Xform.Define(stage, root)
        green, cyan, gold = (.12,1.,.12), (0.,.82,1.), (1.,.48,.015)

        def mark(name, radius, color):
            obj = UsdGeom.Sphere.Define(stage, root+"/"+name)
            obj.CreateRadiusAttr(radius)
            obj.CreateDisplayColorAttr([color])
            return obj.AddTranslateOp()

        def line(name, width, color):
            curve = UsdGeom.BasisCurves.Define(stage, root+"/"+name)
            curve.CreateTypeAttr("linear")
            curve.CreateWidthsAttr([width])
            curve.SetWidthsInterpolation("constant")
            curve.CreateDisplayColorAttr([color])
            return curve

        self.cog = mark("COG", .010, green)
        self.projection = mark("GroundProjection", .006, gold)
        self.vertical = line("PlumbLine", .0016, gold)
        self.outline = line("SupportPolygon", .0035, cyan)
        self.vertical.CreateCurveVertexCountsAttr([2])

    def reset(self):
        self.mass = self.robot.get_body_masses()[0].astype(float)
        self.loaded = np.zeros(4, dtype=bool)
        self.labels = [("FL","FR","RL","RR")[int(path[-1])] for path in self.feet.prim_paths]

    def update(self, dt, t, report):
        from pxr import Gf, UsdGeom
        # All 49 links have zero local COM offset. Both tensors use articulation order.
        poses = self.robot._physics_view.get_link_transforms()[0]
        cog = np.average(poses[:,:3], axis=0, weights=self.mass)
        tips = self.feet.get_world_poses()[0]
        loads = self.feet.get_net_contact_forces(dt=dt)[:,2]
        self.loaded = loads > np.where(self.loaded, .04, .10)
        hull = footprint(tips[self.loaded,:2])
        margin = clearance(hull, cog[:2])
        # Lift the ground graphics just enough to clear the floor.
        ground = .003
        self.cog.Set(Gf.Vec3d(*cog))
        self.projection.Set(Gf.Vec3d(*cog[:2], ground))
        self.vertical.GetPointsAttr().Set([Gf.Vec3f(*cog), Gf.Vec3f(*cog[:2],ground)])
        if len(hull)>=2:
            points = [Gf.Vec3f(float(x),float(y),ground) for x,y in hull]
            if len(hull)>=3:
                points.append(points[0])
            self.outline.GetCurveVertexCountsAttr().Set([len(points)])
            self.outline.GetPointsAttr().Set(points)
            self.outline.GetVisibilityAttr().Set(UsdGeom.Tokens.inherited)
        else:
            self.outline.GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)
        if report:
            active = [name for name,on in zip(self.labels,self.loaded) if on]
            print("SUPPORT",t,"COG_mm",(1000*cog).round(2),"feet",','.join(active),
                  "margin_mm",None if margin is None else round(1000*margin,2),flush=True)
        return cog
