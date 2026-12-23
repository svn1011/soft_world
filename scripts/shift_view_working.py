"""Visual-only XY overlay for transfer and single-step experiments."""
import numpy as np
from pxr import Gf, UsdGeom


class ShiftView:
    def __init__(self, stage, show_panel, distance):
        self.target_mm = 1000*distance
        root = "/World/TransferGuide"
        UsdGeom.Xform.Define(stage, root)
        self.edges = UsdGeom.BasisCurves.Define(stage, root+"/Triangle")
        self.edges.CreateTypeAttr("linear")
        self.edges.CreateCurveVertexCountsAttr([4])
        self.edges.CreateWidthsAttr([.0015])
        self.edges.SetWidthsInterpolation("constant")
        self.edges.CreateDisplayColorAttr([(0., .8, 1.)])
        self.markers = []
        for name, color in (("Start", (1., .4, .01)), ("Live", (.05, 1., .1))):
            marker = UsdGeom.Sphere.Define(stage, root+"/"+name)
            marker.CreateRadiusAttr(.0026)
            marker.CreateDisplayColorAttr([color])
            self.markers.append(marker.AddTranslateOp())
        self.peak = 0.
        self.panel = None
        if show_panel:
            import omni.ui as ui
            self.panel = ui.Window("COG transfer  |  mm", width=315, height=175)
            with self.panel.frame:
                self.label = ui.Label("Waiting for stance")

    def follow_feet(self, tips):
        """Close the support polygon through measured world-space tips."""
        points = [Gf.Vec3f(*map(float, p)) for p in tips]
        if self.edges.GetCurveVertexCountsAttr().Get()[0] != len(points)+1:
            self.edges.GetCurveVertexCountsAttr().Set([len(points)+1])
        self.edges.GetPointsAttr().Set([*points, points[0]])

    def draw(self, phase, t, cog, start, margin):
        # Elevated markers show XY motion. Use the numeric margin in perspective.
        def point(xy):
            return Gf.Vec3f(float(xy[0]), float(xy[1]), .23)

        for op, p in zip(self.markers, (start, cog)):
            op.Set(Gf.Vec3d(point(p)))
        delta = (cog[:2]-start[:2])*1000
        self.peak = max(self.peak, float(np.linalg.norm(delta)))
        if self.panel is not None:
            landed = phase in ("return","done")
            outline = "Four-foot support" if landed else "FL / RL / RR triangle"
            progress = (f"Travel from start {np.linalg.norm(delta):.2f} mm"
                        if landed else
                        f"Travel {np.linalg.norm(delta):.2f} / {self.target_mm:.2f} mm")
            self.label.text = (
                f"  {phase.upper()}    {t:.1f} s\n"
                "  Orange = start    Green = live COG\n"
                f"  Cyan = {outline}\n"
                f"  {progress}\n"
                f"  X {delta[0]:+.2f}    Y {delta[1]:+.2f}    Peak {self.peak:.2f}\n"
                f"  Edge margin {1000*margin:+.2f} mm"
            )
