"""Standalone PhysX experiment using the project's existing USD assembly helpers."""
import os
import soft_quadraped_grounded_working as model
from dynamic_crawl_working import Crawl, HZ


def run():
    model.SOLVER_POSITION_ITERATIONS = 32
    model.SOLVER_VELOCITY_ITERATIONS = 1
    model.BODY_LINEAR_DAMPING = 20.
    model.BODY_ANGULAR_DAMPING = 70.
    world = model.World(stage_units_in_meters=1., physics_dt=1/HZ, rendering_dt=1/60)
    world.scene.add_default_ground_plane(static_friction=1.5, dynamic_friction=1.2,
                                         restitution=0.)
    stage = world.stage
    model.UsdGeom.Xform.Define(stage, model.ROBOT_PATH)
    model.UsdGeom.Scope.Define(stage, model.ATTACHMENTS_PATH)
    usd = model.get_soft_limb_usd_path()
    body = model.add_limb(stage, usd, "Body", (-model.BODY_MIDPOINT, 0., .021), (0.,90.,0.))
    model.configure_limb(stage, body, False, True)
    legs = {}
    for name in model.LEG_NAMES:
        side = 1 if name.endswith("left") else -1
        front = name.startswith("front")
        path = model.add_limb(stage, usd, model.LIMB_NAMES[name],
                              (model.BODY_END_X*(1 if front else -1),
                               -side*model.BLUE_END_OFFSET, .021),
                              (-90.*side,0.,0.), 180. if side == 1 else 360.)
        model.configure_limb(stage, path, False)
        model.add_fixed_attachment(stage, name, body+("/Disk_11" if front else "/Disk_00"),
                                   path+"/Disk_00")
        legs[name] = path
    model.bind_foot_physics_material(stage, legs)
    disks, links = {}, []
    for name,path in dict(body=body, **legs).items():
        disks[name] = world.scene.add(model.RigidPrim(
            prim_paths_expr=path+"/Disk_.*", name=name+"_disks",
            reset_xform_properties=False, track_contact_forces=name!="body"))
        links.append(world.scene.add(model.RigidPrim(
            prim_paths_expr=path+"/VirtualLinks/Pair_.*_Link", name=name+"_links",
            reset_xform_properties=False)))
    controller = Crawl(stage, legs, disks, links,
                       stand_only=os.getenv("SOFT_STAND_ONLY") == "1",
                       shift_only=os.getenv("SOFT_SHIFT_ONLY") == "1" or os.getenv("SOFT_ONE_STEP") == "1")
    controller.one_step = os.getenv("SOFT_ONE_STEP") == "1"
    world.reset()
    world.play()
    if controller.shift_only:
        from shift_view_working import ShiftView
        controller.guide = ShiftView(stage, not model.HEADLESS, controller.distance)
        camera = model.UsdGeom.Camera.Get(stage, "/OmniverseKit_Persp")
        camera.GetProjectionAttr().Set(model.UsdGeom.Tokens.perspective)
        support_views = [disks[n] for n in ("front_left", "rear_left", "rear_right")]
    model.set_camera_view(eye=model.np.array([.85,-1.,.6]), target=model.np.array([0.,0.,.1]))
    frame = 0
    while model.simulation_app.is_running():
        if world.is_playing():
            controller.update(frame)
            world.step(render=False)
            frame += 1
        if frame%(HZ//60) == 0 or not world.is_playing():
            if controller.shift_only:
                views = support_views
                if controller.phase in ("return","done"):
                    views = [disks[n] for n in ("front_left","front_right","rear_right","rear_left")]
                tips = [view.get_world_poses()[0][-1] for view in views]
                controller.guide.follow_feet(tips)
            if not model.HEADLESS:
                world.render()
        if model.MAX_SIMULATION_STEPS and frame >= model.MAX_SIMULATION_STEPS:
            break


if __name__ == "__main__":
    try:
        run()
    finally:
        model.simulation_app.close()
