"""Contact-gated reference tracking with torque-limited PhysX drives."""
import numpy as np
from pxr import UsdPhysics
from reference_walk_working import pose, ORDER, ease

HZ = 480


def transfer_distance():
    """Body travel before the reference front-right swing, excluding stride."""
    t = 2 + 3*ORDER.index("FrontRight")
    start, end = (pose(s)["Body"][0].mean(axis=0) for s in (t,t+1))
    return float(np.linalg.norm((end-start)[:2]))


class Crawl:
    def __init__(self, stage, legs, disks, links, stand_only=False, shift_only=False):
        self.stand_only = stand_only or shift_only
        self.shift_only = shift_only
        self.distance = transfer_distance() if shift_only else 0.
        self.guide = None
        self.confirm = 0
        self.views = [*disks.values(), *links]
        self.feet = [disks[n] for n in legs]
        self.drives = []
        for path in legs.values():
            drives = []
            for j in range(21):
                suffix = "00_Base_D6Joint" if not j else f"{(j+1)//2:02d}_D6{'A' if j%2 else 'B'}"
                joint = stage.GetPrimAtPath(path+"/Joints/Pair_"+suffix)
                roll, yaw = [UsdPhysics.DriveAPI(joint, axis) for axis in ("rotX","rotZ")]
                for drive in (roll,yaw):
                    limit = drive.CreateMaxForceAttr()
                    limit.Set(12.)
                drives.append((roll.GetTargetPositionAttr(), yaw.GetTargetPositionAttr()))
            self.drives.append(drives)
        self.force = np.zeros(4)
        self.index = 0
        self.phase = "stand"
        self.start = 0.
        self.shift = 0.
        self.bend = np.zeros(4)
        self.yaw = np.zeros(4)
        self.moment = np.zeros(4)
        self.speed = np.zeros(2)
        self.last = None
        self.profile = np.zeros(4)
        self.history = []
        self.jitter = []
        self.stand_samples = []
        self.hold = np.full(4,135.)

    def enter(self, phase, t):
        self.phase, self.start = phase, t
        print("PHASE", t, self.index, phase, flush=True)

    def update(self, frame):
        if self.stand_only and not self.shift_only and frame>=5*HZ:
            self.stand_samples.append(np.vstack([v.get_world_poses()[0] for v in self.views[:5]]))
            if len(self.stand_samples)==HZ:
                span = np.ptp(self.stand_samples,axis=0)
                render_span = np.ptp(self.stand_samples[::HZ//60],axis=0)
                print("STAND max axis range mm (physics, render cadence)",
                      (frame+1)/HZ, 1000*span.max(),1000*render_span.max(),flush=True)
                self.stand_samples.clear()
        if frame:
            load = np.array([v.get_net_contact_forces(dt=1/HZ)[-1,2] for v in self.feet])
            self.force += (1-.8**(120/HZ))*(load-self.force)
            for view, torque in zip(self.feet,self.moment):
                if abs(torque)<1e-6:
                    continue
                w,x,y,z = view.get_world_poses()[1][:-1].T
                axes = np.column_stack((1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)))
                pairs = np.zeros((12,3),dtype=np.float32)
                pairs[1:] += torque*axes
                pairs[:-1] -= torque*axes
                view.apply_forces_and_torques_at_pos(torques=pairs)
        if frame%(HZ//30):
            return
        t = frame/HZ
        if not frame:
            self.mass = np.concatenate([v.get_masses().reshape(-1) for v in self.views])
        positions = [v.get_world_poses()[0] for v in self.views]
        cog = np.average(np.concatenate(positions), axis=0, weights=self.mass)
        if self.last is not None:
            self.speed = .6*self.speed + 12*(cog[:2]-self.last)
        self.last = cog[:2].copy()
        feet = np.array([p[-1] for p in positions[1:5]])
        # Second differences reject steady translation. Report RMS in mm.
        sample = np.vstack((positions[0], feet)).astype(float)
        if len(self.history)==2:
            self.jitter.append(sample-2*self.history[1]+self.history.pop(0))
        self.history.append(sample)
        if frame and frame%HZ==0:
            rms = np.mean(np.square(self.jitter),axis=(0,2))
            print("JITTER",t,self.phase,1000*np.sqrt(rms[:12].mean()),
                  1000*np.sqrt(rms[12:].mean()),round(cog[2],4),flush=True)
            self.jitter.clear()
        leg = 1 if self.shift_only else (2,0,3,1)[self.index%4]
        support = np.arange(4)!=leg
        tri = feet[support,:2]
        edge = np.roll(tri,-1,axis=0)-tri
        normals = edge[:,::-1]*[-1,1]
        normals /= np.maximum(np.linalg.norm(normals,axis=1,keepdims=True),1e-9)
        normals *= np.sign(((tri.mean(0)-tri)*normals).sum(1))[:,None]
        distances = ((cog[:2]-tri)*normals).sum(1)
        margin = distances.min()
        predicted = (distances+.15*(normals@self.speed)).min()
        if self.phase=="step" and frame%(HZ//10)==0:
            print("TRACE",round(t,2),round(margin,3),round(predicted,3),
                  self.speed.round(3),feet[leg].round(3),round(self.force[leg],2),
                  round(self.bend[leg],1),flush=True)
        if frame%HZ==0:
            if self.phase=="stand":
                from soft_quadraped_grounded_working import measured_signed_roll_bend_degrees
                print("POSTURE",t,"body mm",round(1000*positions[0][:,2].mean(),1),
                      "bend", [round(measured_signed_roll_bend_degrees(v),1) for v in self.feet],
                      "loads",self.force.round(2),flush=True)
            print("GAIT",t,cog.round(4),self.force.round(2),round(margin,4),
                  feet[leg].round(4),flush=True)
        if (self.phase=="stand" and not self.stand_only and t>=6
                and min(self.force)>.4 and cog[2]>.06):
            self.anchors = feet.copy()
            self.enter("shift",t)
        if self.phase in ("shift","step"):
            planted = support if self.phase=="step" else np.ones(4,dtype=bool)
            slip = np.linalg.norm((feet-self.anchors)[planted,:2],axis=1).max()
            if slip>.008:
                print("STANCE SLIP",t,slip,flush=True)
                self.enter("recover",t)
        if self.phase in ("shift","step"):
            self.shift = np.clip(self.shift+np.sign(leg-1.5)*np.clip(
                (.035-min(margin,predicted))*20,-.16,.16),-18.,18.)
        if self.phase=="shift":
            if min(margin,predicted)>.026 and min(self.force[support])>.3 and t-self.start>1:
                self.origin = feet[leg].copy()
                self.landing = None
                self.touch_samples = 0
                self.clear = False
                self.release = 0.
                self.enter("step",t)
        bend = np.full(4, 135.*ease(t/2)-30.*ease((t-3)/2))
        if self.stand_only and t>=2:
            from soft_quadraped_grounded_working import measured_signed_roll_bend_degrees
            measured = np.array([measured_signed_roll_bend_degrees(v) for v in self.feet])
            error = 90.-measured
            self.hold += np.where(error>1.,np.minimum(error/30,.6),0.)
            self.hold = np.minimum(self.hold,166.)
            bend = self.hold.copy()
        if self.shift_only and t>=12:
            if self.phase=="stand" and min(self.force)>.4 and positions[0][:,2].mean()>.14 and np.linalg.norm(self.speed)<.005:
                self.anchors = feet.copy()
                self.initial = cog.copy()
                self.enter("transfer",t)
            if self.phase in ("transfer","hold"):
                slip = np.linalg.norm((feet-self.anchors)[:,:2],axis=1).max()
                if min(self.force)<.2 or slip>.008 or cog[2]<self.initial[2]-.015:
                    print("TRANSFER abort",t,"slip mm",1000*slip,"loads",self.force,
                          "height drop mm",1000*(self.initial[2]-cog[2]),flush=True)
                    self.enter("abort",t)
                else:
                    travel = np.linalg.norm(cog[:2]-self.initial[:2])
                    remaining = self.distance-travel
                    if self.phase=="transfer":
                        self.shift = np.clip(self.shift-np.clip(remaining*12,-.04,.04),-10.,0.)
                    stable = abs(remaining)<.001 and margin>.0035 and np.linalg.norm(self.speed)<.005
                    self.confirm = self.confirm+1 if stable else 0
                    if self.phase=="transfer" and self.confirm>=30:
                        self.enter("hold",t)
                    elif self.phase=="hold" and (margin<.003 or abs(remaining)>.0015):
                        self.enter("transfer",t)
                if frame%HZ==0:
                    print("TRANSFER FL RL RR",t,"margin mm",round(1000*margin,2),
                          "target mm",round(self.distance*1000,2),
                          "feet",((feet-self.anchors)[:,:2]*1000).round(1).flatten(),
                          "delta mm",((cog-self.initial)*1000).round(2),
                          "slip mm",round(slip*1000,2),"theta",round(self.shift,2),flush=True)
            if self.phase=="abort":
                self.shift -= np.clip(self.shift,-.05,.05)
            bend[0] -= 4.*max(0.,-self.shift-2.)
        if self.guide is not None:
            self.guide.draw(self.phase,t,cog,getattr(self,"initial",cog),margin)
        yaw = np.full(4,self.shift)
        self.moment.fill(0)
        if self.phase=="step":
            u = min((t-self.start)/4,.5) if not self.clear else min(.5+max(0,t-self.air-.6)/3,1.)
            name = ORDER[self.index%4]
            base = 2+3*(self.index%4)+1
            delta = pose(base+1.5*u)[name][0][-1]-pose(base)[name][0][-1]
            error = self.origin+delta-feet[leg]
            self.moment[leg] = np.clip(-error[2],-.02,.02)
            bend[leg] -= np.clip(900*delta[2]+300*error[2],0,24)
            if not self.clear:
                self.profile[leg] = ease((t-self.start)/3)
                if t-self.start>3 and predicted>.01:
                    self.release = min(110.,self.release+np.clip(self.force[leg],.4,1.1))
                bend[leg] -= self.release
            else:
                bend[leg] = self.lift_bend+(105-self.lift_bend)*ease((t-self.air-.6)/1.5)
                self.profile[leg] = self.air_profile*(1-ease((t-self.air-.6)/1.5))
            if not self.clear and self.force[leg]<.1 and feet[leg,2]>self.origin[2]+.004:
                self.clear = True
                self.lift_bend = self.bend[leg]
                self.air_profile = self.profile[leg]
                self.air = t
                self.takeoff = feet[leg].copy()
                print("PHASE",t,self.index,"airborne",flush=True)
            if self.clear:
                yaw[leg] -= np.clip(320*delta[0]+100*error[0],0,13)
                if self.landing is None and self.force[leg]>.4:
                    self.landing = feet[leg].copy()
                    print("LAND",t,"air displacement",self.landing-self.takeoff,
                          "prelift drift",self.takeoff-self.origin,flush=True)
                self.touch_samples = self.touch_samples+1 if self.force[leg]>.4 else 0
            stalled = not self.clear and self.release>=110 and self.force[leg]>.4
            if margin<=0 or min(self.force[support])<.1 or cog[2]<.055 or t-self.start>11 or stalled:
                print("PHASE guard",margin,self.force,cog,flush=True)
                self.enter("recover",t)
            elif (self.clear and u>=1 and self.touch_samples>=6
                  and self.landing[0]>self.takeoff[0]+.005
                  and feet[leg,0]>self.origin[0]+.005):
                self.index += 1
                self.anchors = feet.copy()
                self.enter("shift",t)
        if self.phase=="recover":
            self.profile = np.maximum(0,self.profile-.01)
            bend[:] = 105.
            yaw[:] = 0.
        self.bend += np.clip(bend-self.bend,-3.,3.)
        self.yaw += np.clip(yaw*[1,-1,1,-1]-self.yaw,-.2,.2)
        for i, drives in enumerate(self.drives):
            for j,(roll,turn) in enumerate(drives):
                k = (j+1)//2
                shape = (-22 if k<3 else 14 if k<9 else -9)
                roll.Set(float((self.bend[i]/11+self.profile[i]*shape)/(2 if j else 1)))
                turn.Set(float(self.yaw[i]*(1 if not j or j%2 else -1)))
