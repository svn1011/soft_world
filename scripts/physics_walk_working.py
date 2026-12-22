"""Internal bending moments on the existing quadruped. SI units except USD angles."""
import numpy as np
from control_quadraped_walk_working import support_margin


class Walker:
    def __init__(self, disks, links):
        self.disks = disks
        self.views = [*disks.values(), *links]
        self.names = list(disks)[1:]
        self.force = np.zeros(4)
        self.phase = "settle"
        self.index = 0
        self.shift = 0.
        self.theta = np.zeros(4)
        self.commands = np.full(4, .5)
        self.start = 0.
        self.count = 0
        self.velocity = 0.

    def transition(self, phase, t):
        self.phase, self.start, self.count = phase, t, 0
        print("PHASE", t, self.index, phase, flush=True)

    def control(self, t, dt):
        leg = (2,0,3,1)[self.index%4]
        stance = np.arange(4) != leg
        margin = support_margin(self.cog[:2], self.feet[stance,:2])
        loaded = np.all(self.force[stance] > .18)
        elapsed = t-self.start
        foot = self.feet[leg]
        if self.phase == "settle":
            if t >= 5 and np.min(self.force) > .5 and self.cog[2] > .06:
                self.transition("shift", t)
            return
        if self.phase in ("lift","swing","place") and (
                margin < .0008 or not loaded or self.cog[2] < .06
                or abs(self.velocity) > .012 or elapsed > 6):
            self.transition("recover", t)
        targets = np.full(4,.5)
        if self.phase == "shift":
            direction = 1 if leg >= 2 else -1
            self.shift = np.clip(self.shift+direction*dt*np.clip(
                (.005-margin)*800,-2,2),-5,5)
            self.count = self.count+1 if loaded and margin > .0035 else 0
            if self.count >= 10:
                self.ground = foot.copy()
                self.transition("lift",t)
        if self.phase == "recover":
            self.shift -= np.clip(self.shift,-dt*4,dt*4)
        # Brake fore-aft tipping while the load moves between feet.
        angles = np.full(4,np.clip(self.shift-180*self.velocity,-5,5))
        if self.phase == "lift":
            targets[leg] = .41
            if self.force[leg] < .05 and foot[2] > self.ground[2]+.004:
                self.unload = self.commands[leg]
                self.transition("swing",t)
            elif t-self.start > 1.8:
                self.transition("recover",t)
        if self.phase in ("swing","place"):
            angles[leg] -= 5
            if self.phase == "swing":
                targets[leg] = self.unload
                if t-self.start >= 1.4 and foot[0] > self.ground[0]+.002:
                    self.transition("place",t)
            elif self.force[leg] > .4 and self.commands[leg] >= .499:
                self.count += 1
                if self.count >= 6:
                    self.index += 1
                    self.transition("shift",t)
        self.theta += np.clip(angles*[1,-1,1,-1]-self.theta,-4*dt,4*dt)
        self.commands += np.clip(targets-self.commands,-.06*dt,.06*dt)

    def step(self, frame, dt):
        t = frame*dt
        if frame % 4 == 0:
            mass = np.concatenate([v.get_masses().reshape(-1) for v in self.views])
            pos = np.concatenate([v.get_world_poses()[0] for v in self.views])
            cog = np.average(pos, axis=0, weights=mass)
            if frame:
                self.velocity = .65*self.velocity+.35*(cog[0]-self.cog[0])/(4*dt)
            self.cog = cog
            self.feet = pos[23:60:12]
            self.control(t, 4*dt)
            if frame % 120 == 0:
                print("GAIT", t, self.cog.round(4), self.force.round(2),
                      self.feet.round(3).flatten(), flush=True)
        for i, name in enumerate(self.names):
            torque = self.commands[i]
            view = self.disks[name]
            if frame:
                self.force[i] += .15*(view.get_net_contact_forces(dt=dt)[-1,2]-self.force[i])
            q = view.get_world_poses()[1][:-1]
            w,x,y,z = q.T
            axes = np.column_stack((1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)))
            moments = np.zeros((12,3), dtype=np.float32)
            moments[1:] += torque*axes
            moments[:-1] -= torque*axes
            if t > 4:
                view.apply_forces_and_torques_at_pos(torques=moments*.1)
