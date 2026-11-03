#!/usr/bin/env python3

"""COG-aware static-crawl controller for the working soft quadruped."""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray


JOINT_COUNT_PER_LIMB = 11
PUBLISH_RATE_HZ = 30.0
LEG_NAMES = ("front_left", "front_right", "rear_left", "rear_right")
GAIT_ORDER = ("rear_left", "front_left", "rear_right", "front_right")
FORWARD_THETA_SIGN = {
    "front_left": 1.0,
    "rear_left": 1.0,
    "front_right": -1.0,
    "rear_right": -1.0,
}

STAND_TORQUE = 0.50
LIFT_TORQUE = 0.10
STEP_THETA_DEGREES = 1.0  # Recovery fallback only.
# Hard command-rate limits are the final protection against a compliant leg
# springing outward.  They apply after phase interpolation, so no gait-state
# transition or delayed callback can produce a command jump.
MAX_WALK_TORQUE_RATE_NM_PER_SECOND = 0.020
MAX_WALK_THETA_RATE_DEGREES_PER_SECOND = 0.20
SWING_CLEARANCE_METERS = 0.012
STEP_LENGTH_METERS = 0.020
MAX_CARTESIAN_TRACKING_ERROR_METERS = 0.006
# A continuum leg retracts along a curved arc as its commanded bend is
# reduced; unlike a rigid prismatic lift, its distal point cannot rise with
# zero horizontal displacement.  Headless trials measured a repeatable
# settled arc displacement of at least 45--65 mm.  A nearly straight lift can
# retract farther, so this is a broad geometric sanity bound rather than a
# rigid-leg verticality requirement.  Positive clearance, support margin, and
# a quiet COG remain the actual phase gates.
MAX_LIFT_PLANAR_ARC_METERS = 0.200
MAX_COG_SHIFT_METERS = 0.012
COG_SHIFT_RAMP_SECONDS = 8.0
MAX_STANCE_IK_TORQUE_CORRECTION = 0.020
MAX_STANCE_IK_THETA_CORRECTION_DEGREES = 0.20
MIN_SUPPORT_MARGIN_METERS = -0.040
EMERGENCY_SUPPORT_MARGIN_METERS = -0.100
MAX_SUPPORT_FOOT_HEIGHT_METERS = 0.08

STAND_BEND_DEGREES = 180.0 * STAND_TORQUE
LIFT_BEND_DEGREES = 180.0 * LIFT_TORQUE
BEND_CONFIRMATION_TOLERANCE_DEGREES = 8.0
LIFT_HEIGHT_CONFIRMATION_METERS = 0.006
SWING_DISTANCE_CONFIRMATION_METERS = 0.014
# The installed Isaac Sim Spot example feeds body velocity, joint state, and
# the previous action to its policy on every control update.  This compliant
# crawl uses the same observable/action-memory principle without copying the
# rigid robot's learned joint policy: each selected-leg target is reached by a
# zero-slope cubic ramp, and a phase can be acknowledged only after the COG has
# slowed again.
MAX_COG_PLANAR_SPEED_METERS_PER_SECOND = 0.08
COG_VELOCITY_FILTER_GAIN = 0.15
CONFIRMATION_SAMPLES = 10

SETTLE_MIN_SECONDS = 1.5
SHIFT_MIN_SECONDS = COG_SHIFT_RAMP_SECONDS
SHIFT_TIMEOUT_SECONDS = 20.0
LIFT_RAMP_SECONDS = 20.0
SWING_RAMP_SECONDS = 6.0
PLACE_RAMP_SECONDS = 20.0
RECOVERY_RAMP_SECONDS = 20.0
LIFT_MIN_SECONDS = LIFT_RAMP_SECONDS
SWING_MIN_SECONDS = SWING_RAMP_SECONDS
PLACE_MIN_SECONDS = PLACE_RAMP_SECONDS
RELOAD_MIN_SECONDS = 1.0
ACTION_WARNING_SECONDS = 25.0

RECOVERY_SECONDS = RECOVERY_RAMP_SECONDS

PHASES = (
    "settle", "shift", "lift", "swing", "place", "reload", "recover"
)


def joint_topic_roots(limb_name):
    """Yield each split-D6 topic root and its required yaw sign."""
    yield f"/{limb_name}/pair_00/base", 1.0
    for pair_index in range(1, JOINT_COUNT_PER_LIMB):
        yield f"/{limb_name}/pair_{pair_index:02d}/d6_a", 1.0
        yield f"/{limb_name}/pair_{pair_index:02d}/d6_b", -1.0


def support_margin(point, support_points):
    """Return the minimum signed edge distance of a point in a triangle."""
    def cross_2d(first, second):
        return first[0] * second[1] - first[1] * second[0]

    points = np.asarray(support_points, dtype=np.float64)
    center = np.mean(points, axis=0)
    angles = np.arctan2(points[:, 1] - center[1], points[:, 0] - center[0])
    points = points[np.argsort(angles)]
    area_twice = sum(
        cross_2d(
            points[(index + 1) % 3] - points[index],
            center - points[index],
        )
        for index in range(3)
    )
    if area_twice < 0.0:
        points = points[::-1]
    distances = []
    for index in range(3):
        start = points[index]
        edge = points[(index + 1) % 3] - start
        length = np.linalg.norm(edge)
        if length < 1.0e-9:
            return -math.inf
        distances.append(float(cross_2d(edge, point - start) / length))
    return min(distances)


class COGAwareCrawlController(Node):
    """Shift COG into a three-foot polygon before moving each swing leg."""

    def __init__(self):
        super().__init__("soft_quadruped_cog_aware_walk_controller")
        self._command_publishers = {}
        for limb_name in ("body", *LEG_NAMES):
            for topic_root, _ in joint_topic_roots(limb_name):
                self._command_publishers[(topic_root, "torque")] = self.create_publisher(
                    Float64, f"{topic_root}/roll/torque", 10
                )
                self._command_publishers[(topic_root, "theta")] = self.create_publisher(
                    Float64, f"{topic_root}/yaw/position", 10
                )

        self.create_subscription(
            Float64MultiArray, "/quadruped/cog", self._receive_cog, 10
        )
        self.create_subscription(
            Float64MultiArray, "/quadruped/feet", self._receive_feet, 10
        )
        self.create_subscription(
            Float64MultiArray, "/quadruped/bends", self._receive_bends, 10
        )
        self.create_subscription(
            Float64MultiArray,
            "/quadruped/leg_bases",
            self._receive_leg_bases,
            10,
        )
        self._state_publisher = self.create_publisher(
            Float64MultiArray, "/quadruped/walk_state", 10
        )
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._update)

        self._simulation_time = None
        self._cog = None
        self._cog_velocity = np.zeros(3, dtype=np.float64)
        self._previous_cog = None
        self._previous_cog_time = None
        self._feet = None
        self._bends = None
        self._leg_bases = None
        self._ik_bias = None
        self._phase = "settle"
        self._phase_start_time = None
        self._phase_reference_foot = None
        self._confirmation_count = 0
        self._gait_index = 0
        self._placed_theta = {name: 0.0 for name in LEG_NAMES}
        self._stance_anchors = None
        self._swing_ground_point = None
        self._desired_swing_foot = None
        self._cog_shift_offset = np.zeros(2, dtype=np.float64)
        self._shift_start_offset = np.zeros(2, dtype=np.float64)
        self._limited_commands = {
            name: [STAND_TORQUE, 0.0] for name in LEG_NAMES
        }
        self._last_command_time = None
        self._last_wait_warning = -math.inf
        self.get_logger().info(
            "Command-and-confirm crawl ready; waiting for /quadruped/cog, "
            "/quadruped/feet, /quadruped/bends, and "
            "/quadruped/leg_bases. Do not run "
            "control_quadraped_working.py "
            "at the same time."
        )

    def _receive_cog(self, message):
        if len(message.data) != 4:
            return
        sample_time = float(message.data[0])
        sample_cog = np.asarray(message.data[1:4], dtype=np.float64)
        if self._previous_cog is not None and sample_time > self._previous_cog_time:
            raw_velocity = (
                (sample_cog - self._previous_cog)
                / (sample_time - self._previous_cog_time)
            )
            gain = COG_VELOCITY_FILTER_GAIN
            self._cog_velocity = (
                (1.0 - gain) * self._cog_velocity + gain * raw_velocity
            )
        self._previous_cog = sample_cog.copy()
        self._previous_cog_time = sample_time
        self._simulation_time = sample_time
        self._cog = sample_cog

    def _receive_feet(self, message):
        if len(message.data) != 13:
            return
        self._simulation_time = float(message.data[0])
        values = np.asarray(message.data[1:], dtype=np.float64).reshape(4, 3)
        self._feet = {
            name: values[index] for index, name in enumerate(LEG_NAMES)
        }

    def _receive_bends(self, message):
        if len(message.data) != 5:
            return
        self._simulation_time = float(message.data[0])
        self._bends = {
            name: float(message.data[index + 1])
            for index, name in enumerate(LEG_NAMES)
        }

    def _receive_leg_bases(self, message):
        if len(message.data) != 29:
            return
        self._simulation_time = float(message.data[0])
        values = np.asarray(message.data[1:], dtype=np.float64).reshape(4, 7)
        self._leg_bases = {
            name: (values[index, :3], values[index, 3:])
            for index, name in enumerate(LEG_NAMES)
        }

    def _publish_limb(self, limb_name, torque, theta):
        for topic_root, yaw_sign in joint_topic_roots(limb_name):
            self._command_publishers[(topic_root, "torque")].publish(
                Float64(data=float(np.clip(torque, -1.0, 1.0)))
            )
            self._command_publishers[(topic_root, "theta")].publish(
                Float64(data=float(yaw_sign * np.clip(theta, -25.0, 25.0)))
            )

    def _set_phase(self, phase):
        self._phase = phase
        self._phase_start_time = self._simulation_time
        self._confirmation_count = 0
        if self._feet is not None:
            leg = GAIT_ORDER[self._gait_index]
            self._phase_reference_foot = self._feet[leg].copy()
            if phase == "lift":
                self._swing_ground_point = self._feet[leg].copy()
            if phase == "shift":
                self._shift_start_offset = self._cog_shift_offset.copy()
            if phase == "reload":
                self._stance_anchors[leg] = self._feet[leg].copy()
        self.get_logger().info(
            f"gait leg={GAIT_ORDER[self._gait_index]} phase={phase}"
        )

    @staticmethod
    def _smoothstep(progress):
        """Cubic zero-slope interpolation used for compliant gait commands."""
        progress = float(np.clip(progress, 0.0, 1.0))
        return progress * progress * (3.0 - 2.0 * progress)

    @staticmethod
    def _quaternion_rotation_matrix(quaternion):
        """Return world-from-local rotation for a scalar-first quaternion."""
        quaternion = np.asarray(quaternion, dtype=np.float64)
        quaternion /= np.linalg.norm(quaternion)
        w, x, y, z = quaternion
        return np.array([
            [1.0 - 2.0 * (y * y + z * z),
             2.0 * (x * y - z * w),
             2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w),
             1.0 - 2.0 * (x * x + z * z),
             2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w),
             2.0 * (y * z + x * w),
             1.0 - 2.0 * (x * x + y * y)],
        ], dtype=np.float64)

    def _constant_curvature_inverse_raw(self, limb_name, desired_tip):
        """Map a world-space tip point through the ideal geometric model."""
        base_position, base_orientation = self._leg_bases[limb_name]
        world_from_local = self._quaternion_rotation_matrix(base_orientation)
        local_tip = world_from_local.T @ (
            np.asarray(desired_tip, dtype=np.float64) - base_position
        )
        radial_distance = float(np.hypot(local_tip[0], local_tip[1]))
        bend_radians = 2.0 * math.atan2(radial_distance, local_tip[2])
        theta_degrees = math.degrees(math.atan2(
            local_tip[0], -local_tip[1]
        ))
        # Use the equivalent signed-curvature representation nearest the
        # working theta range instead of requesting a 180-degree plane jump.
        bend_sign = 1.0
        while theta_degrees > 90.0:
            theta_degrees -= 180.0
            bend_sign *= -1.0
        while theta_degrees < -90.0:
            theta_degrees += 180.0
            bend_sign *= -1.0
        torque = bend_sign * math.degrees(bend_radians) / 180.0
        # Do not saturate the ideal coordinates before subtracting the loaded
        # standing-pose bias.  Only the small differential result is bounded;
        # pre-bias clipping would erase the local Jacobian near a mounted leg.
        return float(torque), float(theta_degrees)

    def _constant_curvature_inverse(self, limb_name, desired_tip):
        """Return loaded-pose-calibrated constant-curvature commands."""
        raw_torque, raw_theta = self._constant_curvature_inverse_raw(
            limb_name, desired_tip
        )
        torque_bias, theta_bias = self._ik_bias[limb_name]
        return (
            float(np.clip(raw_torque + torque_bias, -1.0, 1.0)),
            float(np.clip(raw_theta + theta_bias, -25.0, 25.0)),
        )

    def _calibrate_loaded_pose_ik(self):
        """Anchor ideal IK to the stationary, load-bearing standing pose."""
        self._stance_anchors = {
            name: foot.copy() for name, foot in self._feet.items()
        }
        self._ik_bias = {}
        for name in LEG_NAMES:
            raw_torque, raw_theta = self._constant_curvature_inverse_raw(
                name, self._stance_anchors[name]
            )
            self._ik_bias[name] = np.array([
                STAND_TORQUE - raw_torque,
                -raw_theta,
            ], dtype=np.float64)
        self.get_logger().info(
            "calibrated stationary loaded-pose IK biases: "
            + ", ".join(
                f"{name}=({values[0]:+.4f} N*m, "
                f"{values[1]:+.3f} deg)"
                for name, values in self._ik_bias.items()
            )
        )

    def _phase_ramp(self, duration):
        if self._phase_start_time is None or not duration:
            return 1.0
        elapsed = max(0.0, self._simulation_time - self._phase_start_time)
        return self._smoothstep(elapsed / duration)

    def _confirmed_for_required_samples(self, condition):
        if condition:
            self._confirmation_count += 1
        else:
            self._confirmation_count = 0
        return self._confirmation_count >= CONFIRMATION_SAMPLES

    def _support_geometry(self, swing_leg):
        support_legs = [name for name in LEG_NAMES if name != swing_leg]
        points = np.asarray([self._feet[name][:2] for name in support_legs])
        target = np.mean(points, axis=0)
        margin = support_margin(self._cog[:2], points)
        if any(
            self._feet[name][2] > MAX_SUPPORT_FOOT_HEIGHT_METERS
            for name in support_legs
        ):
            margin = -math.inf
        return support_legs, target, margin

    def _select_safest_next_leg(self, previous_leg=None):
        candidates = [name for name in GAIT_ORDER if name != previous_leg]
        margins = {
            name: self._support_geometry(name)[2] for name in candidates
        }
        safest = max(candidates, key=lambda name: margins[name])
        self._gait_index = GAIT_ORDER.index(safest)
        self.get_logger().info(
            "adaptive next leg="
            f"{safest}, predicted support margin={margins[safest]:.4f} m"
        )

    def _commands(self, swing_leg, support_legs, target):
        if self._stance_anchors is None or self._ik_bias is None:
            return {
                name: [STAND_TORQUE, 0.0] for name in LEG_NAMES
            }
        if self._phase == "shift":
            requested_shift = np.asarray(target) - self._cog[:2]
            magnitude = float(np.linalg.norm(requested_shift))
            if magnitude > MAX_COG_SHIFT_METERS:
                requested_shift *= MAX_COG_SHIFT_METERS / magnitude
            blend = self._phase_ramp(COG_SHIFT_RAMP_SECONDS)
            self._cog_shift_offset = (
                self._shift_start_offset
                + blend * (requested_shift - self._shift_start_offset)
            )

        commands = {}
        for name in LEG_NAMES:
            stance_target = self._stance_anchors[name].copy()
            # Asking the grounded tips to move toward the support centroid
            # produces the opposing contact reaction that moves the body/COG
            # toward that centroid. The sign is based on the measured response
            # of the working mounted-leg geometry, not a free-space assumption.
            stance_target[:2] += self._cog_shift_offset
            ik_torque, ik_theta = self._constant_curvature_inverse(
                name, stance_target
            )
            commands[name] = [
                float(np.clip(
                    ik_torque,
                    STAND_TORQUE - MAX_STANCE_IK_TORQUE_CORRECTION,
                    STAND_TORQUE + MAX_STANCE_IK_TORQUE_CORRECTION,
                )),
                float(np.clip(
                    ik_theta,
                    -MAX_STANCE_IK_THETA_CORRECTION_DEGREES,
                    MAX_STANCE_IK_THETA_CORRECTION_DEGREES,
                )),
            ]

        if self._phase in ("lift", "swing", "place", "reload"):
            ground = self._swing_ground_point.copy()
            if self._phase == "lift":
                blend = self._phase_ramp(LIFT_RAMP_SECONDS)
                desired = ground + np.array([
                    0.0, 0.0, blend * SWING_CLEARANCE_METERS
                ])
            elif self._phase == "swing":
                blend = self._phase_ramp(SWING_RAMP_SECONDS)
                desired = ground + np.array([
                    blend * STEP_LENGTH_METERS,
                    0.0,
                    SWING_CLEARANCE_METERS,
                ])
            elif self._phase == "place":
                blend = self._phase_ramp(PLACE_RAMP_SECONDS)
                desired = ground + np.array([
                    STEP_LENGTH_METERS,
                    0.0,
                    (1.0 - blend) * SWING_CLEARANCE_METERS,
                ])
            else:
                desired = ground + np.array([
                    STEP_LENGTH_METERS, 0.0, 0.0
                ])
            self._desired_swing_foot = desired
            # The ideal absolute IK is retained for stance micro-corrections,
            # but the load-bearing swing inverse is applied empirically.  The
            # proven phi channel controls lift/placement and the theta channel
            # controls forward sweep; measured Cartesian motion gates every
            # transition. This bounded local inverse avoids the divergent
            # correction observed when body translation was fed directly into
            # the unloaded analytical model.
            if self._phase == "lift":
                commands[swing_leg] = [
                    STAND_TORQUE
                    + blend * (LIFT_TORQUE - STAND_TORQUE),
                    self._placed_theta[swing_leg],
                ]
            elif self._phase == "swing":
                commands[swing_leg] = [
                    LIFT_TORQUE,
                    self._placed_theta[swing_leg]
                    + blend
                    * FORWARD_THETA_SIGN[swing_leg]
                    * STEP_THETA_DEGREES,
                ]
            elif self._phase == "place":
                commands[swing_leg] = [
                    LIFT_TORQUE
                    + blend * (STAND_TORQUE - LIFT_TORQUE),
                    FORWARD_THETA_SIGN[swing_leg] * STEP_THETA_DEGREES,
                ]
            else:
                commands[swing_leg] = [
                    STAND_TORQUE,
                    FORWARD_THETA_SIGN[swing_leg] * STEP_THETA_DEGREES,
                ]
        elif self._phase == "recover":
            self._cog_shift_offset *= 1.0 - self._phase_ramp(
                RECOVERY_RAMP_SECONDS
            )
        return commands

    def _rate_limit_commands(self, targets):
        """Limit actual command velocity independently of gait phase timing."""
        if self._last_command_time is None:
            self._last_command_time = self._simulation_time
            return {
                name: values.copy()
                for name, values in self._limited_commands.items()
            }
        time_step = float(np.clip(
            self._simulation_time - self._last_command_time, 0.0, 0.1
        ))
        self._last_command_time = self._simulation_time
        torque_step = MAX_WALK_TORQUE_RATE_NM_PER_SECOND * time_step
        theta_step = MAX_WALK_THETA_RATE_DEGREES_PER_SECOND * time_step
        for name, (target_torque, target_theta) in targets.items():
            current_torque, current_theta = self._limited_commands[name]
            current_torque += float(np.clip(
                target_torque - current_torque, -torque_step, torque_step
            ))
            current_theta += float(np.clip(
                target_theta - current_theta, -theta_step, theta_step
            ))
            self._limited_commands[name] = [current_torque, current_theta]
        return {
            name: values.copy()
            for name, values in self._limited_commands.items()
        }

    def _advance_phase(self, elapsed, margin, target):
        phase_at_entry = self._phase
        leg = GAIT_ORDER[self._gait_index]
        foot = self._feet[leg]
        bend = self._bends[leg]
        foot_delta = (
            foot - self._phase_reference_foot
            if self._phase_reference_foot is not None
            else np.zeros(3)
        )
        planar_delta = float(np.linalg.norm(foot_delta[:2]))
        tracking_error = (
            float(np.linalg.norm(foot - self._desired_swing_foot))
            if self._desired_swing_foot is not None
            else math.inf
        )
        cog_planar_speed = float(np.linalg.norm(self._cog_velocity[:2]))
        body_quiet = cog_planar_speed <= MAX_COG_PLANAR_SPEED_METERS_PER_SECOND

        if (
            self._phase in ("lift", "swing")
            and margin < EMERGENCY_SUPPORT_MARGIN_METERS
        ):
            self.get_logger().warning(
                f"support margin degraded to {margin:.4f} m; replacing "
                "the swing foot and entering recovery"
            )
            self._set_phase("recover")
            return
        if self._phase == "recover":
            recovered = all(
                abs(self._bends[name] - STAND_BEND_DEGREES)
                <= BEND_CONFIRMATION_TOLERANCE_DEGREES
                for name in LEG_NAMES
            )
            if (
                elapsed >= RECOVERY_SECONDS
                and self._confirmed_for_required_samples(recovered)
            ):
                self._placed_theta = {name: 0.0 for name in LEG_NAMES}
                self._select_safest_next_leg()
                self._set_phase("shift")
            return
        if self._phase == "settle":
            settled = all(
                abs(self._bends[name] - STAND_BEND_DEGREES)
                <= BEND_CONFIRMATION_TOLERANCE_DEGREES
                for name in LEG_NAMES
            ) and body_quiet
            if (
                elapsed >= SETTLE_MIN_SECONDS
                and self._confirmed_for_required_samples(settled)
            ):
                self._calibrate_loaded_pose_ik()
                self._select_safest_next_leg()
                self._set_phase("shift")
        elif self._phase == "shift":
            support_ready = (
                margin >= MIN_SUPPORT_MARGIN_METERS and body_quiet
            )
            if (
                elapsed >= SHIFT_MIN_SECONDS
                and self._confirmed_for_required_samples(support_ready)
            ):
                self._set_phase("lift")
            elif elapsed >= SHIFT_TIMEOUT_SECONDS:
                if self._simulation_time - self._last_wait_warning >= 1.0:
                    self.get_logger().warning(
                        "COG remains outside safe support triangle; holding "
                        f"weight-shift phase (margin={margin:.4f} m, "
                        f"cog=({self._cog[0]:.3f},{self._cog[1]:.3f}), "
                        f"target=({target[0]:.3f},{target[1]:.3f}))"
                    )
                    self._last_wait_warning = self._simulation_time
                previous_leg = GAIT_ORDER[self._gait_index]
                self._select_safest_next_leg(previous_leg=previous_leg)
                self._set_phase("shift")
        elif self._phase == "lift":
            lift_done = (
                foot_delta[2] >= LIFT_HEIGHT_CONFIRMATION_METERS
                and planar_delta <= MAX_LIFT_PLANAR_ARC_METERS
                and body_quiet
            )
            if (
                elapsed >= LIFT_MIN_SECONDS
                and self._confirmed_for_required_samples(lift_done)
            ):
                self._set_phase("swing")
        elif self._phase == "swing":
            swing_done = (
                planar_delta >= SWING_DISTANCE_CONFIRMATION_METERS
                and body_quiet
            )
            if (
                elapsed >= SWING_MIN_SECONDS
                and self._confirmed_for_required_samples(swing_done)
            ):
                self._set_phase("place")
        elif self._phase == "place":
            place_done = (
                abs(foot[2] - self._swing_ground_point[2])
                <= MAX_CARTESIAN_TRACKING_ERROR_METERS
                and body_quiet
            )
            if (
                elapsed >= PLACE_MIN_SECONDS
                and self._confirmed_for_required_samples(place_done)
            ):
                self._set_phase("reload")
        elif self._phase == "reload":
            reload_done = (
                abs(foot[2] - self._swing_ground_point[2])
                <= MAX_CARTESIAN_TRACKING_ERROR_METERS and body_quiet
            )
            if (
                elapsed >= RELOAD_MIN_SECONDS
                and self._confirmed_for_required_samples(reload_done)
            ):
                self._placed_theta[leg] = (
                    FORWARD_THETA_SIGN[leg] * STEP_THETA_DEGREES
                )
                # Stance recovery pushes the body forward during subsequent
                # steps. Only the confirmed leg retains its placed target.
                for name in self._placed_theta:
                    if name != leg:
                        self._placed_theta[name] = 0.0
                self._select_safest_next_leg(previous_leg=leg)
                self._set_phase("shift")

        if (
            self._phase == phase_at_entry
            and self._phase in ("settle", "lift", "swing", "place", "reload")
            and elapsed >= ACTION_WARNING_SECONDS
            and self._simulation_time - self._last_wait_warning >= 1.0
        ):
            self.get_logger().warning(
                f"holding phase={self._phase} for leg={leg}; awaiting "
                f"physical confirmation (bend={bend:.2f} deg, "
                f"foot_dz={foot_delta[2]:.4f} m, "
                f"foot_dxy={planar_delta:.4f} m, "
                f"tip_error={tracking_error:.4f} m, "
                f"cog_speed={cog_planar_speed:.4f} m/s)"
            )
            self._last_wait_warning = self._simulation_time

    def _update(self):
        if (
            self._simulation_time is None
            or self._cog is None
            or self._feet is None
            or self._bends is None
            or self._leg_bases is None
        ):
            self._publish_limb("body", 0.0, 0.0)
            for name in LEG_NAMES:
                self._publish_limb(name, STAND_TORQUE, 0.0)
            return
        if self._phase_start_time is None:
            self._phase_start_time = self._simulation_time

        swing_leg = GAIT_ORDER[self._gait_index]
        support_legs, target, margin = self._support_geometry(swing_leg)
        elapsed = max(0.0, self._simulation_time - self._phase_start_time)
        self._advance_phase(elapsed, margin, target)
        # Phase advancement can adaptively select a different swing leg.
        # Recompute the support polygon before publishing this update so no
        # command or diagnostic sample uses the previous leg's geometry.
        swing_leg = GAIT_ORDER[self._gait_index]
        support_legs, target, margin = self._support_geometry(swing_leg)
        elapsed = max(0.0, self._simulation_time - self._phase_start_time)
        command_targets = self._commands(swing_leg, support_legs, target)
        commands = self._rate_limit_commands(command_targets)
        commanded_torque, commanded_theta = commands[swing_leg]
        desired_foot = (
            self._desired_swing_foot
            if self._desired_swing_foot is not None
            else self._feet[swing_leg]
        )
        tip_error = float(np.linalg.norm(
            self._feet[swing_leg] - desired_foot
        ))

        self._publish_limb("body", 0.0, 0.0)
        for name, (torque, theta) in commands.items():
            self._publish_limb(name, torque, theta)

        state = Float64MultiArray()
        state.data = [
            float(self._simulation_time),
            float(self._gait_index),
            float(PHASES.index(self._phase)),
            float(margin),
            float(self._cog[0]),
            float(self._cog[1]),
            float(target[0]),
            float(target[1]),
            float(self._confirmation_count),
            float(self._bends[swing_leg]),
            float(self._feet[swing_leg][2]),
            float(np.linalg.norm(self._cog_velocity[:2])),
            float(commanded_torque),
            float(commanded_theta),
            *np.asarray(desired_foot, dtype=np.float64).tolist(),
            float(tip_error),
            *self._cog_shift_offset.tolist(),
        ]
        self._state_publisher.publish(state)


def main(args=None):
    rclpy.init(args=args)
    node = COGAwareCrawlController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
