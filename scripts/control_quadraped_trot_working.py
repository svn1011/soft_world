#!/usr/bin/env python3
"""Experimental diagonal-pair trot with four-foot transfer and latched recovery.

Foot heights are contact proxies, not measured contact forces. This is a
bounded gait experiment, not a validated dynamic balance controller.
"""
import math
import numpy as np
import rclpy
from std_msgs.msg import Float64MultiArray
from control_quadraped_walk_working import (
    COGAwareCrawlController, LEG_NAMES, STAND_TORQUE, FORWARD_THETA_SIGN,
)

PAIRS = (("front_left", "rear_right"), ("front_right", "rear_left"))


def diagonal_distance(point, first, second):
    edge = second - first
    squared = float(edge @ edge)
    if squared < 1e-10:
        return math.inf
    fraction = np.clip(float((point - first) @ edge) / squared, 0.0, 1.0)
    return float(np.linalg.norm(point - first - fraction * edge))


class DiagonalTrotController(COGAwareCrawlController):
    def __init__(self):
        super().__init__()
        self._trot_phase = "settle"
        self._pair = 0
        self._started = None
        self._last_sample = None
        self._ground = None
        self._height = None
        self._count = 0
        self._trot_state = self.create_publisher(
            Float64MultiArray, "/quadruped/trot_state", 10)
        self.get_logger().info("Experimental diagonal trot; stop manual/crawl publishers first.")

    def _transition(self, phase):
        self._trot_phase = phase
        self._started = self._simulation_time
        self._count = 0
        self.get_logger().info(f"trot pair={self._pair} phase={phase}")

    def _update(self):
        if any(value is None for value in
               (self._cog, self._feet, self._bends, self._simulation_time)):
            return
        # Count physical feedback frames, not repeated wall-clock callbacks.
        if self._simulation_time == self._last_sample:
            return
        self._last_sample = self._simulation_time
        if self._started is None:
            self._started = self._simulation_time
        elapsed = self._simulation_time - self._started
        swing = PAIRS[self._pair]
        support = PAIRS[1 - self._pair]
        distance = diagonal_distance(self._cog[:2],
                                    self._feet[support[0]][:2],
                                    self._feet[support[1]][:2])
        speed = float(np.linalg.norm(self._cog_velocity[:2]))
        quiet = speed < 0.015
        standing = all(abs(self._bends[n] - 90.0) < 8.0 for n in LEG_NAMES)
        if self._ground is not None and self._trot_phase not in ("settle", "recover"):
            unsafe = (distance > 0.025 or speed > 0.06
                      or self._cog[2] < self._height - 0.020
                      or any(self._feet[n][2] > self._ground[n] + 0.005
                             for n in support))
            if unsafe:
                self.get_logger().warning("Balance guard: returning to stance; restart required.")
                self._transition("recover")
        phase = self._trot_phase
        if phase in ("settle", "transfer"):
            ready = standing and quiet and distance < 0.010
            if self._ground is not None:
                ready = ready and all(abs(self._feet[n][2] - self._ground[n]) < 0.003
                                      for n in LEG_NAMES)
            self._count = self._count + 1 if ready else 0
            if elapsed >= 5.0 and self._count >= 15:
                self._ground = {n: float(self._feet[n][2]) for n in LEG_NAMES}
                self._height = float(self._cog[2])
                self._transition("lift")
        elif phase in ("lift", "swing", "place"):
            duration = {"lift": 10.0, "swing": 6.0, "place": 10.0}[phase]
            if phase == "lift":
                ready = all(self._feet[n][2] > self._ground[n] + 0.0015 for n in swing)
            elif phase == "swing":
                ready = all(self._feet[n][2] > self._ground[n] + 0.0015 for n in swing)
            else:
                ready = all(abs(self._feet[n][2] - self._ground[n]) < 0.003 for n in swing)
            self._count = self._count + 1 if ready and quiet else 0
            if elapsed >= duration and self._count >= 15:
                if phase == "place":
                    self._pair = 1 - self._pair
                self._transition({"lift": "swing", "swing": "place", "place": "transfer"}[phase])
            elif elapsed > duration + 10.0:
                self._transition("recover")
        phase = self._trot_phase
        elapsed = self._simulation_time - self._started
        commands = {n: [STAND_TORQUE, 0.0] for n in LEG_NAMES}
        if phase in ("lift", "swing", "place"):
            blend = self._smoothstep(elapsed / (6.0 if phase == "swing" else 10.0))
            torque = (0.50 - 0.10 * blend if phase == "lift" else
                      0.40 + 0.10 * blend if phase == "place" else 0.40)
            sweep = 0.5 * (blend if phase == "swing" else 1.0 if phase == "place" else 0.0)
            for n in PAIRS[self._pair]:
                commands[n] = [torque, FORWARD_THETA_SIGN[n] * sweep]
        self._publish_limb("body", 0.0, 0.0)
        for n, (torque, theta) in self._rate_limit_commands(commands).items():
            self._publish_limb(n, torque, theta)
        self._trot_state.publish(Float64MultiArray(data=[
            float(self._simulation_time), float(self._pair),
            float(("settle", "lift", "swing", "place", "transfer", "recover").index(phase)),
            distance, speed, float(self._count)]))


def main():
    rclpy.init()
    node = DiagonalTrotController()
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
