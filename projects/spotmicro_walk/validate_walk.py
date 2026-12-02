#!/usr/bin/env python3
"""Command and measure the full Cometyang walk in the ROS 2 MuJoCo bridge."""

from __future__ import annotations

import argparse
import math
import time

import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage


JOINTS = (
    "front_left_shoulder", "front_left_leg", "front_left_foot",
    "front_right_shoulder", "front_right_leg", "front_right_foot",
    "rear_left_shoulder", "rear_left_leg", "rear_left_foot",
    "rear_right_shoulder", "rear_right_leg", "rear_right_foot",
)
TOES = ("front_left_toe", "front_right_toe", "rear_left_toe", "rear_right_toe")
class WalkValidator(Node):
    def __init__(self, model_path: str, speed: float, duration: float) -> None:
        super().__init__("spotmicro_walk_validator")
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.speed = speed
        self.duration = duration
        self.base: TransformStamped | None = None
        self.joints: dict[str, float] = {}
        self.stage = "waiting"
        self.stage_started = time.monotonic()
        self.samples = 0
        self.min_z = math.inf
        self.max_tilt_deg = 0.0
        self.min_toe_distance = math.inf
        self.final_x = 0.0
        self.start_x: float | None = None
        self.walk_started: float | None = None
        self.first_unstable_s: float | None = None
        self.prewalk_state = "unavailable"

        self.stand_pub = self.create_publisher(Bool, "/stand_cmd", 1)
        self.walk_pub = self.create_publisher(Bool, "/walk_cmd", 1)
        self.vel_pub = self.create_publisher(Twist, "/cmd_vel", 1)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 20)
        self.create_timer(0.02, self.tick)

    def on_joints(self, msg: JointState) -> None:
        self.joints.update(zip(msg.name, msg.position))

    def on_tf(self, msg: TFMessage) -> None:
        for transform in msg.transforms:
            if transform.header.frame_id == "world" and transform.child_frame_id == "base_link":
                self.base = transform

    @staticmethod
    def true_msg() -> Bool:
        msg = Bool()
        msg.data = True
        return msg

    def publish_velocity(self, x: float) -> None:
        msg = Twist()
        msg.linear.x = x
        self.vel_pub.publish(msg)

    def measure(self) -> None:
        if self.base is None or not all(name in self.joints for name in JOINTS):
            return
        t = self.base.transform
        q = t.rotation
        self.data.qpos[:7] = (t.translation.x, t.translation.y, t.translation.z, q.w, q.x, q.y, q.z)
        for name in JOINTS:
            joint_id = self.model.joint(name).id
            self.data.qpos[self.model.jnt_qposadr[joint_id]] = self.joints[name]
        mujoco.mj_forward(self.model, self.data)

        quat = np.array([q.w, q.x, q.y, q.z], dtype=float)
        matrix = np.empty(9)
        mujoco.mju_quat2Mat(matrix, quat)
        matrix = matrix.reshape(3, 3)
        tilt = math.degrees(math.acos(float(np.clip(matrix[2, 2], -1.0, 1.0))))
        toe_positions = [self.data.geom(name).xpos.copy() for name in TOES]
        toe_distance = min(
            float(np.linalg.norm(toe_positions[i] - toe_positions[j]))
            for i in range(4) for j in range(i + 1, 4)
        )
        if self.start_x is None:
            self.start_x = t.translation.x
        self.final_x = t.translation.x
        self.samples += 1
        self.min_z = min(self.min_z, t.translation.z)
        self.max_tilt_deg = max(self.max_tilt_deg, tilt)
        self.min_toe_distance = min(self.min_toe_distance, toe_distance)
        if self.walk_started is not None and self.first_unstable_s is None:
            if t.translation.z < 0.10 or tilt > 35.0 or toe_distance < 0.045:
                self.first_unstable_s = time.monotonic() - self.walk_started

    def tick(self) -> None:
        elapsed = time.monotonic() - self.stage_started
        if self.stage == "waiting":
            if self.count_subscribers("/stand_cmd") and self.count_subscribers("/cmd_vel"):
                self.stand_pub.publish(self.true_msg())
                self.stage = "standing"
                self.stage_started = time.monotonic()
        elif self.stage == "standing":
            self.measure()
            if elapsed >= 7.0:
                if self.base is not None:
                    q = self.base.transform.rotation
                    quat = np.array([q.w, q.x, q.y, q.z], dtype=float)
                    matrix = np.empty(9)
                    mujoco.mju_quat2Mat(matrix, quat)
                    tilt = math.degrees(math.acos(float(np.clip(matrix.reshape(3, 3)[2, 2], -1.0, 1.0))))
                    joint_text = ",".join(f"{math.degrees(self.joints.get(name, math.nan)):.1f}" for name in JOINTS)
                    self.prewalk_state = (
                        f"z={self.base.transform.translation.z:.4f} tilt={tilt:.2f} "
                        f"joints_deg=[{joint_text}]"
                    )
                self.walk_pub.publish(self.true_msg())
                self.stage = "walking"
                self.stage_started = time.monotonic()
                self.walk_started = self.stage_started
                # Walking metrics must not include the preceding stand transition.
                self.samples = 0
                self.min_z = math.inf
                self.max_tilt_deg = 0.0
                self.min_toe_distance = math.inf
                self.start_x = None
                self.final_x = 0.0
                self.first_unstable_s = None
        elif self.stage == "walking":
            self.publish_velocity(self.speed)
            self.measure()
            if elapsed >= self.duration:
                self.publish_velocity(0.0)
                self.stand_pub.publish(self.true_msg())
                self.stage = "done"

    def result(self) -> tuple[bool, str]:
        distance = self.final_x - (self.start_x or self.final_x)
        passed = (
            self.samples >= max(10, int(self.duration * 20))
            and self.min_z >= 0.10
            and self.max_tilt_deg <= 35.0
            and self.min_toe_distance >= 0.045
            and distance >= 0.02
        )
        summary = (
            f"samples={self.samples} min_base_z={self.min_z:.4f}m "
            f"max_tilt={self.max_tilt_deg:.2f}deg min_toe_distance={self.min_toe_distance:.4f}m "
            f"forward_distance={distance:.4f}m first_unstable={self.first_unstable_s} "
            f"prewalk=({self.prewalk_state}) result={'PASS' if passed else 'FAIL'}"
        )
        return passed, summary


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True)
    parser.add_argument("--speed", type=float, default=0.03)
    parser.add_argument("--duration", type=float, default=20.0)
    args = parser.parse_args()
    rclpy.init()
    node = WalkValidator(args.model, args.speed, args.duration)
    deadline = time.monotonic() + args.duration + 15.0
    try:
        while rclpy.ok() and node.stage != "done" and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        passed, summary = node.result()
        print(summary)
        return 0 if passed else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
