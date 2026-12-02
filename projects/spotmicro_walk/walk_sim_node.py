#!/usr/bin/env python3
"""Run the repository MuJoCo bridge with a physically consistent reset target.

The upstream bridge resets all joint positions and actuator controls to zero, but
an absent proportional servo command is later interpreted as each servo's
calibrated center angle.  On the first simulation step that mismatch produces a
large impulse.  Seed proportional commands that correspond to the actual 0 rad
reset pose before ROS begins spinning; normal repository commands take over as
soon as they arrive.
"""

import math
import time

import mujoco
import rclpy
from spot_micro_mujoco_sim.mujoco_sim_node import SpotMicroMujocoSim
from std_msgs.msg import Bool


class WalkMujocoSim(SpotMicroMujocoSim):
    def __init__(self) -> None:
        self._stand_warmup_until = 0.0
        self._warmup_released = True
        self._instability_logged = False
        self._pending_servo_commands: dict[int, float] = {}
        super().__init__()
        max_angle_deg = math.degrees(self.servo_max_angle_rad)
        # Verified neutral stand produced by the Cometyang IK with the project
        # geometry. Starting here keeps MuJoCo and RViz visually synchronized
        # before the controller receives its first command.
        initial_joint_deg = {
            "front_right_shoulder": 0.0,
            "front_right_leg": 53.9,
            "front_right_foot": -102.1,
            "rear_right_shoulder": 0.0,
            "rear_right_leg": 57.9,
            "rear_right_foot": -102.3,
            "front_left_shoulder": 0.0,
            "front_left_leg": 53.9,
            "front_left_foot": -102.1,
            "rear_left_shoulder": 0.0,
            "rear_left_leg": 57.9,
            "rear_left_foot": -102.3,
        }
        for servo_name, default in self.DEFAULT_SERVO_CONFIG.items():
            config = self._get_servo_cfg(servo_name) or default
            sign = float(self.get_parameter(f"joint_signs.{servo_name}").value)
            center_deg = float(config["center_angle_deg"])
            joint_name = self.SERVO_TO_JOINT[servo_name]
            joint_deg = initial_joint_deg[joint_name]
            kinematic_deg = joint_deg / sign
            self.servo_commands[int(config["num"])] = (
                kinematic_deg - center_deg
            ) / max_angle_deg

            qpos_address = self.joint_qposadr[joint_name]
            joint_rad = math.radians(joint_deg)
            self.data.qpos[qpos_address] = joint_rad
            actuator_id = self.actuator_ids.get(f"{joint_name}_actuator")
            if actuator_id is not None:
                self.data.ctrl[actuator_id] = joint_rad
        mujoco.mj_forward(self.model, self.data)
        # Derive the free-body height from the actual foot geometry instead of
        # relying on a hand-tuned initial_body_z that becomes stale whenever the
        # MJCF dimensions change.
        toe_bottoms = []
        for name in (
            "front_left_toe", "front_right_toe",
            "rear_left_toe", "rear_right_toe",
        ):
            geom = self.model.geom(name)
            toe_bottoms.append(float(self.data.geom_xpos[geom.id][2] - geom.size[0]))
        self.data.qpos[2] += 0.002 - min(toe_bottoms)
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)
        self.create_subscription(Bool, "/stand_cmd", self._stand_command, 10)
        self.get_logger().info(
            f"Initialized MuJoCo and actuator targets in the Cometyang stand pose "
            f"at body_z={self.data.qpos[2]:.3f}"
        )

    def _stand_command(self, msg: Bool) -> None:
        if not msg.data or self._stand_warmup_until > 0.0:
            return
        self._stand_warmup_until = time.monotonic() + 6.0
        self._warmup_released = False
        self.get_logger().info("Holding base while Cometyang reaches its stand pose")

    def _servos_proportional_callback(self, msg) -> None:
        """Hide the controller's internal idle-to-stand synchronization.

        MuJoCo already starts in the verified stand pose. While the Cometyang
        controller advances its internal filtered transition from Idle to Stand,
        retain only its latest targets instead of visibly moving the model down
        through the idle pose.
        """
        if self._stand_warmup_until > 0.0 and not self._warmup_released:
            for servo in msg.servos:
                self._pending_servo_commands[servo.servo] = servo.value
            return
        super()._servos_proportional_callback(msg)

    def _sim_step(self) -> None:
        super()._sim_step()
        if self._stand_warmup_until <= 0.0:
            return

        now = time.monotonic()
        if now < self._stand_warmup_until:
            # The controller was designed for real hardware already resting on
            # the floor. Hold the simulated free body clear of contact while its
            # rate-limited startup transition establishes the same joint pose.
            self.data.qpos[0:7] = (0.0, 0.0, 0.25, 1.0, 0.0, 0.0, 0.0)
            self.data.qvel[0:6] = 0.0
            mujoco.mj_forward(self.model, self.data)
            return

        if not self._warmup_released:
            if self._pending_servo_commands:
                self.servo_commands.update(self._pending_servo_commands)
                self._pending_servo_commands.clear()
            mujoco.mj_forward(self.model, self.data)
            toe_bottoms = []
            for name in (
                "front_left_toe", "front_right_toe",
                "rear_left_toe", "rear_right_toe",
            ):
                geom = self.model.geom(name)
                toe_bottoms.append(float(self.data.geom_xpos[geom.id][2] - geom.size[0]))
            self.data.qpos[2] += 0.002 - min(toe_bottoms)
            self.data.qvel[:] = 0.0
            mujoco.mj_forward(self.model, self.data)
            self._warmup_released = True
            pose = []
            for joint_name in self.SERVO_TO_JOINT.values():
                qpos = self.data.qpos[self.joint_qposadr[joint_name]]
                actuator_id = self.actuator_ids[f"{joint_name}_actuator"]
                pose.append(
                    f"{joint_name}={math.degrees(qpos):.1f}/"
                    f"{math.degrees(self.data.ctrl[actuator_id]):.1f}"
                )
            self.get_logger().info(
                f"Stand warmup complete; physics released at body_z={self.data.qpos[2]:.3f}; "
                "joint/target deg: " + ", ".join(pose)
            )

        if self._warmup_released and not self._instability_logged:
            rotation = self.data.xmat[self.model.body("base_link").id].reshape(3, 3)
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(rotation[2, 2])))))
            if tilt > 35.0 or self.data.qpos[2] < 0.10:
                state = []
                for joint_name in self.SERVO_TO_JOINT.values():
                    qpos = self.data.qpos[self.joint_qposadr[joint_name]]
                    actuator_id = self.actuator_ids[f"{joint_name}_actuator"]
                    state.append(
                        f"{joint_name}={math.degrees(qpos):.1f}/"
                        f"{math.degrees(self.data.ctrl[actuator_id]):.1f}"
                    )
                self._instability_logged = True
                self.get_logger().warning(
                    f"Instability detected z={self.data.qpos[2]:.3f} tilt={tilt:.1f}; "
                    "joint/target deg: " + ", ".join(state)
                )


def main() -> None:
    rclpy.init()
    node = WalkMujocoSim()
    try:
        if node.get_parameter("use_mujoco_viewer").value:
            import mujoco.viewer

            node.get_logger().info("Opening native MuJoCo viewer")
            with mujoco.viewer.launch_passive(node.model, node.data) as viewer:
                while rclpy.ok() and viewer.is_running():
                    rclpy.spin_once(node, timeout_sec=0.001)
                    viewer.sync()
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
