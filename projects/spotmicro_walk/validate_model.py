#!/usr/bin/env python3
"""Headless static-stand validation for the calibrated SpotMicro MJCF."""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import mujoco
import numpy as np


STAND_DEG = {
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
TOES = tuple(f"{corner}_toe" for corner in ("front_left", "front_right", "rear_left", "rear_right"))


def initialize_stand(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    for joint_name, angle_deg in STAND_DEG.items():
        joint = model.joint(joint_name)
        angle = math.radians(angle_deg)
        data.qpos[joint.qposadr[0]] = angle
        actuator = model.actuator(f"{joint_name}_actuator")
        data.ctrl[actuator.id] = angle
    mujoco.mj_forward(model, data)
    bottoms = [data.geom_xpos[model.geom(name).id, 2] - model.geom(name).size[0] for name in TOES]
    data.qpos[2] += 0.002 - min(bottoms)
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("model", type=Path)
    parser.add_argument("--seconds", type=float, default=20.0)
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(args.model.resolve()))
    data = mujoco.MjData(model)
    initialize_stand(model, data)

    base = model.body("base_link").id
    initial_xy = data.qpos[:2].copy()
    min_z = float(data.qpos[2])
    max_tilt = 0.0
    max_joint_error = 0.0
    max_actuator_force = 0.0
    bad_floor_contacts: set[str] = set()
    robot_contacts: set[tuple[str, str]] = set()

    steps = round(args.seconds / model.opt.timestep)
    for _ in range(steps):
        mujoco.mj_step(model, data)
        min_z = min(min_z, float(data.qpos[2]))
        rotation = data.xmat[base].reshape(3, 3)
        tilt = math.degrees(math.acos(np.clip(rotation[2, 2], -1.0, 1.0)))
        max_tilt = max(max_tilt, tilt)
        max_actuator_force = max(max_actuator_force, float(np.max(np.abs(data.actuator_force))))
        for joint_name in STAND_DEG:
            joint = model.joint(joint_name)
            actuator = model.actuator(f"{joint_name}_actuator")
            max_joint_error = max(
                max_joint_error,
                abs(float(data.qpos[joint.qposadr[0]] - data.ctrl[actuator.id])),
            )
        for contact in data.contact:
            first = model.geom(contact.geom1).name
            second = model.geom(contact.geom2).name
            names = {first, second}
            if "floor" in names:
                other = next(iter(names - {"floor"}), "floor")
                if other not in TOES:
                    bad_floor_contacts.add(other)
            elif first and second:
                robot_contacts.add(tuple(sorted((first, second))))

    displacement = float(np.linalg.norm(data.qpos[:2] - initial_xy))
    final_z = float(data.qpos[2])
    print(f"model: {args.model}")
    print(f"mass: {model.body_mass.sum():.3f} kg")
    print(f"duration: {args.seconds:.1f} s ({steps} steps)")
    print(f"body z: final={final_z:.4f} m min={min_z:.4f} m")
    print(f"horizontal drift: {displacement:.4f} m")
    print(f"maximum tilt: {max_tilt:.2f} deg")
    print(f"maximum joint tracking error: {math.degrees(max_joint_error):.2f} deg")
    print(f"maximum actuator force: {max_actuator_force:.2f} N m")
    print(f"non-toe floor contacts: {sorted(bad_floor_contacts) or 'none'}")
    print(f"robot self contacts: {sorted(robot_contacts) or 'none'}")

    passed = (
        min_z > 0.12
        and max_tilt < 15.0
        and displacement < 0.03
        and not bad_floor_contacts
        and max_joint_error < math.radians(15.0)
    )
    print("PASS" if passed else "FAIL")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
