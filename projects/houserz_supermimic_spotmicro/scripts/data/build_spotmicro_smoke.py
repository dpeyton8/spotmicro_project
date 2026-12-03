#!/usr/bin/env python3
"""Build CPU-only SpotMicro standing and slow-walk reference smoke clips.

This does not train or run a policy.  It exercises the same robot loader,
analytic IK, MuJoCo FK and 50 Hz motion-library layout used by retargeted dog
motions, without requiring mjlab, Warp, torch or source-motion downloads.
"""

from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np

from quadmotion.clip import FPS, body_states_from_pose
from quadmotion.robot import LEGS, feet_in_trunk, load_robot, solve_ik


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "data" / "npz" / "spotmicro"
SPEED = 0.02
STAND_SECONDS = 2.0
WALK_SECONDS = 8.0
CYCLE_SECONDS = 2.0
DUTY = 0.75
SWING_HEIGHT = 0.020


def smoothstep(x: np.ndarray) -> np.ndarray:
    return x * x * (3.0 - 2.0 * x)


def home_joint_vector(quad) -> np.ndarray:
    q = np.zeros(12)
    for leg in LEGS:
        front = leg[0] == "F"
        q[quad.leg_q[leg]] = (0.0, 0.9408 if front else 1.0105, -1.7819 if front else -1.7855)
    return q


def foot_gap(feet: np.ndarray) -> float:
    best = np.inf
    for i in range(4):
        for j in range(i + 1, 4):
            best = min(best, float(np.linalg.norm(feet[:, i] - feet[:, j], axis=-1).min()))
    return best


def save(name: str, quad, root: np.ndarray, q: np.ndarray) -> None:
    quat = np.tile([1.0, 0.0, 0.0, 0.0], (len(q), 1))
    clip = body_states_from_pose(quad.model, root, quat, q)
    OUT.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(OUT / f"{name}.npz", **clip.to_npz_dict())
    print(f"wrote {OUT / f'{name}.npz'} ({clip.frames / clip.fps:.1f} s)")


def main() -> None:
    quad = load_robot("spotmicro")
    q_home = home_joint_vector(quad)
    feet_home = feet_in_trunk(quad, q_home[None])[0]
    root_z = -float(feet_home[:, 2].mean()) + quad.foot_radius

    n_stand = int(STAND_SECONDS * FPS)
    stand_q = np.tile(q_home, (n_stand, 1))
    stand_root = np.tile([0.0, 0.0, root_z], (n_stand, 1))
    save("spotmicro_stationary_stand", quad, stand_root, stand_q)

    n = int((STAND_SECONDS + WALK_SECONDS) * FPS)
    t = np.arange(n) / FPS
    walk_t = np.maximum(t - STAND_SECONDS, 0.0)
    root = np.zeros((n, 3))
    root[:, 0] = SPEED * walk_t
    root[:, 2] = root_z
    feet = np.tile(feet_home, (n, 1, 1))
    phase_offset = {"FL": 0.00, "RR": 0.25, "FR": 0.50, "RL": 0.75}
    stride = SPEED * CYCLE_SECONDS
    blend = smoothstep(np.clip(walk_t / 1.0, 0.0, 1.0))

    for i, leg in enumerate(LEGS):
        phase = (walk_t / CYCLE_SECONDS + phase_offset[leg]) % 1.0
        stance = phase < DUTY
        x = np.empty(n)
        z = np.zeros(n)
        x[stance] = stride / 2.0 - stride * phase[stance] / DUTY
        u = (phase[~stance] - DUTY) / (1.0 - DUTY)
        x[~stance] = -stride / 2.0 + stride * smoothstep(u)
        z[~stance] = SWING_HEIGHT * np.sin(np.pi * u)
        feet[:, i, 0] += blend * x
        feet[:, i, 2] += blend * z

    q, residual, clipped = solve_ik(quad, {leg: feet[:, i] for i, leg in enumerate(LEGS)})
    actual = feet_in_trunk(quad, q)
    max_speed = float(np.abs(np.diff(q, axis=0)).max() * FPS)
    min_gap = foot_gap(actual)
    print(f"IK residual max: {residual.max():.3e} m")
    print(f"joint-limit clipping max: {clipped.max():.3e} rad")
    print(f"joint speed max: {max_speed:.3f} rad/s")
    print(f"minimum foot-centre gap: {min_gap:.3f} m")
    if residual.max() >= 1e-8 or clipped.max() != 0.0:
        raise RuntimeError("slow-walk reference failed IK or joint limits")
    if max_speed > 12.0:
        raise RuntimeError("slow-walk reference exceeds provisional joint-speed check")
    if min_gap < 0.035:
        raise RuntimeError("slow-walk reference violates minimum foot gap")
    save("spotmicro_stand_then_slow_walk", quad, root, q)

    # Independent MuJoCo site check at every frame.
    data = mujoco.MjData(quad.model)
    site_ids = [mujoco.mj_name2id(quad.model, mujoco.mjtObj.mjOBJ_SITE, s) for s in quad.foot_sites]
    min_site_z = np.inf
    for k in range(n):
        data.qpos[:3] = root[k]
        data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        data.qpos[7:] = q[k]
        mujoco.mj_kinematics(quad.model, data)
        min_site_z = min(min_site_z, float(data.site_xpos[site_ids, 2].min()))
    print(f"minimum MuJoCo foot-site height: {min_site_z:.3f} m")


if __name__ == "__main__":
    main()
