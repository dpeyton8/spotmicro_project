"""Initial SpotMicro robot specification for SuperMimic research.

Geometry, mass and inertias come from the validated Cometyang MuJoCo model.
Actuator values are the conservative simulation values already used by that
model; they are explicitly provisional until the physical PDI-HV5523MG system
is measured under the assembled robot's voltage, load and linkage geometry.
"""

from __future__ import annotations

from dataclasses import replace
from functools import partial
from pathlib import Path

from supermimic.robots.spec import (
    DomainRandomization,
    ObsNoise,
    ResetNoise,
    RobotSpec,
    SimSettings,
    StateScales,
)

ASSET_DIR = Path(__file__).resolve().parent / "assets" / "spotmicro"
SPOTMICRO_XML = ASSET_DIR / "spotmicro_training.xml"

LEGS = ("FL", "FR", "RL", "RR")
_WORD = {"FL": "front_left", "FR": "front_right", "RL": "rear_left", "RR": "rear_right"}
JOINT_NAMES = tuple(
    f"{_WORD[leg]}_{joint}"
    for leg in LEGS
    for joint in ("shoulder", "leg", "foot")
)

HOME: dict[str, float] = {}
for _leg in LEGS:
    _front = _leg[0] == "F"
    HOME[f"{_WORD[_leg]}_shoulder"] = 0.0
    HOME[f"{_WORD[_leg]}_leg"] = 0.9408 if _front else 1.0105
    HOME[f"{_WORD[_leg]}_foot"] = -1.7819 if _front else -1.7855

ROOT_BODY = "base_link"
TRACKED_BODIES = (ROOT_BODY,) + tuple(
    f"{_WORD[leg]}_{part}_link"
    for part in ("leg", "foot")
    for leg in LEGS
)
FOOT_GEOM_REGEX = r"^(front|rear)_(left|right)_toe$"
_COLLISION_REGEX = r"(^trunk_collision$|.*_collision$|.*_toe$)"

# Values below are inherited from the validated simulation, not Rover X1.
# They are provisional for training until identified on the assembled hardware.
SHOULDER_KP = 35.0
SHOULDER_KD = 2.5
LEG_KP = 55.0
LEG_KD = 4.0
SHOULDER_EFFORT = 3.0
LEG_EFFORT = 4.0
ACTION_SCALE_PROVISIONAL = 0.20
STAND_Z = 0.1653


def get_spec():
    import mujoco

    return mujoco.MjSpec.from_file(str(SPOTMICRO_XML))


def _collision_cfg():
    from mjlab.utils.spec_config import CollisionCfg

    return CollisionCfg(
        geom_names_expr=(_COLLISION_REGEX,),
        contype=1,
        conaffinity=1,
        solref=(0.015, 1),
        condim={FOOT_GEOM_REGEX: 4, _COLLISION_REGEX: 1},
        priority={FOOT_GEOM_REGEX: 1, ".*": 0},
        friction={FOOT_GEOM_REGEX: (0.8, 0.01, 0.0001)},
    )


def get_spotmicro_entity_cfg(
    domain_randomization: bool = True,
    stiffness: float | None = None,
):
    from mjlab.actuator import BuiltinPositionActuatorCfg
    from mjlab.entity import EntityArticulationInfoCfg, EntityCfg

    del domain_randomization  # No measured action delay is available yet.
    if stiffness is None:
        shoulder_kp, leg_kp = SHOULDER_KP, LEG_KP
        shoulder_kd, leg_kd = SHOULDER_KD, LEG_KD
    else:
        scale = float(stiffness) / SHOULDER_KP
        shoulder_kp, leg_kp = float(stiffness), LEG_KP * scale
        shoulder_kd, leg_kd = SHOULDER_KD * scale**0.5, LEG_KD * scale**0.5

    shoulder = BuiltinPositionActuatorCfg(
        target_names_expr=(r".*_shoulder",),
        stiffness=shoulder_kp,
        damping=shoulder_kd,
        effort_limit=SHOULDER_EFFORT,
    )
    legs = BuiltinPositionActuatorCfg(
        target_names_expr=(r".*_(leg|foot)",),
        stiffness=leg_kp,
        damping=leg_kd,
        effort_limit=LEG_EFFORT,
    )
    return EntityCfg(
        init_state=EntityCfg.InitialStateCfg(
            pos=(0.0, 0.0, STAND_Z + 0.005),
            joint_pos=HOME,
            joint_vel={".*": 0.0},
        ),
        collisions=(_collision_cfg(),),
        spec_fn=get_spec,
        articulation=EntityArticulationInfoCfg(
            actuators=(shoulder, legs),
            soft_joint_pos_limit_factor=1.0,
        ),
    )


_PAIR = {"FL": "FR", "FR": "FL", "RL": "RR", "RR": "RL"}
MIRROR_JOINT_PERM = tuple(3 * LEGS.index(_PAIR[leg]) + k for leg in LEGS for k in range(3))
MIRROR_JOINT_SIGN = (-1.0, 1.0, 1.0) * 4


def _mirror_body_map() -> dict[str, str]:
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(SPOTMICRO_XML))
    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i) for i in range(1, model.nbody)]
    out = {}
    for name in names:
        if "_left_" in name:
            partner = name.replace("_left_", "_right_")
        elif "_right_" in name:
            partner = name.replace("_right_", "_left_")
        else:
            partner = name
        if partner not in names:
            raise ValueError((name, partner))
        out[name] = partner
    return out


SPOTMICRO_SPEC = RobotSpec(
    name="spotmicro",
    xml_path=SPOTMICRO_XML,
    joint_names=JOINT_NAMES,
    root_body=ROOT_BODY,
    anchor_body=ROOT_BODY,
    tracked_bodies=TRACKED_BODIES,
    foot_geom_regex=FOOT_GEOM_REGEX,
    com_body=ROOT_BODY,
    action_scale=ACTION_SCALE_PROVISIONAL,
    entity_cfg_fn=get_spotmicro_entity_cfg,
    root_height_threshold=0.060,
    root_tilt_threshold=0.5,
    # Placeholders until scripts/calibrate_scales.py can run in the GPU environment.
    state_scales=StateScales(
        err_scale=(0.01, 0.03, 0.05, 0.5, 0.08, 2.0),
        out_scale=(0.05, 0.5, 2.0, 0.001, 0.004, 0.015),
        in_scale=(0.17, 1.0, 0.3, 0.8, 1.2, 2.0),
        xi_friction=(0.8, 0.2),
        xi_bias=(0.0, 1.0),
        xi_com=(0.0, 1.0),
    ),
    # Disabled pending physical sensor and latency measurements.
    obs_noise=ObsNoise(joint_pos=0.0, joint_vel=0.0, ang_vel=0.0, gravity=0.0),
    dr=DomainRandomization(
        friction_range=(0.8, 0.8),
        encoder_bias=0.0,
        com_offset=((0.0, 0.0), (0.0, 0.0), (0.0, 0.0)),
        action_delay_substeps=(0, 0),
        eval_friction=0.8,
    ),
    reset_noise=ResetNoise(
        pose_range={axis: (0.0, 0.0) for axis in ("x", "y", "z", "roll", "pitch", "yaw")},
        velocity_range={axis: (0.0, 0.0) for axis in ("x", "y", "z", "roll", "pitch", "yaw")},
        joint_position_range=(0.0, 0.0),
    ),
    # Geometry-scaled starting values; these need policy-validation tuning.
    reward_std_body_pos=0.06,
    reward_std_body_ori=0.4,
    reward_std_body_lin_vel=0.25,
    reward_std_body_ang_vel=3.14,
    reward_std_root_pos=0.08,
    reward_std_root_ori=0.4,
    reward_w_action_rate=-0.1,
    reward_w_joint_limit=-2.0,
    sim=SimSettings(timestep=0.001, decimation=20, nconmax=35, njmax=250, iterations=80, ls_iterations=20),
    stand_height=STAND_Z,
    viewer_distance=0.8,
    push_speed=(0.0, 0.0),
    push_ang_speed=0.0,
    push_down_speed=(0.0, 0.0),
    lie_height=(0.04, 0.10),
    mirror_joint_perm=MIRROR_JOINT_PERM,
    mirror_joint_sign=MIRROR_JOINT_SIGN,
    mirror_body_map=None,
)


def spotmicro_spec(
    stiffness: float | None = None,
    action_scale: float | None = None,
) -> RobotSpec:
    spec = replace(SPOTMICRO_SPEC, mirror_body_map=_mirror_body_map())
    if stiffness is not None:
        spec = replace(spec, entity_cfg_fn=partial(get_spotmicro_entity_cfg, stiffness=float(stiffness)))
    if action_scale is not None:
        spec = replace(spec, action_scale=float(action_scale))
    return spec
