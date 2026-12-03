# Initial SpotMicro port

This port is isolated from the validated Cometyang controller and derives its
training-only MJCF from:

```text
~/Documents/spotmicro_project/projects/spotmicro_walk/spot_micro_walk.xml
```

It preserves the 2.72 kg mass model, 55/107.5/130 mm leg geometry, joint
limits, link inertias and toe collisions.  The generated model adds `FL`, `FR`,
`RL`, and `RR` sites and `trunk_collision`, removes the scene floor and removes
embedded actuators so mjlab can create its own actuators.

## Regenerate the training model

```bash
cd ~/Documents/spotmicro_project/projects/houserz_supermimic_spotmicro
python3 scripts/prepare_spotmicro_model.py \
  ~/Documents/spotmicro_project/projects/spotmicro_walk/spot_micro_walk.xml \
  src/supermimic/robots/assets/spotmicro/spotmicro_training.xml
```

## CPU kinematics tests using the existing SpotMicro virtual environment

No Houserz packages are installed by these tests.

```bash
cd ~/Documents/spotmicro_project/projects/houserz_supermimic_spotmicro
source ~/Documents/spotmicro_project/mike_mujoco_ws/.venv/bin/activate
PYTHONPATH=src python -m pytest tests/test_quadmotion_robot.py -k spotmicro -q
```

## Generate and preview CPU smoke references

```bash
PYTHONPATH=src python scripts/data/build_spotmicro_smoke.py

MUJOCO_GL=egl PYTHONPATH=src python scripts/data/render_preview.py \
  --robot spotmicro --seconds 10 --size 640x360 \
  spotmicro_stationary_stand spotmicro_stand_then_slow_walk
```

Outputs are under `data/npz/spotmicro/`.  These are kinematic reference clips,
not policy or physics evaluations.  The slow clip is a conservative 0.02 m/s
analytic crawl used only to exercise the reference/IK/FK path before dog-motion
sources are downloaded.

## Provisional parameters

`src/supermimic/robots/spotmicro.py` uses the validated simulator's existing
35/55 position gains, 2.5/4 damping and 3/4 N m effort limits.  These are not
identified physical actuator parameters.  The 0.20 rad action scale, reward
widths, termination thresholds, state scales and motion checks are starting
values.  Observation noise, reset noise, domain randomization, action delay and
pushes remain disabled until measurements or GPU validation support them.

Before training, measure or identify:

- assembled center of mass and per-link mass/inertia;
- joint torque-speed curves at operating voltage and load;
- servo deadband, latency, maximum joint speed and thermal limits;
- encoder/command bias and repeatability;
- foot friction on the intended surface;
- safe physical joint limits and collision clearance;
- action scale and PD response on the full robot.

Then run `scripts/calibrate_scales.py` in the isolated Python 3.12 GPU
environment and replace every provisional normalization/reward value.
