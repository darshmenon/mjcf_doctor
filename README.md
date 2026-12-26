# mjcf_doctor

**Use it when** a MuJoCo pick-and-place result looks wrong (objects slip, tip or jitter) and you want to rule out the model first.

Lints a compiled MJCF: large timestep, massless free bodies, low friction, stiff contacts, and the critical tilt of each free box or
cylinder (atan(radius/half-height)). Read-only. Hints beside each finding.

```
/usr/bin/python3.12 -m mjcf_doctor model.xml     # exit 1 on ERROR
python3.12 -m pytest -q tests                  # pytest is not installed for 3.12 here; the two tests also run when called directly
```

Pre-commit hook: copy `examples/pre-commit` to `.git/hooks/pre-commit`; it lints staged MJCF files and blocks on an ERROR. `--json` prints findings as JSON.

Limits: thresholds are starting values; tests use models the author wrote; it does not look at the Gazebo side, where the UR3 cylinder
tipping artefact was seen (a model-level lint cannot find a solver-level bug).

## Install

```bash
pip install git+https://github.com/darshmenon/mjcf_doctor
mjcf_doctor --help
```

## Tested on

Only what was actually run (dates are when):
- 2026-12-18: `quadruped-dog-rl/training/envs/go2_scene.xml` (Unitree Go2 with arm, MuJoCo). Found no warnings; the base was first reported as "critical tilt 50 deg", which is right for the box but meaningless for a body on legs, so it now reports `ARTICULATED_BASE` instead.
- Unit tests on synthetic models written by the author (`tests/`).
- XBot-L (39 identical STIFF_CONTACT lines, now one finding), per `TODO.md`.

## Works well with

| Repo | How |
|---|---|
| [reachlens](https://github.com/darshmenon/reachlens) | uses MuJoCo models |
| [ur-arm-rl](https://github.com/darshmenon/ur-arm-rl) | validate its MuJoCo scenes |
| [rl-bipedal-walking](https://github.com/darshmenon/rl-bipedal-walking) | validate humanoid models |
| [op3-bipedal-rl](https://github.com/darshmenon/op3-bipedal-rl) | uses or checks this repo |

More robotics tools and stacks: [github.com/darshmenon](https://github.com/darshmenon?tab=repositories). If this helps you, a star on the repos you use is appreciated.
