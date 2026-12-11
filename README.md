# mjcf_doctor

**Use it when** a MuJoCo pick-and-place result looks wrong (objects slip, tip or jitter) and you want to rule out the model first.

Lints a compiled MJCF: large timestep, massless free bodies, low friction, stiff contacts, and the critical tilt of each free box or
cylinder (atan(radius/half-height)). Read-only. Hints beside each finding.

```
/usr/bin/python3.12 -m mjcf_doctor model.xml     # exit 1 on ERROR
python3.12 -m pytest -q tests                  # pytest is not installed for 3.12 here; the two tests also run when called directly
```

Limits: thresholds are starting values; tests use models the author wrote; it does not look at the Gazebo side, where the UR3 cylinder
tipping artefact was seen (a model-level lint cannot find a solver-level bug).
