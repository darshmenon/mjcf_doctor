# TODO (local), 2026-12-18

Done
- [x] STIFF_CONTACT is now one finding per model (count, first three geoms, smallest timeconst) instead of one line per geom. XBot-L gave 39 identical lines. Test: test_stiff_contacts_are_one_finding.
- [x] A free body with links attached (a robot base) now gets ARTICULATED_BASE (INFO) instead of a box tipping angle. The Go2 base reported 'critical tilt 50 deg', which was right for the box (atan(0.065/0.054)) but meaningless for a body standing on legs. Test: test_robot_base_has_no_tip_finding.

Next
- [ ] Check actuator ctrlrange against joint limits: XBot-L.xml allows +-200 Nm on hip roll/yaw and ankles where the URDF x 0.85 gives 85 Nm (found by rl-bipedal-walking check_torque_limits.py, not by this tool). Light.
- [ ] Decide whether a model with no free body (a robot-only MJCF) should report INFO or stay silent.
