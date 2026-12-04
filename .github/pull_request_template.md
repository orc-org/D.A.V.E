## Summary
<!-- Concise summary on WHAT changed and WHY. Keep PRs focused on one issue/subsystem (target <= 500 lines, excl. docs/vendored files). -->
-

## Linked Issues
<!-- Use "Closes #XX" / "Fixes #XX" to auto-close on merge, or "Part of #XX" for multi-PR work. -->
- Closes #

## Scope & Interface Impact
<!-- Check all that apply and note details below if checked. -->
- [ ] Changes ROS 2 topics, services, actions, TF frames, units, or default parameters
- [ ] Touches hardware / safety paths (VESCs/CAN, steppers/GPIO, serial ports, deadman/cancel/timeout)
- [ ] Adds or changes dependencies (`package.xml`, `requirements.txt`, `apt`, `slam.repos`)
- [ ] Documentation updated (or follow-up noted below)

**Contract / Hardware Notes:** *(pin/port assignments, parameter changes, or "None")*

## Verification & Testing
<!-- Check only what you actually ran on the final commit, and paste exact commands / results. -->
- [ ] **Build:** `colcon build --packages-select ...`
- [ ] **Unit tests:** `colcon test` / `pytest` / GTest (include pass count)
- [ ] **Simulation / Integration:** Gazebo (`sim.launch.py`), rosbag replay, or integration/smoke scripts
- [ ] **Hardware / Bench:** Tested on physical Jetson / rover *(for drive/arm: note wheels elevated / detached stops)*
- [ ] **Not tested on physical hardware** *(sim/unit/build only)*

**Commands run & observed results:**
```text
# e.g. colcon test --packages-select drive_package  -> 4 passed, 0 failed
```

<!-- For dashboard / RViz / Gazebo changes, attach a screenshot or short clip here. -->

## Known Limitations / Follow-Ups
<!-- List anything intentionally deferred (e.g., hardware bench checks, doc updates, follow-up issues) or "None". -->
-

## Author Checklist
- [ ] Self-reviewed my own diff (no stray debug logs, binaries, rosbags, or unrelated formatting changes)
- [ ] PR scope is limited to one logical change (or split plan explained above)
- [ ] New/modified bug fixes or core math/safety logic include tests where practical
- [ ] New scripts have executable permissions (`chmod +x`) and LF line endings
