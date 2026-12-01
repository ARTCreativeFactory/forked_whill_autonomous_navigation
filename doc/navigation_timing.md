# Navigation timing parameters

All newly externalized thresholds use seconds and retain the previous source defaults. They are read-only after node startup. Stop the robot and restart the relevant nodes when changing them. Do not change them without validating the safety and stopping-distance budget.

- `robot_system_monitor/config/navigation_safety_params.yaml`: safety input freshness and optional EKF bridge bounds.
- `nav2_waypoint_tools/config/waypoint_route_runner.yaml`: independent runner freshness, stop confirmation, action and service waits, recovery snapshots.
- `velocity_command_manager/config/velocity_command_manager_params.yaml`: existing final command/route/safety validity deadlines (unchanged by this refactor).
- `robot_system_monitor/config/system_health_params.yaml`: observation-only warnings (unchanged).

Append ROS arguments after existing Runner arguments:

```bash
--ros-args --params-file "$(ros2 pkg prefix --share nav2_waypoint_tools)/config/waypoint_route_runner.yaml"
```

Existing `--max-goal-time`, `--safety-resume-timeout`, and `--recovery-wait` remain application CLI options. Poll periods, telemetry intervals, geometric thresholds and external Nav2/driver settings are not changed. Runner safety heartbeat and manager safety heartbeat are separate safeguards. The saved-route preflight still requires manager `safety_timeout_sec: 0.5`; values that violate that invariant must not bypass the check. The reviewed manager YAML uses 10 s; restore the original protective values (command 0.4 s, safety 0.5 s, route 1.0 s) before saved-route execution and verify stopping performance. Review the 10 s localization threshold separately against the localization error budget.
