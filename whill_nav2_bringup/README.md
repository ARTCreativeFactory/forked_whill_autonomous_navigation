# WHILL Nav2 Bringup

## 自律移動システムの起動

SLAMベース
```bash
ros2 launch whill_nav2_bringup autonomous_navigation.launch.py \
  localization_mode:=slam \
  prior_2d_map:=/path/to/map.yaml \
  prior_3d_map:=/path/to/map.ply \
  velocity_command_manager_params_file:="$(ros2 pkg prefix --share velocity_command_manager)/config/velocity_command_manager_params.yaml" \
  enable_web_monitor:=true \
  web_monitor_route_yaml:="$HOME/data/selab/nav2_map_csf/waypoints.yaml" \
  web_monitor_enable_costmap:=true  
```

EKFベース
```bash
ros2 launch whill_nav2_bringup autonomous_navigation.launch.py \
  localization_mode:=ekf \
  prior_2d_map:=/path/to/map.yaml \
  prior_3d_map:=/path/to/map.ply \
  velocity_command_manager_params_file:="$(ros2 pkg prefix --share velocity_command_manager)/config/velocity_command_manager_params.yaml" \
  enable_web_monitor:=true \
  web_monitor_route_yaml:="$HOME/data/selab/nav2_map_csf/waypoints.yaml" \
  web_monitor_enable_costmap:=true  
```

- 起動後，RVizの「2D Pose Estimate」からロボットの初期位置・姿勢を設定する．
- `map → odom`のTFが配信され，Nav2の自己位置が正常に取得できることを確認してから自律走行を開始する．

## 大域経路の事前確認

```bash
ros2 run nav2_waypoint_tools waypoint_route_runner.py \
  --route "/path/to/waypoints.yaml" \
  --map-yaml "/path/to/map.yaml" \
  --nav2-params "$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml" \
  --plan-preview
```

## 属性付き経路による走行

SLAMベース
```bash
ros2 run nav2_waypoint_tools waypoint_route_runner.py \
  --route "/path/to/waypoints.yaml" \
  --map-yaml "/path/to/map.yaml" \
  --nav2-params "$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml" \
  --execute \
  --enable-route-recovery \
  --localization-mode slam \
  --initial-speed-limit 0.25 \
  --control-point-tolerance 0.25 \
  --path-resolution 0.10 \
  --recovery-attempts 2 \
  --max-consecutive-skips 3 \
  --max-goal-time 600.0
```

EKFベース
```bash
ros2 run nav2_waypoint_tools waypoint_route_runner.py \
  --route "/path/to/waypoints.yaml" \
  --map-yaml "/path/to/map.yaml" \
  --nav2-params "$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml" \
  --execute \
  --enable-route-recovery \
  --localization-mode ekf \
  --ekf-3d \
  --initial-speed-limit 0.15 \
  --control-point-tolerance 0.25 \
  --path-resolution 0.10 \
  --recovery-attempts 2 \
  --max-consecutive-skips 3 \
  --max-goal-time 600.0
```

---

## 大域経路の事前生成

大域経路生成用Launchの起動
```bash
ros2 launch whill_nav2_bringup global_planning.launch.py \
  prior_2d_map:="/path/to/map.yaml" \
  use_rviz:=true
```

大域経路の生成
```bash
ros2 run nav2_waypoint_tools global_route_planner.py \
  --route "/path/to/waypoints.yaml" \
  --map-yaml "/path/to/map.yaml" \
  --nav2-params "$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml" \
  --output-dir "/path/to/data/planning_results/$(date +%Y%m%d_%H%M%S)" \
  --hold
```
