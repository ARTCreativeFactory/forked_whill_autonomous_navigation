# WHILL Nav2 Bringup

## 自律移動システムの起動

SLAMベース
```bash
ros2 launch whill_nav2_bringup autonomous_navigation.launch.py \
  localization_mode:=slam \
  prior_2d_map:=/path/to/map.yaml \
  prior_3d_map:=/path/to/map.ply \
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
  enable_web_monitor:=true \
  web_monitor_route_yaml:="$HOME/data/selab/nav2_map_csf/waypoints.yaml" \
  web_monitor_enable_costmap:=true  
```

- 起動後，RVizの「2D Pose Estimate」からロボットの初期位置・姿勢を設定する．
- `map → odom`のTFが配信され，Nav2の自己位置が正常に取得できることを確認してから自律走行を開始する．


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
  --initial-speed-limit 0.25 \
  --max-goal-time 600.0
```

## 安全状態の確認

```bash
ros2 topic echo /navigation/safety_status --once
```

## 安全停止後の走行再開

```bash
ros2 service call /navigation/resume std_srvs/srv/Trigger '{}'
```