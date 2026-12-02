# Nav2 Waypoint Tools

ウェイポイントの生成・編集，大域経路計画および自律走行の進行管理を担当するパッケージである．

## 軌跡からウェイポイントへの変換

```bash
ros2 run nav2_waypoint_tools trajectory_to_waypoints.py \
  --trajectory "/path/to/trajectory.ply" \
  --map-yaml "/path/to/map.yaml" \
  --output "/path/to/waypoints.yaml" \
  --waypoint-spacing 10.0 \
  --corner-angle-deg 20.0
```

## ウェイポイントの編集

Map Serverの起動
```bash
ros2 run nav2_map_server map_server \
  --ros-args -p yaml_filename:="/path/to/map.yaml" 
```

Map Serverの有効化
```bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
```

Waypoint_editorの起動
```bash
ros2 launch nav2_waypoint_tools waypoint_editor.launch.py \
  map_yaml:="/path/to/map.yaml" \
  waypoints_file:="/path/to/waypoints.yaml" \
  nav2_params_file:="$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml"
```

RViz
```bash
rviz2
```

保存
```bash
ros2 service call /waypoint_editor/save std_srvs/srv/Trigger '{}'
```

---

## 大域経路の事前検証

Waypoint editor起動
```bash
ros2 launch nav2_waypoint_tools waypoint_editor.launch.py \
  map_yaml:="/path/to/map.yaml" \
  waypoints_file:="/path/to/waypoints.yaml" \
  nav2_params_file:="$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml"
```

RVizおよびMap server起動
```bash
ros2 launch whill_nav2_bringup autonomous_navigation.launch.py \
  prior_2d_map:="/path/to/map.yaml" \
  prior_3d_map:="/path/to/pointcloud.ply"
```

Waypoints保存
```bash
ros2 service call /waypoint_editor/save std_srvs/srv/Trigger '{}'
```

経路事前検証
```bash
ros2 run nav2_waypoint_tools waypoint_route_runner.py \
  --route "/path/to/waypoints.yaml" \
  --map-yaml "/path/to/map.yaml" \
  --nav2-params "$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml"
```

- `--plan-preview` Plannerによる経路確認の実行（Nav2起動時に使用）
- `--execute`　走行指令の送信

## 必須道路停止イベント

停止線・横断境界での必須停止は、既存Waypoint YAMLを変更せず、別のversion 1
イベントYAMLを`--stop-events`で指定する。イベントが参照するWaypointは
`skippable: false`で、`target_position`はWaypoint座標と0.01 m以内で一致させる。

```bash
ros2 run nav2_waypoint_tools waypoint_route_runner.py \
  --route "/path/to/waypoints.yaml" \
  --stop-events "/path/to/road_stop_events.yaml" \
  --map-yaml "/path/to/map.yaml" \
  --nav2-params "/path/to/nav2_params.yaml" \
  --execute --route-control
```

対象Waypointは`FollowPath` section終端になる。Runnerは接近後に
`/road_stop/target`を0.5秒周期でpublishし、`/road_stop/control_command`の
速度上限を`velocity_command_manager`へ適用する。command欠落、識別子不一致、
sequence退行、controller再起動はミッション異常終了とする。停止後はoperatorが
`/road_stop/resume`を許可し、Runnerが停止状態を確認して
`/road_stop/confirm_resume`を呼ぶまで次sectionへ進まない。

書式例は`config/road_stop_events.example.yaml`を参照する。
