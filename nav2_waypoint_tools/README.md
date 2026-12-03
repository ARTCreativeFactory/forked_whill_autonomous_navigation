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

---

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

## 必須道路停止イベント

Waypoint Runnerとは別の厳格なYAMLで、停止線・横断歩道入口などの必須停止を
設定する。対象Waypointはnon-skippableで、経路sectionの終端として扱われる。

```bash
ros2 run nav2_waypoint_tools waypoint_route_runner.py \
  --route "/path/to/waypoints.yaml" \
  --stop-events "/path/to/road_stop_events.yaml" \
  --map-yaml "/path/to/map.yaml" \
  --nav2-params "/path/to/nav2_params.yaml" \
  --execute
```

Runnerは`/road_stop/target`をpublishし、Stop Controllerから受けた速度上限と
HOLD要求を適用する。停止後はoperatorが対話端末でスペースキーを1回押し、
Controllerの承認と確認が完了するまでHOLDを解除しない。スペースキーは暫定割当で
あり、正式な解除操作は担当者レビュー後に置き換える。

完全停止は`robot_system_monitor.health.WhillRouteMotionMonitor`により、
`/odom_nav`の健全性と`/whill/states/model_cr2`の左右モータ速度から判定する。
停止機能は`/wheel_odom`や`whill_wheel_odometry`に依存しない。WHILL状態が異常・
途絶している間は解除を禁止し、復旧後に停止安定区間と新しい解除入力を要求する。
5秒以上継続した異常は報告するが、HOLDを維持して復旧を待つ。

書式例は`config/road_stop_events.example.yaml`を参照する。
