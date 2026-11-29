# 実機非依存の大域経路生成・評価 (ROS 2 Humble)

## 起動

既存の自律走行とは同時に起動しない。専用の ROS_DOMAIN_ID を使用し、全ターミナルで一致させる。

```bash
export ROS_DOMAIN_ID=42
source ~/ros2_ws/install/setup.bash
ros2 launch whill_nav2_bringup global_planning.launch.py \
  prior_2d_map:=/home/selab/data/tsukuba/map/map.yaml \
  use_rviz:=true
```

`params_file` の既定値は `whill_nav2_bringup/config/nav2_params.yaml`。
実走行に用いる同一ファイルを明示指定してもよい。Map、Global Costmap、Lattice の解像度が一致しない場合は起動を拒否する。
`lattice_file` は任意の明示指定。既定では設定ファイルのパスを使用し、存在しない場合のみインストール済みの同名ファイルを探す。
`initial_x`, `initial_y`, `initial_yaw` は仮想TFの値 (m, m, rad) であり、経路計画の始点ではない。

```bash
export ROS_DOMAIN_ID=42
source ~/ros2_ws/install/setup.bash
ros2 run nav2_waypoint_tools global_route_planner.py \
  --route /home/selab/data/tsukuba/map/waypoints.yaml \
  --map-yaml /home/selab/data/tsukuba/map/map.yaml \
  --nav2-params "$(ros2 pkg prefix --share whill_nav2_bringup)/config/nav2_params.yaml" \
  --output-dir "$HOME/data/tsukuba/planning_results/$(date +%Y%m%d_%H%M%S)" \
  --hold
```

- `--hold`: 保存後もRViz用トピックを保持する。不要なら省略。
- `--clearance`: ウェイポイントの車体外側追加余裕 (既定0.05 m)。全経路に同じ追加余裕を保証するものではない。
- `--server-timeout`: 各起動・応答待機の上限 (既定30 s)。
- `--segment-timeout`: 各アクション結果待機の上限 (既定20 s)。タイムアウト時は次のリクエストを送信せず、部分結果を保存する。
- `--seam-tolerance`: 隣接経路の端点間許容距離 (既定0.01 m)。これを超えたら `/global_route` を空にする。許容以下の微小接続も衝突検査済みの補間ではない。
- `--output-dir`: 存在しない新規ディレクトリを指定。入力ファイルも既存の結果も上書きしない。

## 出力

- `report.yaml`: 入力ファイルのSHA256、実際のPlanner/Costmap主要設定、LatticeのパスとSHA256、結果集計、各点の属性と診断。
- `segments.csv`: 元の全ウェイポイントに対応する行。始点・静的地図の除外・計画失敗・未評価などを含む。
- `path.csv`: 成功区間の各姿勢 (x, y, yaw)、区間番号と区間の始点/終点ID。区間境界を保持する。
- `/global_route_markers`: 全成功区間を独立したLINE_STRIPで表示。成功経路は緑、診断/不完全経路は橙、失敗した必須点は赤、その他の未到達点は黄。
- `/global_route`: 必須点を含む経路の計画が完了し、端点間のずれが許容範囲内の場合のみ連結Path。それ以外は空Path。
- `/plan`: Nav2の直近1区間。

## 評価方針

最初の静的地図安全点を仮想始点にする。各区間の `ComputePathToPose` は `use_start=True`。既存の事前検証と同じく、次区間にはウェイポイントの公称位置姿勢を用いる。任意点が計画不能の場合は最後の成功点から次の点へ計画する。必須点失敗時は全体の成功判定を失敗とし、後続区間を独立した診断区間として評価する。静的検査では任意点の除外後に接線方向を再計算し、必須点の失敗は記録して診断を継続する。

`required_route_planned` は必須点を含む一連の区間についてPlannerが成功を返したことを表す。`all_waypoints_included` は任意点の除外がなかったこと、`continuous_path_available` は隣接端点のXYのずれが設定以内であることを示す。姿勢の連続性や停止・速度制限の実行は保証しない。経路長は成功区間のXY長の合計 (診断区間を含む)。Nav2のplanning_timeは成功時のみ保存し、アクション応答時間は成功/失敗の双方について保存する。

`allow_unknown` は実走行の設定を維持するため、trueの場合、途中の未知領域を通過し得る。ウェイポイントの静的検査では未知領域を障害物とする。これは静的地図による計画可能性の評価であり、動的障害物、実走行の安全性、停止時間、速度制限、Spin動作、実際のロボット位置から第1点までの到達可能性を検証しない。

## テスト

```bash
python3 -m unittest discover -s nav2_waypoint_tools/tests -p 'test_global_route_evaluation.py' -v
```

純Pythonの評価ロジックをモックPlannerで検査する。ROS 2 Humbleの実行環境では別途Launch、Lifecycle、Action、RVizの統合試験を行うこと。
