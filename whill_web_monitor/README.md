# WHILL Web Monitor

自律走行システムの評価結果と計測値を読み取り専用で可視化する ROS 2 Humble パッケージ。
ロボットの健全性・異常・走行可否を独自に判定せず、制御コマンドを発行しない。

| 入力 | 用途 |
|---|---|
| `/system/status` | 車両・センサ・Nav2 の稼働状態 |
| `/system/health` | 健全性と診断詳細 |
| `/system/performance` | CPU・メモリ・通信性能 |
| `/navigation/safety_status` | 走行安全判定 |
| `/navigation/velocity_command_status` | 速度制限・出力・停止要求 |
| `/navigation/route_status` | 経路進捗（唯一の進捗判定元） |
| `/navigation/waypoint_event` | 受信イベント表示（進捗の推定はしない） |
| `/saved_global_route`, `/saved_global_segment` | 最後に受信した参照経路（可視化のみ） |
| `/speed_limit`, `/odom_nav`, `/tf`, `/tf_static`, `/plan` | 計測値・可視化 |
| `/local_costmap/costmap` | 任意の障害物表示 |

表示データの検証、受信鮮度の確認、座標変換、間引きは Web 表示のために実施する。
経路 Path メッセージにはミッション ID がなく、現在の制御対象であることを保証しない。

## 起動

```bash
ros2 launch whill_web_monitor web_monitor.launch.py \
  map_yaml:=/path/to/map.yaml \
  route_yaml:=/path/to/waypoints.yaml \
  bind_address:=127.0.0.1
```

または親の `autonomous_navigation.launch.py` で `enable_web_monitor:=true`、
`web_monitor_route_yaml:=/path/to/waypoints.yaml` を指定する。初期値は起動しない。
`web_monitor_enable_costmap:=true` で Costmap 表示を選択可能。HTTP ポート初期値は 8765。
監視画面の停止・通信断は車両停止を意味しない。認証・TLS のない HTTP を外部公開しない。
Tailscale Serve などの信頼できる経路を使用する。

## テスト

```bash
cd ~/ros2_ws/src/whill_autonomous_navigation/whill_web_monitor
python3 -m pytest -q test
```
