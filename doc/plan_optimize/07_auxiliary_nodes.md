# 改善単位07: 補助ノードの低負荷化

## 1. 目的

主要センサー経路の改善後に、watchdog、performance monitor、音声通知、RVizおよびwaypoint補助処理の小さな周期負荷とI/Oを整理する。

安全機能の周期、timeout、停止指令は変更しない。

## 2. cmd_vel_watchdog

### 候補

周期callback内の`get_parameter()`を、初期値とparameter callbackで更新するメンバへ置き換える。Twist生成、clamp、安全判定、20 Hz配信は維持する。

### 試験

- parameter変更が次のtimer周期までに反映されること
- route session/sequence、hold、timeout、localization staleの全状態遷移
- 無効値の拒否と、停止Twistの周期・内容
- 変更前後の出力列完全一致

負荷削減が測定不能なら、可読性とリスクを考慮して変更しない。

## 3. system_performance_monitor

このノードは通常1秒周期でCPU/RSSを収集し、5秒周期で全プロセスを走査し、CSVを出力する。計測中は必要だが、本番常時実行の必要性を運用要件として確認する。

### 候補

- 性能評価時と本番時のlaunch profile分離
- CSV不要時の`enable_csv=false`
- process一覧キャッシュの有効性確認
- topic intervalのdeque走査を、保持期間を越えた要素の逐次破棄へ変更

`/system/performance`やCSVが外部要件なら無効化しない。監視周期を変える場合も、出力契約変更として別提案にする。

## 4. 音声通知とRViz

無人本番環境で不要な場合だけ、既存launch引数により無効化する。これは実装最適化ではなく運用profileの選択である。音声・画面が必要な運用では出力を維持する。

## 5. waypoint関連

route runnerの速度制限10 Hz再送や停止待ちループは、安全性・通信回復性を持つため周期を下げない。オフラインのtrajectory変換やeditorは走行中の主要負荷ではないため、C++移行対象としない。

## 6. 実施順序と採用条件

補助ノードは主要3ノードの改善後に測定し、システム全体CPUまたはジッタへの寄与が確認できたものだけ変更する。安全出力、診断出力、運用上必要な記録を失わず、新旧の出力列が一致することを採用条件とする。

