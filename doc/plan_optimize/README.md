# 処理負荷最適化計画

このディレクトリは、`optimization` ブランチで実施する処理負荷最適化の計画と設計を管理する。

## 文書一覧

| 文書 | 内容 |
|---|---|
| [00_overall_plan.md](00_overall_plan.md) | 全体方針、優先順位、共通の受入基準、段階的な導入計画 |
| [01_evaluation_baseline.md](01_evaluation_baseline.md) | 不完全なrosbagに依存しない計測・比較基盤 |
| [02_ouster_filter_cpp.md](02_ouster_filter_cpp.md) | Ouster障害物フィルタのC++移行 |
| [03_urg_filters_cpp.md](03_urg_filters_cpp.md) | 前面・側面URGフィルタのC++移行 |
| [04_odom_to_base_link_cpp.md](04_odom_to_base_link_cpp.md) | odometry/TF変換ノードのC++移行 |
| [05_composition_and_copy_reduction.md](05_composition_and_copy_reduction.md) | Componentsとintra-process通信によるコピー削減 |
| [06_costmap_transport.md](06_costmap_transport.md) | Costmapの計算・配信負荷の分離評価 |
| [07_auxiliary_nodes.md](07_auxiliary_nodes.md) | watchdog、監視、可視化など補助処理の低負荷化 |
| [08_pending_items.md](08_pending_items.md) | 実装状況、未実施項目、前提確認・決定待ち事項 |
| [09_test_procedures.md](09_test_procedures.md) | 自動試験、シャドー比較、性能評価の実施手順 |

## 絶対条件

- 外部トピック名、型、QoS、frame、時刻の意味を変更しない。
- 障害物分類、近傍点選択、座標変換、共分散変換、制御、安全判定のアルゴリズムを変更しない。
- 最適化とアルゴリズム変更を同一コミットまたは同一PRに混在させない。
- 現行Python実装は、新実装の受入完了まで比較用として保持する。
- 安全性または出力互換性を証明できない最適化は採用しない。

## 文書の位置付け

本書群は実装前の設計であり、効果量を保証するものではない。各改善は計測結果と受入試験を満たした場合だけ採用する。

