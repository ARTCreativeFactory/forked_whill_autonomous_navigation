# 改善単位06: Costmapの計算・配信負荷評価

## 1. 目的

Costmap内部の占有計算負荷と、Costmapメッセージの生成・DDS配信負荷を分離して測定し、アルゴリズムを変更しない範囲の改善だけを判断する。

## 2. 現状と変更禁止項目

local costmapは5 Hz、6 m四方、0.05 m解像度で、StaticLayer、2つのSpatioTemporalVoxelLayer、左右ObstacleLayer、InflationLayerを使用する。`always_send_full_costmap`は`true`である。

本改善では以下を変更しない。

- resolution、width、height、update/publish frequency
- layer構成と順序
- voxel decay/size、mark threshold、観測保持
- marking/clearing、raytrace範囲
- footprint、inflation radius/cost
- MPPIが参照するcost値

これらの変更は占有状態または制御結果を変え得る。

## 3. 調査項目

- 各layer updateとmaster costmap合成のCPU時間
- full costmap生成、シリアライズ、配信のCPU時間と帯域
- `/local_costmap/costmap`、`costmap_updates`の実購読者
- RViz、監視、記録系が差分更新へ対応するか
- `always_send_full_costmap=false`時に外部購読者が同一グリッドを再構成できるか

## 4. 候補変更

`always_send_full_costmap=false`は占有計算自体を変えない可能性があるが、配信インターフェースの振る舞いを変える。そのため、すべての購読者について完全な再構成結果を検証できた場合のみ候補とする。

sensor layerの統合、更新周期低下、観測間引きは、本計画では採用しない。個別layerの状態・減衰・更新タイミングが変わるためである。

## 5. 検証

- 同じ入力列に対するmaster costmap各cellを時刻ごとに比較する。
- full配信と差分配信から再構成したcostmapを全cell比較する。
- 新規購読、途中再接続、パケット欠落、RViz再起動を試験する。
- planner/controllerが利用するcostmapは変更前後で完全一致させる。

## 6. 採用条件

全購読者の互換性、途中接続・再接続時の完全性を証明し、master costmapが完全一致し、DDS帯域またはpublish CPU時間が明確に低下すること。一つでも非対応購読者がある場合は現状を維持する。

