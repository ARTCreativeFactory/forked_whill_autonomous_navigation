# 改善単位02: Ouster障害物フィルタのC++移行

## 1. 目的

`ouster_obstacle_filter.py`と`ouster_filter_core.py`を、同じ入力、パラメータ、分類、出力を持つC++ノードへ移行し、大規模PointCloud2の変換、中間配列、ソートおよびメッセージ生成の負荷を減らす。

## 2. 維持する外部仕様

- node名: `ouster_obstacle_filter`
- 入力: `/ouster/points` (`sensor_msgs/msg/PointCloud2`、sensor-data QoS)
- 出力: `/ouster/obstacles`、`/ouster/clearing`（同型・同QoS）
- 入力frame: `os_lidar`
- 出力header: 入力headerを保持
- パラメータ名、既定値、大小関係の検査
- 無効frameおよび処理不能な入力では出力しない

出力PointCloud2のXYZ field配置、float32、点順序も互換対象とする。

## 3. アルゴリズム互換

### Marking

現在と同じく、XYZが有限、水平距離が`min_range`以上かつ`marking_max_range`以下、Zがmarking範囲内の点を入力順で抽出する。

### Clearing

水平距離が`clearing_max_range`以下の有効点について、`atan2`と`azimuth_bin_deg`からbinを求め、binごとの最短距離点を選択し、Zがclearing範囲内の点だけを出力する。

現行の`lexsort((ranges, bins))`と`unique`が作る順序を仕様として固定する。同一bin・同一距離の場合のtie-breakをPython/NumPyで調査してテストfixture化し、C++側で明示的に再現する。単純な一回走査への変更は、順序を含め同値と証明できるまで採用しない。

## 4. 実装設計

- `rclcpp::Node`として実装する。
- PointCloud2のfieldを検証し、XYZをiteratorまたは安全なoffsetアクセスで直接読む。
- 入力点数を基に作業領域を`reserve`し、callback間で再利用可能なバッファは再利用する。
- 距離、bin、元インデックスを保持する構造体を用い、現行と等価な比較関数で並べる。
- markingとclearingのPointCloud2は、最終点数確定後に一度だけ確保する。
- callback内の通常経路でPythonオブジェクトや汎用行列を生成しない。
- 例外をcallback外へ伝播させず、現行同様に当該メッセージの配信を中止する。

既存Python実装は比較用に残し、launch引数`ouster_filter_impl:=python|cpp`のような選択機構を別コミットで追加する。

## 5. 試験

- 既存`test_ouster_obstacle_filter.py`の全ケースをgtestへ移植する。
- field順序変更、余分なfield、row padding、organized cloud、endiannessを試験する。
- NaN/Inf、範囲境界、角度`-pi/pi`、bin境界、同距離tieを試験する。
- 合成大規模点群で新旧のheader、点数、点順序、XYZを比較する。
- rosbagと実機シャドー運転では欠落を許容しつつ、同一入力IDに対応する出力だけを比較する。

## 6. 性能評価

- callback当たりのwall/CPU時間
- 最大RSSと割り当て回数
- 入力点数に対する処理時間の増加
- obstacles/clearing双方のpublish完了までのレイテンシ
- 高負荷時の入力・出力メッセージ数

## 7. リスクと対策

- NumPyとC++の`atan2`、floor、sort安定性の差: 境界fixtureとtie-break明文化で対処する。
- 不規則なPointCloud2 layout: field検証と専用テストを設ける。
- C++化後もソートが支配的: まず等価実装を採用し、線形bin集約は別提案として厳密な同値性を検証する。

## 8. 完了条件

外部契約試験と異常系試験を通過し、実運用相当点数でCPU時間またはp95 callback時間が有意に低下し、欠落と最大レイテンシが悪化しないこと。

