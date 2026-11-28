# 改善単位03: URG障害物フィルタのC++移行

## 1. 目的

前面URGと左右側面URGのScan投影、座標変換、分類、PointCloud2生成をC++化し、周期ごとのNumPy配列、Python listおよびメッセージ変換コストを削減する。

## 2. 対象

- `urg_front_obstacle_filter.py`
- `urg_side_obstacle_filter.py`
- `urg_ground_geometry.py`

前面と側面は外部仕様と分類法が異なるため、内部ライブラリを共有してもノードおよび試験は分離する。

## 3. 維持する外部仕様

### 前面

- 入力 `/urg_front/scan`
- 出力 `/urg_front/obstacles`、`/urg_front/clearing`
- frame `laser_front`、入力stamp保持
- positive infinityをclearing最大距離として扱う`clear_on_inf`の意味
- 全beamが無効な場合は配信しない

### 側面

- 入力 `/urg_left/scan`、`/urg_right/scan`
- 出力 `/urg_left|right/obstacles`、`/urg_left|right/clearing`
- 出力frame `base_footprint`、入力stamp保持
- `/urg_obstacle_filter/status`の周期、status名、level、keyおよびfresh判定
- TF取得失敗、点なし、分類不能時の配信抑止

全パラメータ名、型、既定値、妥当性検査を維持する。

## 4. アルゴリズム互換

- beam角度は`angle_min + index * angle_increment`で計算する。
- 有効range条件、marking/clearing条件を現行と同じ包含・非包含境界にする。
- 側面は元beam indexが連続する点だけをクラスタとし、フィルタ後配列の隣接を連続とみなさない。
- quaternionを正規化し、同じ回転・平行移動を適用する。
- clearingはlow returnまたは採用済みobstacleとする。
- 点順序は入力beam順を保持する。

## 5. 実装設計

- `rclcpp`ノードと、ROS非依存の幾何・分類ライブラリに分ける。
- LaserScanから最終PointCloud2へ直接書き込めるよう、候補indexと分類flagの作業バッファを再利用する。
- 現行の`astype(np.float32).tolist()`に相当する中間Python listをなくす。
- 左右処理で共有状態を持たず、callback groupとexecutor構成を明示する。初期実装は現行の実質的な直列性を保つ。
- 取付TFが`/tf_static`由来と確認できた場合だけ、変換を初回取得後にキャッシュする。動的TFまたは更新検出時は各stampで検索する。
- diagnosticsにはsteady timeを使い、現行の0.25秒周期とtimeoutを保持する。

## 6. 試験

- 既存4種のURG関連テストをC++へ移植する。
- range最小・最大、Inf、NaN、空scan、不正metadataを網羅する。
- クラスタ長が閾値未満・一致・超過、およびbeam indexに穴があるケースを検証する。
- 回転、平行移動、非正規化quaternion、無効quaternionを検証する。
- TF失敗、復旧、diagnostic fresh/stale遷移をsteady timeで検証する。
- 新旧のPointCloud2をXYZ、順序、frame、stamp単位で比較する。

## 7. 性能評価

各センサーを個別に測定し、3台同時入力でも測定する。callback時間、TF待ち時間、PointCloud2生成時間、CPU、RSS、diagnostic timer遅延を記録する。

TFキャッシュの効果はC++化の効果と分けて報告する。キャッシュなしでも十分な改善があるか確認する。

## 8. リスクと対策

- 静的と思われたTFが運用中に更新される: `/tf_static`確認なしにキャッシュしない。
- 並列化で出力順や共有diagnostic状態が変わる: 初期版では並列化しない。
- `double`/`float32`変換位置の差で閾値判定が変わる: 現行の型変換位置を試験で固定する。

## 9. 完了条件

全分類・診断・異常系が互換であり、左右同時入力時にも欠落が増えず、対象プロセスのCPU時間またはp95 callback時間が有意に低下すること。

