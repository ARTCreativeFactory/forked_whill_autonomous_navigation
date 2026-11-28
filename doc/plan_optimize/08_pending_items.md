# 未実施項目と決定待ち事項

## 1. この文書の目的

処理負荷最適化計画について、実装済み・未実施・前提確認待ちを区別する。
安全性または外部契約に関する判断材料が不足している項目は、推測で実装しない。

## 2. 現在の実装状況

### Ouster障害物フィルタ

実装済み:

- C++コアおよびstandaloneノード
- Python版を既定値として維持する`ouster_filter_impl:=python|cpp`切替
- XYZ fieldの順序変更、追加field、organized cloud、row padding、big-endian入力への対応
- Python版と同じXYZ float32出力layout
- marking順序、binごとの最近傍、同距離tie、非有限値に関するgtest

未実施:

- `-pi/pi`およびazimuth bin境界のPython/C++差分fixture
- 固定seed大規模点群によるPython/C++差分比較
- ROS nodeを実際に起動するtopic/QoS/header統合試験
- rosbagおよび実機でのシャドー運転
- callback時間、CPU、RSS、割り当て、欠落、最大レイテンシの性能評価
- C++版を既定実装へ切り替える採用判断

### URG障害物フィルタ

実装済み:

- 前面URGのC++コア、standaloneノード、gtest
- 左右URGのC++幾何・分類コア、standaloneノード、gtest
- Python版を既定値として維持する`python|cpp` launch切替

未実施:

- diagnosticsのfresh/staleおよび復旧試験
- Python/C++差分比較および性能評価
- static TFキャッシュの評価

static TFキャッシュは、対象変換が運用構成で`/tf_static`から配信されることを確認するまで実装しない。
初期C++版では各scanのstampに対してTFを検索する。

### odom_to_base_link

実装済み:

- Eigen固定サイズ行列を用いるC++コアおよびstandaloneノード
- lever arm、速度、quaternion、共分散、暫定twist covarianceのgtest
- Python版を既定値として維持する`odom_to_base_link_impl:=python|cpp`切替

`odom_to_base_link`はFAST-LIO2を使うSLAM経路だけで起動する。fork元の変更により、EKF経路は
wheel odometry、IMU filter、robot_localizationを使用するため、この実装切替の対象外である。

未実施:

- Python参照値と36要素すべてを直接比較する差分fixture
- Python/C++のtopicおよびTFシャドー比較
- 性能評価およびlaunch切替
- static TFキャッシュ

static TFキャッシュはC++互換版の受入後に独立して評価する。

## 3. 前提条件を満たすまで着手しない項目

### Componentsとintra-process通信

計画上、Ouster/URG C++版の受入完了後に評価する。現時点では各C++版の実装はあるが、
性能・シャドー受入が完了していないため着手条件を満たさない。

現時点ではCostmapを含め、複数ノードを同一containerへ収容する予定はない。
したがってcomponent化は実装せず、standalone C++ノードの受入を優先する。

実装前に次を決定する必要がある。

- 最初にcontainerへ収容するノードと、その直接のC++購読者
- Costmapが同一containerか外部プロセスか
- component unloadまたはcontainer停止時の運用上の復旧方法

### Costmap transport

`always_send_full_costmap=false`は外部配信契約を変えるため、次の調査完了まで変更しない。

- `/local_costmap/costmap`と`costmap_updates`の全購読者一覧
- 各購読者の差分更新対応状況
- RViz、rosbag、監視処理の途中接続・再接続要件
- パケット欠落時に完全なgridを再取得する方法

一つでも差分非対応の必須購読者が存在する場合、`always_send_full_costmap=true`を維持する。
調査対象はリポジトリ内の現行構成と、任意に起動されるrosbag記録とする。外部監視端末は存在しない。

現行RVizは`/local_costmap/costmap`と`costmap_updates`の両方を購読する。一方、任意取得の
rosbagが常に両topicを記録する保証はなく、full topicだけを記録したbagの再構成互換性を証明できない。
このため現時点ではlocal costmapの`always_send_full_costmap=true`を維持する。

### 補助ノード

次の運用要件を決定するまで、出力の無効化やlaunch profileの変更は行わない。

- 本番環境で`/system/performance`が常時必要か
- 本番環境でperformance CSVが常時必要か
- 無人運用時にも音声通知とRVizが必要か

現時点では`/system/performance`、performance CSV、音声通知、RVizをすべて本番要件として維持する。
performance関連は将来不要になる可能性があるため、無効化は運用要件が変更された後の独立変更とする。

`cmd_vel_watchdog`のparameter取得キャッシュは外部出力を変えない候補だが、主要3ノードの
改善後に寄与率を測定してから採用を判断する。

主要3ノード改善後の実機寄与率がまだないため、watchdogおよびperformance monitorの内部変更も
現時点では実施しない。

ただし、C++ executableを性能測定対象として認識するため、process名の識別パターンには
各`*_cpp`名と`odom_to_base_link`を追加済みである。監視周期、topic、CSV schemaは変更していない。

## 4. 実施順序

1. Ousterの未完了互換試験と差分比較を追加する。
2. Ousterをシャドー運転し、性能と外部契約を受け入れる。
3. 前面URG C++版を実装、比較、受入する。
4. 左右URG C++版を実装、比較、受入する。
5. odom_to_base_link C++版を実装、比較、受入する。
6. 運用判断と購読者調査の結果に基づき、Components、Costmap、補助ノードを個別評価する。

