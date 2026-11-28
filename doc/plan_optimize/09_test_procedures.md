# 最適化実装のテスト実施手順

## 1. 共通準備

ROS 2 Humbleをsourceし、リポジトリの親workspaceからRelease buildを行う。
既存workspaceを変更したくない場合は、build、install、logを一時ディレクトリへ分離する。

```bash
cd /home/selab/colcon_ws_tc2026/src/forked_whill_autonomous_navigation

colcon --log-base /tmp/whill_opt_log build \
  --base-paths "$PWD" \
  --packages-select lidar_obstacle_filter \
  --build-base /tmp/whill_opt_build \
  --install-base /tmp/whill_opt_install \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
```

試験環境、対象commit、RMW、CPU governor、パラメータファイルを結果と一緒に記録する。

## 2. 現在実行可能な自動試験

### C++試験

```bash
colcon --log-base /tmp/whill_opt_test_log test \
  --build-base /tmp/whill_opt_build \
  --install-base /tmp/whill_opt_install \
  --packages-select lidar_obstacle_filter \
  --event-handlers console_direct+

colcon test-result \
  --test-result-base /tmp/whill_opt_build/lidar_obstacle_filter \
  --verbose
```

期待結果はfailure、error、skipがすべて0であること。

### 既存Python回帰試験

```bash
cd /home/selab/colcon_ws_tc2026/src/forked_whill_autonomous_navigation
python3 -m unittest discover -s lidar_obstacle_filter/tests -p 'test_*.py'
```

### launch記述の確認

```bash
ROS_LOG_DIR=/tmp/whill_ros_log python3 -m py_compile \
  lidar_obstacle_filter/launch/*.launch.py
```

## 3. Ouster standalone確認

実機での一連の確認には次のスクリプトを使用する。先にworkspaceをbuildしてsourceし、
Ouster driverから`/ouster/points`が配信されている状態で実行する。

```bash
lidar_obstacle_filter/test/run_ouster_real_machine_test.sh 60 \
  /tmp/ouster_filter_acceptance
```

第1引数は記録秒数、第2引数はrosbag出力先である。スクリプトはPython版とC++版を並列起動し、
C++版出力を`/shadow/ouster/*`へremapして入力と両出力を記録する。

Python版を起動する。

```bash
source /tmp/whill_opt_install/setup.bash
ros2 launch lidar_obstacle_filter ouster_obstacle_filter.launch.py \
  ouster_filter_impl:=python
```

別の実行でC++版を起動する。

```bash
source /tmp/whill_opt_install/setup.bash
ros2 launch lidar_obstacle_filter ouster_obstacle_filter.launch.py \
  ouster_filter_impl:=cpp
```

各実行で次を確認する。

- node名が`/ouster_obstacle_filter`
- 入力が`/ouster/points`
- 出力が`/ouster/obstacles`と`/ouster/clearing`
- 入出力QoSがsensor-data profile
- 入力headerのframeとstampが出力に保持される
- 不正frameおよび処理不能なPointCloud2では両出力とも配信されない

## 4. Python/C++シャドー比較

同じ入力topicを両実装へ接続し、C++出力だけを`/shadow`名前空間へ隔離する。
シャドー出力はCostmap、controller、WHILL driverへ接続しない。

比較対象:

- header、frame、stampの完全一致
- 点数、分類、点順序の完全一致
- XYZの要素別絶対・相対誤差
- 入力IDごとの出力有無
- warning/error条件

固定seed合成入力では、空、NaN、Inf、range/height/bin境界、同一bin同距離、field順序、
row padding、organized cloud、endiannessを含める。rosbag比較ではbag自体の欠落を不合格理由にせず、
同じ入力IDに対応する新旧出力だけを比較する。

## 5. URG試験

URG C++実装後、前面と側面を分離して試験する。

```bash
ros2 launch lidar_obstacle_filter urg_front_obstacle_filter.launch.py \
  urg_front_filter_impl:=cpp

ros2 launch lidar_obstacle_filter urg_side_obstacle_filter.launch.py \
  urg_side_filter_impl:=cpp
```

前面URG:

- range最小・最大の直前、一致、直後
- positive infinityの`clear_on_inf=true/false`
- NaN、negative infinity、空scan、不正frame、不正metadata
- beam indexに対応する角度と点順序
- 全beam無効時に配信しないこと

左右URG:

- 元beam indexが連続・不連続のcluster
- cluster点数が閾値未満・一致・超過
- obstacle/clearing heightの全境界
- 平行移動、回転、非正規化quaternion、無効quaternion
- TF欠落、復旧、点なし、分類不能時の配信条件
- diagnosticsの0.25秒周期、fresh/stale遷移、name、level、key

## 6. odom_to_base_link試験

C++実装後、Python版と同一のOdometryおよびTFを入力する。

FAST-LIO2を使用する構成では次のようにC++版を選択する。

```bash
ros2 launch whill_nav2_bringup autonomous_navigation.launch.py \
  odom_to_base_link_impl:=cpp \
  ouster_filter_impl:=cpp \
  urg_front_filter_impl:=cpp \
  urg_side_filter_impl:=cpp \
  prior_2d_map:=<PRIOR_2D_MAP_YAML> \
  prior_3d_map:=<PRIOR_MAP_PATH>
```

`localization_mode:=ekf`ではwheel odometryとIMU filterをrobot_localizationへ入力し、
`odom_to_base_link`を起動しない。そのため`odom_to_base_link_impl`の比較試験はSLAM構成で行う。

- 単位姿勢、任意姿勢、quaternion符号反転、非正規化、ゼロ、NaN/Inf
- lever armがゼロおよび非ゼロ
- linear/angular velocity変換
- 対角、非対角、非対称covarianceの全36要素
- zero twist covariance時の暫定値と一度だけのwarning
- TF欠落と復旧、child frame不正
- `/odom_nav`と`odom -> base_link` TFのframe、stamp、pose一致

frame、stamp、配信有無は完全一致とし、数値許容誤差は試験fixtureごとに明記する。

## 7. 性能評価

各構成を同じマシン、電源設定、RMW、入力、試行回数で測定する。実行順による偏りを避けるため、
Python/C++の順番を入れ替えて複数回実施し、ウォームアップ期間を除外する。

記録項目:

- process CPU時間とCPU使用率
- RSSと取得可能なら割り当て回数
- callback wall timeの平均、p95、p99、最大
- 入力から両publish完了までのレイテンシ
- 入出力メッセージ数、欠落数、最大gap
- DDS送受信量
- controller、odom、cmd_velの最大gap

安全関連の出力差、クラッシュ、欠落増加、controller最大gap悪化が一件でもあれば不採用とする。

## 8. ComponentsとCostmapの受入試験

前提条件を満たした後、standalone、component、component＋intra-processの3構成を比較する。
外部subscriberと同一container subscriberを同時接続し、外部topic契約が維持されることを確認する。

Costmap差分配信を候補にする場合は、full costmapと差分から再構成したgridの全cellを時刻ごとに比較する。
新規購読、途中再接続、パケット欠落、RViz再起動も試験し、必須購読者が完全なgridを再取得できない場合は採用しない。

