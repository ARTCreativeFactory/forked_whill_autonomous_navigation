# 改善単位04: odom_to_base_linkのC++移行

## 1. 目的

小さな固定サイズ行列に対するPython/NumPy配列生成、Odometryのdeepcopy、毎callbackの静的TF検索を見直し、同じpose、twist、covarianceおよびTFをより短い占有時間で生成する。

## 2. 維持する外部仕様

- node名 `odom_to_base_link`
- 既定入力 `/Odometry`、出力 `/odom_nav`
- パラメータ `input_topic`、`output_topic`、`base_frame`
- 入力odom frameとIMU child frameの検査
- `/tf`へ`odom -> base_link`を送信
- 入力headerの保持
- zero twist covariance時の暫定対角共分散と一度だけのwarning
- TF欠落、NaN/Inf、無効quaternion時は配信しない

## 3. 数値アルゴリズム

現行のHamilton積、quaternion正規化、lever arm補正、twist座標変換、pose/twist Jacobianによる共分散変換を変更しない。Eigenの固定サイズ型を用い、行列の意味と掛ける順序を現行コードに対応付ける。

36要素の共分散は全要素を比較し、対角要素だけで互換と判断しない。

## 4. 実装設計

- `rclcpp`、`tf2_ros`、Eigen固定サイズ行列で実装する。
- 出力Odometryは入力を値コピーしてから変更対象fieldを上書きし、未使用fieldの欠落を防ぐ。
- TransformStampedは必要fieldを明示的に設定する。
- `T_imu_base`が静的TFであることを確認後、translation、quaternion、回転行列、twist Jacobianの固定部分をキャッシュする。
- pose Jacobianは姿勢に依存するlever arm部分だけをcallbackごとに更新する。
- zero twist covariance用配列を定数として保持する。
- TFキャッシュを導入するコミットはC++移行本体から分離し、キャッシュなしの互換版を先に成立させる。

## 5. 試験

- 単位姿勢、任意姿勢、ゼロ/非ゼロlever armを手計算fixtureで検証する。
- linear/angular velocity双方の変換を検証する。
- 対角、非対角、非対称入力を含む共分散36要素を新旧比較する。
- quaternionの正規化、符号反転表現、ゼロ、NaN/Infを検証する。
- child frame不正、TF欠落と復旧、一度だけのwarningを検証する。
- 出力OdometryとTFのframe、stamp、poseが一致することを確認する。

## 6. 許容誤差

frame、stamp、配信有無は完全一致とする。数値はdouble精度の絶対・相対誤差を設定し、符号反転した同値quaternionは回転として同値かつ、可能なら現行と同じ符号を維持する。共分散差によってEKF結果が変わらないことをシャドー運転でも確認する。

## 7. 性能評価

- odometry周期ごとのcallback時間
- TF lookup待ちと演算時間の内訳
- CPU、RSS、割り当て回数
- `/odom_nav` rate、最大gap、入力から出力までの遅延

## 8. 完了条件

全メッセージfieldと共分散が許容差内で一致し、EKF/consumerへ接続しないシャドー運転で継続的な差がなく、callback占有時間が有意に低下すること。

