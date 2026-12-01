# Velocity Command Manager

WHILLに送信する最終的な速度指令を管理する安全制御パッケージである．

平滑化後の `/cmd_vel` に経路速度制限，一時停止要求及び安全判定結果を適用し，`/whill/controller/cmd_vel` に最終速度指令を配信する．状態通知は `/navigation/velocity_command_status` に配信する．システム状態の監視と安全判定は `robot_system_monitor` が担当する．

指令，走行許可及び経路制御情報の失効時には出力を遮断する．起動時は停止状態とし，安全異常の解除には停止状態での明示的な確認が必要となる（経路制御の有無によらない）．Manager自体の停止に備え，ドライバ又は車両側の独立した停止機構が必要である．
