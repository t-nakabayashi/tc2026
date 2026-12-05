# robot_navigator パッケージ README

## 概要
`robot_navigator` は `/follower_state` に同梱された有効な目標を追従する時間最適制御を実装し、
`cmd_vel_topic` で指定した `Twist` トピックへ自律速度指令を出力する移動体ナビゲーションノードです。
単体起動では `/cmd_vel`、統合起動では `drive_mode_manager` の mux に渡す `/cmd_vel/autonomous` を
既定出力として扱います。障害物距離を
`ObstacleAvoidanceHint` または `LaserScan` から取得して減速・停止を行い、進行方向を
`visualization_msgs/Marker` で可視化します。試験用に `/cmd_vel` を受け取って自己位置を
配信する `robot_simulator` ノード（同パッケージ内）も併載しています。

## 主な機能
- `/ypspur_ros/odom`・`/localization/pose_enu`・`/follower_state` を監視し、線速度・角速度の時間最適解を近似計算。
- `obstacle_distance_mode` に応じて `/scan` もしくは `/obstacle_avoidance_hint` から前方距離を取得し、
  `min_obstacle_distance` を残すため、現在速度・直前指令・制動減速度・遅延から前進速度を制限する。
- 角速度は PID（`kp=0.65`, `ki=0.001`, `kd=0.02`）で生成し、角度誤差に応じて線速度をスケール。
- `ALIGNING_STOP` では並進を止め、停止点に登録された方位へその場旋回する。
- `/direction_marker` に進行方向を示す矢印 Marker を Publish。
- `log_csv_path` が書き込み可能な場合、制御内部状態を CSV として逐次出力。
- 必要なトピックが揃わない場合は `cmd_vel_topic` にゼロを出力し、WARN ログを一定周期で発行。

## 起動方法
### launch を用いた起動
```bash
ros2 launch robot_navigator robot_navigator.launch.py \
  obstacle_hint_topic:=/obstacle_avoidance_hint cmd_vel_topic:=/cmd_vel
```
- 単体 launch では `cmd_vel_topic` の既定値は `/cmd_vel` です。
- launch 引数で入出力トピックをリマップ可能。`param_file` で任意の YAML を指定できます。
- `obstacle_distance_mode` を `scan` に設定すると `/scan` を購読し、`hint` の場合は
  `/obstacle_avoidance_hint` を使用します。
- 既定ではドライバの `/motion_limits` が必要です。未受信・0.5秒以上の途絶、
  古いstamp、設定と整合しない制動能力ではゼロ速度を出します。
  このトピックを持たないシミュレータと組み合わせる場合だけ `require_motion_limits:=false` を指定します。


### 統合 launch を用いた起動
```bash
ros2 launch robot_navigator all.launch.py use_drive_mode_manager:=true
```
- `all.launch.py` では `drive_mode_manager` の `drive_cmd_mux_node` を併用し、
  `robot_navigator` の自律速度指令は既定で `/cmd_vel/autonomous` へ出力します。
- 最終的な `/cmd_vel` は `drive_cmd_mux_node` が publish するため、実機 bringup では
  他ノードが直接 `/cmd_vel` を publish しない構成にしてください。
- `use_drive_mode_manager:=false` を指定した場合は mux を起動せず、`cmd_vel_topic` の値に従って
  `robot_navigator` が直接 Twist を publish します。

### 実行ファイルを直接起動
```bash
ros2 run robot_navigator robot_navigator
```
- 動作確認には同梱の `robot_simulator`（`ros2 run robot_navigator robot_simulator`）と組み合わせて
  `/cmd_vel` の挙動を確認できます。

## 外部インタフェース
### Subscriber
| 名称 | 型 | 説明 | QoS |
|------|----|------|-----|
| `/ypspur_ros/odom` | `nav_msgs/Odometry` | launch既定の現在速度入力。ノード内の相対名`odom`をremapする。 | RELIABLE / VOLATILE / depth=10 |
| `/motion_limits` | `tc_route_msgs/MotionLimits` | `require_motion_limits=true`のとき、ドライバの実効上限と鮮度を確認する。 | RELIABLE / VOLATILE / depth=1 |
| `/localization/pose_enu` | `geometry_msgs/PoseWithCovarianceStamped` | 現在姿勢（位置・ヨー角）を取得。launch の `pose_enu_topic` で `/localization/pose_enu` などへ変更可能。 | RELIABLE / VOLATILE / depth=10 |
| `/active_route` | `tc_route_msgs/Route` | 道路封鎖の経路更新と、開始点設定時の明示開始待ちを確認する。 | RELIABLE / TRANSIENT_LOCAL / depth=1 |
| `/follower_state` | `tc_route_msgs/FollowerState` | 状態・経路世代・目標・明示開始の受理時刻を同じheartbeatで確認する。 | RELIABLE / VOLATILE / depth=10 |
| `/road_blocked` | `std_msgs/Bool` | 道路封鎖による停止と解除確認に使う。 | RELIABLE / VOLATILE / depth=10 |
| `/obstacle_avoidance_hint` | `tc_route_msgs/ObstacleAvoidanceHint` | `obstacle_distance_mode=hint` のとき使用。 | BEST_EFFORT / VOLATILE / depth=1 |
| `/scan` | `sensor_msgs/LaserScan` | `obstacle_distance_mode=scan` のとき使用（SensorDataQoS）。 | BEST_EFFORT / VOLATILE / depth=1 |
| `/localization/pose_enu_glitch_trigger` | `std_msgs/Bool` | `robot_simulator` が停止中に受信すると `pose_topic` へ単発オフセットを加算。 | RELIABLE / VOLATILE / depth=10 |

### Publisher
| 名称 | 型 | 説明 | QoS |
|------|----|------|-----|
| `/navigation_status` | `tc_route_msgs/NavigationStatus` | 制御周期ごとの出力速度と停止理由。`tracking` / `aligning_stop` / `obstacle_stop` / `target_reached` / `input_stale` / `waiting_input` / `road_blocked`。方位合わせ前の制動中は`aligning_stop`、reason=`braking`。音声案内等の監視用で、走行許可ではない。 | RELIABLE / VOLATILE / depth=10 |
| `/cmd_vel` または `/cmd_vel/autonomous` | `geometry_msgs/Twist` | `cmd_vel_topic` で指定した速度指令。統合起動時は `/cmd_vel/autonomous` を `drive_mode_manager` へ渡す。 | RELIABLE / VOLATILE / depth=10 |
| `/direction_marker` | `visualization_msgs/Marker` | 進行方向矢印。`marker_frame` で指定したフレームに出力。 | RELIABLE / VOLATILE / depth=1 |

> サービス・アクションは提供しません。

## パラメータ
| 名称 | 型 | 既定値 | 概要 |
|------|----|--------|------|
| `max_vel` | double | `1.0` | 線速度の上限 [m/s]。
| `max_w` | double | `1.0` | 角速度の上限 [rad/s]。
| `max_acc_v` | double | `0.7` | 線加速度上限 [m/s^2]。
| `max_acc_w` | double | `0.6` | ドライバとの整合確認に使用する角加速度要求値 [rad/s^2]。ドライバの能力がこれ以上であることを確認する。PID出力自体の変化率制限ではない。
| `max_decel_v` | double | `1.5` | 制動距離の計算で想定する線減速度 [m/s^2]。
| `braking_delay_sec` | double | `0.2` | 通信・driver遅延の設計予算 [s]。制御1周期を別途加算する。
| `require_motion_limits` | bool | `true` | ドライバの実効制限の受信を必須にする。
| `pos_tol` | double | `0.5` | 位置許容誤差 [m]。近接時に角度誤差処理へ切替。一度入ると新しい目標の受信まで解除しない。
| `pos_tol_exit_margin` | double | `0.2` | 離脱判定の余裕として宣言するが、現在の制御では参照しない。
| `ang_tol` | double | `0.25` | 通常追従の角度許容誤差 [rad]。
| `stop_alignment_yaw_tolerance_rad` | double | `0.10` | 停止点の方位合わせの許容角 [rad]。0より大きくπ未満の有限値。followerの同名設定と合わせる。起動後変更不可。
| `stop_alignment_linear_speed_tolerance_mps` | double | `0.03` | 方位合わせの旋回を許可する実測線速度の絶対値上限 [m/s]。正の有限値、起動後変更不可。
| `control_rate_hz` | double | `20.0` | 制御ループ周期 [Hz]。
| `follower_timeout_sec` | double | `1.0` | heartbeatの受信・発行期限 [s]。正の有限値、起動後変更不可。
| `robot_width` | double | `0.6` | 障害物距離評価に用いるロボット幅 [m]。
| `safety_distance` | double | `0.8` | 互換用。現在の制動判定では使用しない。
| `min_obstacle_distance` | double | `0.5` | 停止を指示する距離 [m]。
| `obst_max_dist` | double | `5.0` | 障害物距離として採用する最大値 [m]。
| `obstacle_distance_mode` | string | `"hint"` | `hint` または `scan`。距離取得ソースを切替。
| `marker_frame` | string | `"map"` | Marker の出力フレーム。
| `log_csv_path` | string | `/tmp/control_log.csv` | 同梱YAMLのCSVログ出力先。実機・模擬の共通起動もこのYAMLを読み込む。ノード直接起動時の既定は`~/control_log.csv`。
| `pose_timeout_sec` | double | `1.0` | 自己位置の受信期限 [s]。
| `odom_timeout_sec` | double | `1.0` | odom の受信期限 [s]。
| `obstacle_timeout_sec` | double | `0.0` | 障害物距離の受信期限 [s]。0 で監視無効。
| `road_block_hold_sec` | double | `5.0` | `/road_blocked` による停止の保持時間 [s]。

## 状態管理・処理フロー
1. odom・自己位置・follower状態の鮮度と、経路世代・状態・目標の整合を検査する。
   無効な目標は破棄し、ゼロ速度と停止理由を出力する。
2. 入力が揃うと `compute_time_optimal_cmd_vel()` を呼び出し、角度誤差の PID 制御で角速度を算出。
3. 線速度は角度誤差および障害物距離に基づくスケールを適用し、`max_acc_v` に従って加速度を制限。
4. 目標までの距離と、障害物距離から`min_obstacle_distance`を引いた距離について、
   `v × 遅延 + v² / (2 × max_decel_v)`の制動距離で前進速度を制限する。
   ここで`v`は実測速度と直前指令の絶対値の大きい方。停止が必要なら前進指令をゼロにする。
   目標への角度誤差が許容値を超えている場合、角速度は残り得る。
5. 指令を `cmd_vel_topic` に Publish し、`/direction_marker` で現在の進行方向を可視化する。
6. CSV ログが有効な場合は制御ループの各種値（速度、誤差、障害物距離）を逐次書き出す。

`max_vel`・`max_w`・`max_acc_v`・`max_acc_w`・`max_decel_v`・`braking_delay_sec`・
`require_motion_limits`・`follower_timeout_sec`・`stop_alignment_yaw_tolerance_rad`・
`stop_alignment_linear_speed_tolerance_mps` は読み取り専用として宣言し、起動後に変更できない。
角速度 PID のゲインはパラメータを持たず、実装内の固定値である。

### 停止点の方位合わせ

`route_follower` が停止点の到達半径内で `ALIGNING_STOP` を配信すると、
`target_valid=true` の目標yawへ合わせる。目標XYは到達時の固定位置であり、
自己位置がそこからずれても線速度指令は常に0とする。実測線速度の絶対値が
`stop_alignment_linear_speed_tolerance_mps`（既定0.03 m/s）を超える間は角速度も0にする。
この制動中は `/navigation_status.state=aligning_stop`、`reason=braking` となる。

旋回は目標yawと現在yawの差に対してPIDで行い、許容角は
`stop_alignment_yaw_tolerance_rad`（既定0.10 rad、約5.7°）を使う。
通常追従の `ang_tol` と到達フラグによる旋回停止は適用せず、各周期で角度を判定する。
followerとnavigatorの許容角・並進速度閾値は同じ値に設定する。両ノード間の設定一致は自動照合しない。
followerは方位一致に加えて、並進0.03 m/s未満・角速度0.03 rad/s未満が2秒続くことを確認する。
followerが `WAITING_STOP` に移ると目標を破棄し、線速度・角速度を0にする。
信号認識の開始と停止解除の入力判定はfollowerが担当する。

方位合わせ中も入力期限、目標の有効性、運動能力、道路封鎖の停止条件を適用する。
前方障害物の距離制限は並進に対するものであり、旋回時の車体全体の空き領域は検証しない。
許容角・速度閾値は制御上の判定条件で、実車の姿勢精度や静止を保証する値ではない。

## 動作確認手順
1. `robot_simulator`（当パッケージ内）を起動し、最終 `/cmd_vel` を受け取って `pose_topic`（既定 `/localization/pose_enu`）・`/ypspur_ros/odom` を配信させる。
2. `route_manager` の `/active_route` と、`route_follower` の `/follower_state` を供給する。
   `/active_target` 単独では走行目標を与えられない。
3. `obstacle_monitor` を起動して `/obstacle_avoidance_hint` を供給するか、`obstacle_distance_mode:=scan`
   として `/scan` を直接購読させる。
4. 同梱`robot_simulator`は`MotionLimits`を継続配信するため、`require_motion_limits:=true`で
   `robot_navigator`をlaunchする。単体構成では `/cmd_vel`、統合構成では `/cmd_vel/autonomous` と
   `/drive_mode_status`、最終 `/cmd_vel`、`/direction_marker` の挙動、CSV ログの内容を確認する。

停止点の方位合わせは、ROSノードを起動しない制御試験と、実follower・メッセージ生成・
navigatorのcallbackを接続した理想運動学の閉ループ試験で確認している。
約29°と約174°の初期方位差、並進指令0、制動中の旋回抑止、先行解除入力の破棄、
入力途絶時の停止を確認した。該当試験は `tests/test_stop_alignment_control.py` と
`../route_follower/tests/test_stop_heading_integration.py` にある。
`../route_follower/tests/test_stop_heading_simulator.py` は、実follower・navigator・同梱simulatorを
隔離DDSで接続し、方位収束、車輪停止確認、待機中の方位逸脱と解除を確認する。
同梱simulatorは慣性なしの運動学モデルであり、実機旋回、制動距離・時間、信号の画角は未確認である。

## デバッグのヒント
- CSV ログが生成されない場合は `log_csv_path` のディレクトリ権限を確認してください。
- `obstacle_distance_mode` が `scan` で距離が常に `None` となる場合は `/scan` の FOV がロボット幅帯を
  カバーしているか確認します。
- WARN ログのスロットルが頻発する場合は、入力トピックの QoS やリマップ設定を再確認してください。
- `robot_simulator` の `pose_topic` に付与されるノイズはガウス分布（位置 `pose_noise_std_m`、ヨー角 `yaw_noise_std_deg`）を
  各 publish ごとにサンプリングして加算する実装です。標準偏差を 1.0 に設定すれば平均的には 1m 規模の
  ばらつきが常時発生しますが、「停止中にごくまれに 1m だけジャンプする」ような突発外れ値を再現する
  自動発火はありません。単発のステップ状誤差には次節の実装済み外部トリガを使います。

## 自己位置外れ値を模擬するための実装（外部トリガ方式）
`robot_simulator`は外部トリガ入力で単発の自己位置オフセットを付与します。確率分布による自動発火は行わず、
テストスクリプトや人間操作で明示的に発火させることで再現性を確保します。

- **トリガトピック**: `/localization/pose_enu_glitch_trigger`（`std_msgs/Bool`）。`data=true` を受信した瞬間に 1 回
  だけオフセットを予約し、停止状態で `glitch_wait_after_stop_sec`（既定 5 秒）の待機後に
  `pose_topic` へ反映します。一度適用されたオフセットは `data=false` を受信するまで同じ値のまま
  付与され続けます。走行中にトリガを受けた場合は「停止するまで予約」を保持し、停止と
  クールダウンを満たしたタイミングから待機を開始します。連続発火を防ぐため、
  `glitch_cooldown_sec` 経過まで後続トリガは無視します。false を送れば予約・適用中の外れ値を
  即時クリアできます。
- **停止条件の併用**: `cmd_vel` の線速度・角速度が閾値（`glitch_linear_stop_threshold`、
  `glitch_angular_stop_threshold`）未満のときだけトリガを有効化し、走行中の意図しない外れ値挿入を
  防ぎます。
- **オフセット生成**: 既存のガウスノイズとは別に、`glitch_radius_min_m`〜`glitch_radius_max_m`
  の一様分布から半径をサンプリングし、方向一様の 2D オフセットとヨー角オフセット
  （`glitch_yaw_min_deg`〜`glitch_yaw_max_deg` の一様分布を正負ランダム符号で付与）を単発で
  加算します。既定値は位置 2〜3m、ヨー角 60〜90 度の跳びが必ず発生します。
- **共分散更新**: 外れ値付与時は共分散の下限を位置 `glitch_cov_floor_m2`、ヨー角
  `glitch_yaw_cov_floor_deg2` に引き上げ、自己位置信頼度低下を表現します。通常 publish 時は設定された
  共分散を使用します。
- **ログとデバッグ**: 受信値・適用オフセット・クールダウン残り秒数を INFO で記録し、false トリガ
  など無視した条件も DEBUG/INFO で把握できます。


## 入力途絶時の停止

自己位置の座標・四元数と車輪速度の全成分には有限値を要求する。自己位置の四元数は
ノルムの二乗と1との差が0.001以内であることも確認する。不正な値は受信履歴と保持値を
無効化して即時ゼロ指令を出す。走行許可後の不正入力は、正常値の受信復帰だけでは再開せず、
入力が揃った後の新しい手動開始を要求する。`tests/test_invalid_motion_inputs.py` は
方位合わせ中を含むこの動作をROS通信なしで検査する。

`pose_timeout_sec`、`odom_timeout_sec` はそれぞれ既定 1.0 秒である。
`/localization/pose_enu` または odom が未受信、または受信間隔が閾値以上の場合、
制御タイマーでゼロ速度を発行し、保持目標・PID・到達フラグ・前回指令をクリアする。
走行目標を一度受理した後の途絶では、入力復帰に加えて下記の明示再開を必要とする。
判定時刻は実機で `time.monotonic()`、`use_sim_time=true` ではROS時計とする。
低速物理計算や一時停止のwall時間を模擬入力の欠測に数えない。
ROSメッセージ自体のstampの鮮度はこの監視では検証しない。融合ノード側で別に監視する。
古い内容の再配信、LiDAR の途絶、自己位置の品質低下、ノード自体の停止は別途対策が必要である。
ROS非依存の `input_watchdog_core.py` が監視を担当し、testsで境界・復帰を確認する。

`obstacle_timeout_sec`（既定0:監視無効）を正の秒数にすると、
選択したscan/hint入力の未受信・途絶時に速度をゼロにする。
icart_bringupの共通実機profileは1秒を設定する。手動速度系には適用しない。

同梱robot_simulatorの契約既定は最大線速度2.0 m/s・角速度3.0 rad/s、
線加速度0.7 m/s²・線減速度1.5 m/s²・角加速度1.5 rad/s²である。
加減速値は契約として配信される値であり、シミュレータの速度更新に物理的な加減速を再現するものではない。

## 開始点設定時の待機

`resume_target_gate.py` の `ResumeTargetGate` が、開始待ちの世代、開始を受理した世代、
目標に要求する発行時刻を保持する。ROSノードはメッセージをこの判定へ渡し、
目標破棄・PID初期化・ゼロ速度の発行を担当する。判定クラス自体は速度指令を出さない。

`active_route.require_manual_start=true` を受信すると以前の目標を破棄し、速度ゼロを出力する。
同じルート世代の `follower_state=RUNNING` / `AVOIDING` / `ALIGNING_STOP` と、そのルート発行時刻以降の目標を受け取るまで
目標を受理しない。開始待ちの間に以前の目標へ戻ることを防ぐ。待機中の状態通知は
`waiting_input` とする。通常走行時の有効性は `TargetGuard` でも検査する。
開始直後のRUNNING通知を受信せず回避へ移った場合も、AVOIDINGの有効な目標を受理する。
別世代の通常ルートを受理した場合は、前の開始点に対する待機を解除し、新世代の目標を待つ。

ルート発行時刻と等しい目標は受理する。待機解除後は通常の目標受理へ戻り、
新しい開始点設定を受けると開始通知を再び待つ。境界・通知順序・世代の入替えは
`tests/test_resume_target_gate.py`、ROSメッセージからの反映は
`tests/test_navigator_selected_start.py` で確認する。

## 目標の有効期限と異常復旧

`target_guard_core.TargetGuard` は `FollowerState` の状態・経路世代・目標を一体として検査する。
`RUNNING` / `AVOIDING` / `ALIGNING_STOP`、`target_valid=true`、現在の `active_route.version` との一致を要求する。
目標の座標系は `active_route.header.frame_id` と一致し、位置・姿勢は有限で単位quaternionを持つ必要がある。
可視化用の `marker_frame` はこの判定に使わない。

`FollowerState.header.stamp` はheartbeatの発行時刻、`target.header.stamp` は指令発行時刻である。
同じ指令の再送では目標stampを保持するので、長い区間でも目標stampの古さだけでは失効しない。
heartbeatは受信間隔と発行からの経過がともに `follower_timeout_sec` 未満、未来許容は0.2秒とする。
受信callbackと制御timerの両方で検査する。経路更新中も最後のheartbeat期限を引き継ぐ。
同世代の指令stampの巻戻り、古い/不正なheartbeat、不正目標は拒否する。
`/active_target` は表示・座標変換用の互換出力であり、navigatorは購読しない。
起動時に入力先を変える場合は `follower_state_topic` と `active_route_topic` を指定する。
`active_target_topic` は既存起動コマンドとの互換引数で、走行目標の入力先を変更しない。

| 条件 | 動作・復帰 |
| --- | --- |
| ERROR・未知状態・不正目標 | 受信callbackで目標を破棄し、線速度・角速度ゼロを発行。明示再開が必要。 |
| heartbeat途絶 | 期限到達後の最初の制御timerで同じ停止処理。既定20 Hzでは検出後1周期以内に指令を出す。 |
| IDLE・WAITING_STOP・STAGNATION_DETECTED・WAITING_OBSTACLE・WAITING_REROUTE・FINISHED | 保持目標を破棄してゼロ速度。通常の信号解除・再経路設定では、新しい有効な状態と目標で進行する。 |
| 初回起動 | 経路・heartbeat・必須入力一式が揃うまで待つ。初回の入力到着順だけでは異常復旧を要求せず、follower側の開始条件に従う。 |

異常からの復旧は次の順序とする。

1. 利用者が通信・入力異常を解消し、最新のfollower状態が復帰したことを確認する。
   自己位置・odom・必須のMotionLimits・有効化した障害物入力も新鮮になるまで、開始受理を認めない。
2. ERRORはfollowerで終端状態である。近傍開始点を設定し直すなどして新しい開始待ち経路を適用する。
3. 利用者が「自律走行開始／再開」を押す（`manual_start=true`）。followerは受理時刻を
   `manual_start_stamp` に入れ、同じ地点でも新しい指令stampを発行する。
4. navigatorは「異常検出と復帰heartbeatより後の開始受理時刻」と「開始以降の新しい目標」を
   同じ最新状態で確認して再開する。途絶前・途絶中の開始操作や、通信復帰だけでは再開しない。

停止理由は `/navigation_status.reason` とWARNログに出す。`follower_timeout` は `input_stale`、
非走行状態や明示再開待ちは `waiting_input` とする。停止指令の発行と実測車輪の停止は別であり、
実機の停止時間・停止距離・停止位置は受入確認が必要である。

境界・復旧は `test_target_guard_core.py`、状態/目標とROS出力の接続は隔離ネットワークの
`test_target_lifecycle.py` で確認する。全送受信ノードは同じ `tc_route_msgs` の生成型を使う。

## 関連文書

[robot_navigator 詳細設計書](docs/robot_navigator_詳細設計書.md) を参照する。

## 最終回復の低速追従

`AVOIDING`中は通常回避・最終回復とも位置許容を`min(pos_tol, 0.20m)`にする。
通常回避の2点について、followerの到達半径0.25mの内側まで追従するためである。
`RUNNING`と`AVOIDING`が切り替わると、同じ位置・指令stampでも到達フラグとPID履歴を初期化する。

有効なFollowerStateのobstacle_phaseがrecovery_executing、recovery_local_avoiding、recovery_returningの場合、0.2m/s・0.3rad/s以下で追従する。
次の目標への方位差が0.10radを超える間は並進しない。障害物距離を受信中も、旋回を止める方位差は同じ0.10radとする。
待機・無効目標・入力途絶の停止契約は通常と共通である。

回避試行後に同じウェイポイントで `no_space` になると、`OBSERVING_SIDE` で現在方位から登録空き幅の広い側へ45度その場旋回する。左右同幅なら右を選ぶ。
旋回後の観測で前方が開けば追従に戻る。閉塞が続く場合は停止確認から再試行時間（既定10秒）を待ち、回避候補がなければ次の45度旋回に入る。
