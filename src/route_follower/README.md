# route_follower パッケージ README

## 概要
`route_follower` は `route_manager` から配信される `/active_route` を追従し、
現在の状態・経路世代・走行目標を `/follower_state` にまとめて配信する経路追従ノードです。ROS 2
ラッパ層 (`route_follower_node.py`) とロジック中核 (`follower_core.py`) を分離し、滞留検知と
`/report_stuck` サービス呼び出しを統合しています。

## 主な機能
- `/active_route` 受信時に `FollowerCore` へ適用。通常ルートは `start_immediately` に従い、`require_manual_start=true` は新しい開始入力を待つ。
- `/localization/pose_enu`・車輪オドメトリ・`/obstacle_avoidance_hint`・`/sig_recog`・`/manual_start` を購読し、追従状態や滞留判定に利用。
- `FollowerCore.tick()` の結果を `/active_target` と `/follower_state` へ出力し、滞留統計も Publish。
- 明示的な経路封鎖では `/report_stuck` で新しい経路を待つ。通常区間では回避失敗・再計画失敗・無応答・ヒント不足を不明として停止し、局所回避を再評価する。選択課題Aの封鎖後は新経路を待つ。
- `/follower_state` を制御周期で配信し、`/active_target` は表示用の目標として `resend_interval_sec` ごとに再送。

GPTテストモードは `/route_follower/set_gpt_test_mode`（`std_srvs/SetBool`）で切り替え、
実値を `/follower_state.gpt_test_mode` に配信する。最終回復は `recovery_enabled=false` が既定で、
この構成ではGPTテストモードのON要求を拒否する。最終回復を明示的に有効にした構成だけで、
通常回避1回失敗で最終回復へ進む試験用設定を利用できる。
GPTテストモードの既定はOFF、ノード再起動で解除する。GUI操作は[robot_consoleの運用手順](../robot_console/README.md#gptテストモード)を参照する。

## 起動方法
```bash
ros2 launch route_follower route_follower.launch.py \
  arrival_threshold:=0.6 \
  control_rate_hz:=20.0 \
  resend_interval_sec:=1.0 \
  start_immediately:=true \
  target_frame:=map
```

- launch 引数はノードパラメータへそのまま反映される。
- `param_file` で YAML (`params/default.yaml`) を差し替えることも可能。

## 外部インタフェース
### 購読トピック
| 名称 | 型 | 説明 | QoS |
|------|----|------|-----|
| `/active_route` | `tc_route_msgs/Route` | 追従対象ルート。`Route.version` と `start_index` を `FollowerCore` に転送。 | RELIABLE / TRANSIENT_LOCAL |
| `/localization/pose_enu` | `geometry_msgs/PoseWithCovarianceStamped` | 現在姿勢。2D yaw を算出して `FollowerCore` へ投入。 | RELIABLE / VOLATILE |
| `/ypspur_ros/odom`（内部名 `odom`） | `nav_msgs/Odometry` | 車輪の並進・角速度による停止判定。launch の `odom_topic` で選ぶ。 | BEST_EFFORT / VOLATILE |
| `/obstacle_avoidance_hint` | `tc_route_msgs/ObstacleAvoidanceHint` | 障害物回避ヒント。最新値を統計化し滞留判定に利用。 | BEST_EFFORT / VOLATILE |
| `/obstacle/layers` | `tc_perception_msgs/ObstacleLayers` | 水平スライス層の観測値。回避幅の上限に使う。未受信でも動作する。 | BEST_EFFORT / VOLATILE |
| `/navigation_status` | `tc_route_msgs/NavigationStatus` | 最終回復中の実際の障害物停止を確認し、同じ進行区間の近いWPへ復帰する。 | RELIABLE / VOLATILE |
| `/road_blocked` | `std_msgs/Bool` | 道路封鎖入力。Coreで最新状態を保持する。 | RELIABLE / VOLATILE |
| `/manual_start` | `std_msgs/Bool` | TRUE 受信で開始・停止点からの再開を要求。FALSE は開始入力の解除であり、走行停止ではない。 | RELIABLE / VOLATILE |
| `/sig_recog` | `std_msgs/Int32` | 信号認識結果（1=GO, 2=NOGO 等）。 | RELIABLE / VOLATILE |

### 配信トピック
| 名称 | 型 | 説明 | QoS |
|------|----|------|-----|
| `/avoidance_status` | `tc_route_msgs/AvoidanceStatus` | 採用した局所回避のID、開始時のロボット正面を基準とする左右・横移動距離、active/completed/cancelled。制御周期で配信し、音声案内に使用。 | RELIABLE / VOLATILE |
| `/active_target` | `geometry_msgs/PoseStamped` | 表示・互換用のターゲット Pose。`target_frame` を frame_id に設定。単独では走行を許可しない。 | RELIABLE / VOLATILE |
| `/recog_flag` | `std_msgs/Int32` | 信号認識の実行制御。 | RELIABLE / VOLATILE |
| `/follower_state` | `tc_route_msgs/FollowerState` | 状態・route_version・有効な目標・開始入力の受信時刻・滞留統計を制御周期で配信。 | RELIABLE / VOLATILE |

`/follower_state.header.stamp` は各周期の発行時刻で、navigator が通信の鮮度を確認する。
`target_valid` は `RUNNING`・`AVOIDING`・`ALIGNING_STOP` で、同じ周期に目標がある場合だけ true となる。
`ALIGNING_STOP` の目標は方位合わせ専用で、navigator は並進指令をゼロにする。
`target` はその目標の PoseStamped で、状態・経路世代と同一メッセージ内で対応する。
その他の状態や目標がない周期では `target_valid=false`、`target` は初期値とする。

`target.header.stamp` は指令の発行時刻であり、同じ目標の再送では更新しない。
経路世代・ウェイポイント・位置・姿勢の変更、または新しい `manual_start=true` の受信により更新する。
`manual_start_stamp` は follower が最後に true を受信した ROS 時刻を保持する。初期値は0で、false では変更しない。
これらにより navigator は通信の復帰と利用者の新しい開始操作を区別する。

### サービスクライアント
| 名称 | 型 | 説明 |
|------|----|------|
| `/report_stuck` | `tc_route_msgs/srv/ReportStuck` | 滞留判定時に呼び出し。現在 index やオフセット履歴を送信し、再計画方針を受け取る。 |

### action クライアント
| 名称 | 型 | 説明 |
|------|----|------|
| `/request_avoidance_advice` | `tc_route_msgs/action/RequestAvoidanceAdvice` | `use_ai_advice` が true のとき、停止中に回避の助言を要求する。通常区間ではserver未起動・無応答・不採用でも停止確認の20秒後に局所回避を検討する。 |

## パラメータ
| 名称 | 型 | 既定値 | 概要 |
|------|----|--------|------|
| `arrival_threshold` | double | `0.6` | Waypoint 到達判定距離[m]。 |
| `stop_alignment_yaw_tolerance_rad` | double | `0.10` | 停止点の登録方位への許容誤差[rad]。正かつpi未満の有限値。起動後変更不可。navigator側の同名設定と揃える。 |
| `stop_alignment_linear_speed_tolerance_mps` | double | `0.03` | 停止方位合わせの停止確認に使う並進速度上限[m/s]、境界を含まない。正の有限値、起動後変更不可。navigator側の同名設定と揃える。 |
| `stop_alignment_angular_speed_tolerance_rps` | double | `0.03` | 停止方位合わせの停止確認に使う角速度上限[rad/s]、境界を含まない。正の有限値、起動後変更不可。 |
| `stop_alignment_stop_hold_sec` | double | `2.0` | 並進・角速度がともに上限未満であることを連続確認する時間[s]。正の有限値、起動後変更不可。 |
| `control_rate_hz` | double | `20.0` | `FollowerCore.tick()` を呼ぶ周期[Hz]。0 以下の場合は 20Hz に補正。 |
| `resend_interval_sec` | double | `1.0` | `/active_target` 再送周期[s]。0 以下の場合は 1.0 秒に補正。 |
| `start_immediately` | bool | `true`（YAML は `false`） | 通常ルート受信後に自動で RUNNING へ遷移するか。`require_manual_start=true` は新しい開始を待つ。 |
| `target_frame` | string | `"map"` | Publish する Pose の frame_id。 |
| `avoid_back_offset_m` | double | `0.5` | 回避起点を進行方向後方へ下げる距離[m]。有限・非負を要求し、不正なら起動を拒否。 |
| `avoidance_progress_timeout_sec` | double | `15.0` | 通常回避の各局所目標に0.15m以上近づくまでの上限[s]。正の有限値、起動後変更不可。進捗がなければ停止し、停止確認から10秒後に別候補を試す。 |
| `avoid_rejoin_max_waypoints` | int | `5` | 回避完了後に進める最大WP数（現在indexからの増分）。0でスキップ無効。起動時に設定し、変更には再起動が必要。 |
| `avoid_rejoin_max_distance_m` | double | `15.0` | 現在の追従WPから復帰候補までの累積経路長の上限[m]。0でスキップ無効。起動時に設定し、変更には再起動が必要。 |
| `use_ai_advice` | bool | `false` | 停止時にGPTで分類するか。既定ではLiDARだけで初回20秒・再試行10秒の局所回避を使う。 |
| `advice_trigger_hold_sec` | double | `0.0` | 車輪停止と前方閉塞の確認後、要求までの追加待機[s]。 |
| `advice_wait_limit_sec` | double | `10.0` | 停止確認からの回答期限[s]。以後は不明として停止確認から合計20秒まで待つ。 |
| `advice_cooldown_sec` | double | `0.0` | 前回の要求から再要求までの時間[s]。 |
| `advice_cooldown_m` | double | `3.0` | 前回の要求地点からの移動距離[m]。時間かこの距離のどちらかで再要求できる。 |
| `advice_budget_per_min` | int | `0` | 直近60秒の要求回数の上限。0で無制限。 |
| `advice_budget_total` | int | `0` | 走行全体の要求回数の上限。0で無制限。 |
| `avoidance_retry_wait_sec` | double | `10.0` | 回避失敗後の停止確認、または候補不足の再評価から次の通常回避を試すまでの時間[s]。 |
| `max_obstacle_wait_sec` | double | `20.0` | AI無効時の初回停止確認から回避を検討するまでの時間[s]。AI有効時は人・ロボット・不明等の待機上限。 |
| `signal_queue_approach_distance_m` | double | `15.0` | 待機停止線の手前で列追従を開始する経路距離[m]。0で直前の停止点から適用する。 |
| `layer_clearance_timeout_sec` | double | `2.0` | 実測空き幅を回避幅の上限に使う鮮度[s]。 |
| `road_blocked_confirmation_sec` | double | `5.0` | `/road_blocked` の封鎖継続を確認する時間[s]。負の場合は 0.0 に補正。 |

走行時の値は `params/default.yaml` を正とする。実機・模擬の共通起動と launch はこの YAML を
読み込む。既定値のうち `start_immediately` と `use_ai_advice` はノードが宣言する値と YAML の値が異なり、
パラメータを与えない `ros2 run` では宣言側の値が有効になる。

Coreの回避幅は `avoid_min_offset_m=0.35`、`avoid_max_offset_m=5.0`、
前進距離は `avoid_forward_clearance_m=2.0` が既定で、この3値はROSパラメータとして公開しない。
幾何設定は有限・非負、最低幅は全体上限以下、前進距離は正であることを検査する。
不正な `avoid_back_offset_m` は起動時に拒否する。設定を訂正して再起動する。

通常回避の横シフト点・前進点は、目標まで0.25m未満で到達とする。
navigatorは`AVOIDING`中の位置許容を`min(pos_tol, 0.20m)`にし、その内側まで追従する。
通常WP・停止点は`arrival_threshold`を使う。通常回避に最終回復の低速制限は適用しない。

各側の必要横移動量・許容上限との中間・許容上限を候補とし、必要量が幅に収まらない側も
上限までの候補を調べる。初回は必要量が収まる小さな横移動を優先する。
同じWPでは直近32回の選択履歴を使い、選択回数の少ない側・横移動量を優先する。
候補は左右と25cm単位の横移動量で識別し、停止点境界・最新の幅制限を毎回検査する。
試行回数に上限は設けない。候補がない間は停止して10秒ごとに再評価する。
旋回や車輪の微速だけでは進捗扱いにせず、自己位置から目標までの距離を監視する。
L字以外の経路や、車体全体の通過可能性を探索・保証する機能ではない。

## 回避完了後の復帰先

復帰候補は、現在の追従WPから最大5点先、かつ累積経路長15 m以内の両方を満たす区間に限る。
例えば303番からの検索では308番を上限とし、その手前で15 mに達すればさらに範囲を狭める。
距離は現在の追従WPから経路の線分長を足した値で、車体からの直線距離ではない。
候補線分の終点が上限を超える場合、その線分は採用しない。

範囲内でも現在の進行区間と逆向きの区間を除外し、射影点が0.1 mより後方の区間も除く。
残った区間から最寄りを選び、その終点を復帰候補とする。候補がなければ元の追従WPを維持する。
候補までに停止線・信号停止点がある場合は最初の停止点を優先し、飛ばさない。
点数・距離の不正設定は起動時に拒否する。片方を0にすると、常に元の追従WPへ復帰する。

`tests/test_avoidance_rejoin.py` は点数・距離の境界、停止点、逆向き区間、設定値と
回避完了時の目標出力を検査する。つくばの記録位置では303番から304番への復帰を確認した。
実機での修正後の回避走行は未検証である。

## 状態管理・処理フロー
### Follower 状態遷移
`FollowerCore` は以下の状態を持ち、`/follower_state.state` に文字列として出力します。

| 状態 | 説明 |
|------|------|
| `IDLE` | ルート未適用、または明示開始待ち。`start_immediately=false` および `require_manual_start=true` は新しいmanual_startを待つ。 |
| `RUNNING` | 通常追従中。 |
| `ALIGNING_STOP` | 停止半径内で並進を止め、停止点の登録方位へその場旋回する。 |
| `WAITING_STOP` | 停止点の方位合わせと車輪停止確認の後に待機。待機開始後のmanual_startで再開し、信号停止はsig_recog=1でも再開。 |
| `STAGNATION_DETECTED` | 滞留検知後の判断中。AI助言待ちでは複数周期続き、走行目標は無効とする。 |
| `WAITING_OBSTACLE` | 人・ロボット・不明・回答失敗の通過待ち、および回避・再計画失敗後の不明待機。新鮮な前方開通で保持目標へ、通常区間は停止確認から合計20秒で再評価し、信号待機列は新鮮な前方開通まで停止を継続する。 |
| `AVOIDING` | 回避サブゴール（横オフセットなど）を実行中。 |
| `WAITING_REROUTE` | 再計画待ち。新しい `/active_route` の適用で再開する。 |
| `FINISHED` | 最終 Waypoint へ到達。 |
| `ERROR` | 経路未適用や停止設定の不正。自己復帰しない。障害物回避・再計画の失敗回数では移行しない。 |

### `/report_stuck` 呼び出しフロー
1. `FollowerCore` が滞留を検知すると `WAITING_REROUTE` に遷移し、ノード側で `/report_stuck` を非同期呼び出しする。同じ待機窓では1件だけ呼び出す。
2. リクエストには `route_version`・`current_index`・`current_wp_label`・現在 Pose・滞留理由・ヒント統計を含める。
3. `DECISION_FAILED`、呼び出し例外、または新経路の待機期限に達した場合は、現在経路を保持して不明の待機へ戻る。GPT・再計画の再確認を必須にせず、通常区間で停止確認から20秒で局所回避を再評価する。
   再計画中・欠測中も同じ停止確認時刻を使い、期限を延長せず、新鮮なLiDAR・車輪停止・許容幅・停止点境界が成立してから実行する。
   要求を経路世代・追従点・連番で識別し、古い結果は破棄する。無応答の要求を取消し、次の試行を妨げない。
4. それ以外の `decision_code` と `offset_hint` はログに出すだけで追従判断に使わない。新しい`/active_route`の配信で再開するほか、再計画待ちでも新鮮な前方開通を確認すれば保持経路へ戻る。

### 選択課題Aでの封鎖と経路変更

A区間では通常の追従と局所回避を行う。同じ障害物に対して回避動作が再停止・進捗なしで終了するたびに失敗を1回記録する。
1回目と2回目の失敗後は通常の待機・再試行を行い、3回目の失敗時に停止してその通路を除く経路を要求する。
回避が完了した時点で失敗履歴を消去する。観測更新やヒント欠測は失敗回数に含めない。
再計画で分岐へ戻るときはscanと路面観測で次の目標までの離隔を確認する。

プランナは封鎖した通路を両方向から除外する。CP通路O11–O13をまだ通過していない場合は、どちらかの向きで同通路を通ってゲートへ戻る経路を求める。
進入側端点から反対側端点までの到達を再計画履歴に反映する。通過後はゲートへの帰路だけを求める。
再計画失敗時は停止を維持する。課題を断念する場合は非常停止し、ゲート外で「A失敗：出口から再開」の手順に従う。

## 停止点での方位合わせ

停止線・信号停止点の到達半径に入ると、その時点の自己位置XYを目標に固定し、
停止ウェイポイントに登録されたyawへ向きを合わせる。隣接点が密集した経路でも
登録方位を維持するため、次点への方角は用いない。navigatorは並進指令をゼロにし、
実測並進速度が0.03 m/s以下になってから旋回する。

方位誤差が0.10 rad（約5.7度）以内、かつ車輪の並進速度0.03 m/s未満・角速度0.03 rad/s未満を
2秒連続で確認すると `WAITING_STOP` へ進み、信号停止点では `recog_flag=1` にする。
車輪オドメトリには計測時刻・受信間隔とも0.5秒以内を要求する。最初から向きが合っていても
停止確認を省略しない。方位合わせ中や待機への遷移周期に受けた青信号・開始入力は
停止解除に持ち越さない。通信異常からの手動復帰に使う受信時刻は保持する。
待機中に誤差が許容値の1.5倍を超えると再度方位を合わせる。解除入力がある周期は
通常の許容値で検査し、外れていれば入力を破棄して方位合わせへ戻る。
待機中に車輪が動いた場合やオドメトリが途絶した場合も、解除入力を破棄して方位合わせへ戻る。
この停止確認窓は滞留検出用の低速判定から独立している。

待機・方位合わせ中の経路更新では、ラベル・停止座標・停止属性が同じ停止点なら現在位置で
新しい登録方位に合わせ直す。座標や属性の変更、別の点への切り替えでは `IDLE` で新しい開始操作を待つ。
`require_manual_start=true` は同じ停止点でも開始操作を要求する。
停止中の経路変更で開始待ちに入った場合、後続の経路更新だけではその要求を解除しない。

自己位置の非有限値や不正な四元数は進捗判定に使わず、目標を無効にして解除入力を破棄する。
方位合わせ・信号待ち中なら方位合わせ状態で保持し、正常な自己位置を受けてから再評価する。
navigator側の入力異常による停止からの復帰には、新しい手動開始が必要になる。

## 停止点を越える回避の抑止

局所回避では、未解除の最初の停止点を境界とし、経路の進入方向に対して停止点より先へ
出る候補は前進終点を境界の10cm手前へ短縮する。候補の総移動距離と到達半径で届く近傍の停止点だけを対象にし、
現在位置と2つのサブゴールを検査する。現在位置の越境、横移動点が境界の10cm手前に収まらない場合、
短縮後の前進区間が0.25m以下の場合は、その側を使わない。AI助言と上限まで切り詰めた回避にも同じ制約を適用する。
候補がすべて不可なら `no_space` で目標を保持し、有効目標を無効にして10秒後に再評価する。
回避完了後も停止点へ復帰し、停止・解除条件を適用する。managerは停止属性のある現在点の自動更新・shift・skipを拒否する。

この境界は経路から求めた車体中心の計画上の制約で、実測停止線や車体全体の旋回領域ではない。
方位合わせ・停止境界・入力途絶は単体試験と実コールバックの結合試験で確認する。
実follower・navigator・managerと同梱の運動学シミュレータを隔離DDSで接続し、
方位収束、車輪停止確認、先行解除入力の破棄、停止境界手前への回避短縮・停止属性のある経路更新の拒否も確認する。
実機での制動距離、旋回時の周囲との離隔、カメラに信号が入ることは未検証である。

## 動作確認手順
1. `route_manager` を起動し、`/active_route` と `/report_stuck` が利用可能な状態にする。
2. 車輪オドメトリが `/ypspur_ros/odom` に配信されていることを確認する。別名の場合は `odom_topic` を指定する。本ノードを起動後、`ros2 topic echo /follower_state` で状態遷移を監視する。
3. `/manual_start` に `std_msgs/Bool data:true` を Publish し、`WAITING_STOP` から再開できることを確認する。
4. `/report_stuck` を `ros2 service call` 等で模擬し、`decision_code` に応じたログと状態変化を確認する。

### 隔離シミュレータでの自動確認

停止方位合わせの自動シミュレーション試験は、ワークスペースルートから実行する。
ROS依存、pytest環境、Linuxの `unshare`・`ip` とユーザー名前空間が必要である。
子プロセスのnetwork・IPC名前空間、DDS domain、トピック名を隔離し、実機driverは起動しない。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python -m pytest -q src/route_follower/tests/test_stop_heading_simulator.py \
  src/route_follower/tests/test_stop_boundary_simulator.py
```

観測CSV・判定JSON・ログはpytestの一時ディレクトリへ保存する。
`STOP_HEADING_SIM_OUTPUT` で保存先を指定できる。障害物試験は記録経路と模擬ヒントを使い、
実際のLiDAR認識や衝突形状は再現しない。

## 停止と回避開始の判定

車輪オドメトリの平面並進速度が0.05 m/s未満、角速度が0.10 rad/s未満の状態が
2秒続くと低速・停止と判定する。計測時刻の古さ・受信間隔とも0.5秒以内を要求する。
未受信、受信断、将来時刻、非有限速度の場合は計測を数え直し、位置履歴には代替しない。
復旧後は2秒の観測窓を満たしてから、滞留の継続時間を数え直す。

GPT分類は既定で無効とし、未到達の通常区間では停止確認から初回20秒待ってLiDARによる回避判断へ進む。
回避失敗後は再停止確認から10秒、候補不足の場合はその判断から10秒ごとに再評価する。
前方が開けば待機期限前でも追従を再開し、次の閉塞では初回の待機を数え直す。
ヒント不足は `no_hint` として待機し、計測復旧を監視する。計測欠測だけでは経過済みの待機を数え直さない。
自己位置は目標の到達・復帰位置の判断に使い、位置の揺れを車輪の動きとして扱わない。
GPT分類も同じ車輪停止判定を使う。有効時は停止確認で要求し、通常区間の固定物は回答後すぐ、人・ロボット・不明・通信失敗は合計20秒で回避を検討する。近傍の人・ロボットが通過未確認なら固定物と分類されても待機する。信号待機列では、停止線の手前15mからLiDARで前方開通を監視する。閉塞または計測不足時は停止し、前が空けば元の経路を追従する。停止線での手動再開と道路端の信号条件はそれぞれ適用する。
回答期限は10秒。実機での回避走行は未検証である。
採用中の分類・確信度・理由・判断段階・待機残秒・停止経過秒・待機列区間を同じfollower_stateで通知する。
表示値は走行判断を変更しない。前方開通・経路更新後に古い分類を現在の対象として通知せず、
回避中の認識はその計画の完了まで保持する。詳細な表示契約は[tc_route_msgs](../tc_route_msgs/README.md)を参照する。

## デバッグのヒント
- `/active_route` の `header.frame_id` は検査しない。`/active_target` の `frame_id` は購読内容に依らず `target_frame` で配信する。
- `/obstacle_avoidance_hint` が 5 秒窓で 5 サンプル未満の場合は統計が成立せず、`front_blocked` は False のままになる。滞留時は理由 `no_hint` で不明の待機となる。
- `/report_stuck` が利用できない状態で滞留するとリトライ待ちとなり、ログに "not ready" が出力される。サービス起動順を確認する。新経路の待機は通常の不明待機期限を越えない。期限後は不明として局所回避を再評価する。
- 同じ目標の周期再送では `header.stamp` を据え置く。新しい指示との区別に使える。


## 停止・回避の制約

WAITING_STOPは位置・方位と車輪速度の閾値による停止確認、FINISHEDは経路進捗の判定です。
停止確認は実測速度の厳密なゼロや実機での停止精度を保証するものではありません。
非走行状態では `target_valid=false` を配信し、navigator は保持目標と制御積分を破棄してゼロ指令を出力します。
通信途絶も navigator の期限監視で目標を失効させ、通信の復帰だけでは再始動しません。
利用者は状態通知の復帰を確認してから、新しい `manual_start=true` で再開します。
ERROR・FINISHED は開始入力だけでRUNNINGへ戻らないため、手動モードで停止を確認し、
開始点を設定して `require_manual_start=true` の新しい経路を適用してから開始します。
manual_start=falseは走行停止ではありません。車輪停止と制動距離は実機での確認が必要です。

`tests/test_target_state_publish.py` は状態・世代・目標の対応、非走行状態での目標失効、
heartbeatと指令時刻の分離、開始入力の受信確認と同じ目標の再発行を模擬入力で確認します。

ヒントの左右オフセットは、障害物を車幅帯から外すのに必要な横移動量である。横移動量はこれと
最低幅0.35 mの大きい方とし、`min(Waypoint許容幅, 全体上限, 新鮮な層観測の幅)` に収まる側を優先する。
必要量・許容上限との中間・許容上限を候補とし、必要量が収まらない側も上限0.35m以上なら候補にする。
初回は必要量が収まる小さな横移動を優先し、同じWPの再試行では直近の選択回数が少ない候補を優先する。
AI助言も同じ範囲内でのみ採用する。必要量・Waypoint幅・使用する層観測幅が0以下またはNaN／無限大の場合、その側は候補にしない。
回避の候補が無ければ、回避目標を生成せず理由 `no_space` を設定し、再計画を要求せずに現在の目標のまま待機を続ける。
経路の再計画に依存せず、前方が空けばそのまま追従を再開する。
通常回避の各局所目標へ向けて並進・旋回した後、前方閉塞と車輪停止（既定2秒）を確認したら古い回避目標を取り消し、
その停止確認から10秒で、GPTの再分類なしに再試行する。局所目標への到達判定は再停止より優先する。
局所目標の設定後に一度も動いていない場合は、グレース期間後の滞留判定（既定15秒）で失敗を判断する。
車輪が動いていても、新鮮な自己位置で目標に15秒間で0.15m以上近づかなければ`avoidance_no_progress`で停止する。
明示的な経路封鎖では5秒の継続と車輪停止を確認し、再計画を優先する。
認識済みの列内の人・ロボットは追い越さず、新鮮な計測・幅・停止点境界の検査を必須とする。
最終回復は既定で無効とし、通常回避を同じWPでも回数上限なく繰り返す。
失敗回数や幅不足の継続時間を理由に試行を打ち切らない。再試行中に幅が足りなければ停止し、最新の計測で再評価する。
幅の制限は回避開始時のロボット正面に対する生成目標の横成分に適用する。
車体の旋回領域や実際の通行可能性は、この幅判定だけでは確認できない。

`tests/test_avoidance_bounds.py` で左右の0・負・非有限値、最低幅境界、各上限、
片側選択、両側不可時の待機、幾何設定の不正値を模擬入力で確認する。実機走行での幅・停止確認は別途必要。
`tests/test_avoidance_deadlocks.py`では、回転・微速中の進捗停止、進捗継続、候補の変更、
停止境界棄却後の別候補、幅の再検査と100回の継続試行を確認する。

## 選択したウェイポイントからの開始

`Route.require_manual_start=true` を受信すると、完走・エラー状態を含めてIDLEへ戻り、
`start_index` を最初の目標に設定する。以前のmanual_start・sig_recog入力と回避状態は破棄する。
`start_immediately=true` でも、新しいmanual_startを受けるまで目標を配信しない。
開始後は選択点そのものへ向かい、停止線・信号等の属性を通常どおり処理する。

## 関連文書

状態遷移、AI助言の要求識別・取消しと境界条件は
[route_follower 詳細設計書](docs/route_follower_詳細設計書.md) を参照する。

## 最終回復

`recovery_enabled=false` が既定で、通常の起動では最終回復の要求・経路実行を行わない。
通常回避は回数上限なく再試行する。以下は `recovery_enabled=true` を明示した構成での動作である。
信号待機列は最終回復の対象外とする。
通常回避が3回失敗、または候補なし60秒の場合は最終回復を要求する。再試行期限は60秒間隔、自由点最大3個と既存復帰点1個。
通常回避失敗後の10秒待ちとGPT再試行待ちの間に先読みし、回答は実行可能時刻まで保持する。
前方開通・経路変更・位置や方位の変化では棄却し、実行時に新鮮な計測と停止を確認する。
WP幅は優先条件として渡し、必要なら幅外も候補にする。路面支持・未観測・全区間scanによる事前棄却は行わない。
新鮮な自己位置・前方ヒント・車輪停止を要求し、navigatorの障害物停止と入力監視を維持する。
途中で障害物停止したら自由点を取消し、要求時に固定した同じ進行区間の近い既存WPへ復帰する。
候補は現在index以降の前方5区間・累積15m以内、最初のSTOPまでとし、逆向き・再訪区間へ飛ばさない。
復帰も止まった場合は60秒ごとの再試行期限と先読みの処理へ戻る。復帰中も0.2m/s以下とし、状態を走行状況へ表示する。
[全体方針](../../docs/AI助言による障害物回避.md)と[詳細設計書](docs/route_follower_詳細設計書.md)を参照する。

回避試行後に同じウェイポイントで `no_space` になると、`OBSERVING_SIDE` で現在方位から登録空き幅の広い側へ45度その場旋回する。左右同幅なら右を選ぶ。
旋回後の観測で前方が開けば追従に戻る。閉塞が続く場合は停止確認から再試行時間（既定10秒）を待ち、回避候補がなければ次の45度旋回に入る。
