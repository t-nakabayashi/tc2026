# route_manager パッケージ README

## 概要
`route_manager` は `route_planner` が提供する `/get_route`・`/update_route` サービスを利用し、
経路データの取得・配信・状態管理を統括する経路管理ノードです。ROS 2 ノード層
(`route_manager_node.py`) とコアロジック (`manager_core.py` / `manager_fsm.py`) を分割し、
非同期 FSM で経路要求と再計画を制御します。

## 主な機能
- 起動直後に `/get_route` を呼び出し、初期ルートと PNG 画像を取得。
- `/active_route` を **TRANSIENT_LOCAL** QoS で配信し、再起動後も最新ルートを取得可能にする。
- `/route_state`・`/manager_status` で FSM 状態・再計画判断・ルートバージョンを通知。
- `/mission_info` に start / goal / checkpoint の要求条件を Publish。
- `/report_stuck` で滞留報告を受け取り、`/update_route`・shift・skip を段階的に判断。
- 再計画結果を `ReportStuck.Response` の `decision_code`・`offset_hint`・`note` へ反映。

## 起動方法
### launch を用いた起動
```bash
ros2 launch route_manager route_manager.launch.py \
  start_label:=START \
  goal_label:=GOAL \
  checkpoint_labels:="['P1','P2']"
```

- `start_label` / `goal_label` はルートをスライスするラベル（未指定時は先頭〜末尾）。
- `checkpoint_labels` は YAML 既定値に追加で通過させたいラベルを配列で指定。
- 起動直後は `/get_route` 接続を待ち、接続後に FSM から初期要求が送出される。

## 外部インタフェース
### Publisher
| 名称 | 型 | 説明 | QoS |
|------|----|------|-----|
| `/avoidance_status` | `tc_route_msgs/AvoidanceStatus` | SHIFT採用時のロボット正面を基準とする左右と横移動成分。選択後selected、対応versionの追従開始でactive、対象WP通過でcompleted、経路置換でcancelled。5 Hzの監視用配信。 | RELIABLE / VOLATILE / depth=10 |
| `/active_route` | `tc_route_msgs/Route` | 現在有効なルート。`Route.version` は `(major % 100) * 100 + (minor % 100)` で管理。 | RELIABLE / TRANSIENT_LOCAL / depth=1 |
| `/route_state` | `tc_route_msgs/RouteState` | 現在 index・ラベル・ステータスを通知。 | RELIABLE / VOLATILE / depth=10 |
| `/mission_info` | `tc_route_msgs/MissionInfo` | 現在の start / goal / checkpoint を配信。 | RELIABLE / TRANSIENT_LOCAL / depth=1 |
| `/task_a_recovery` | `tc_route_msgs/TaskARecovery` | A退出後の再開点・世代・未達状態・停止確認状態を変更時配信。 | RELIABLE / TRANSIENT_LOCAL / depth=1 |
| `/manager_status` | `tc_route_msgs/ManagerStatus` | FSM 状態と再計画判断結果を通知。 | RELIABLE / VOLATILE / depth=10 |

### Service Client
| 名称 | 型 | 説明 |
|------|----|------|
| `/get_route` | `tc_route_msgs/srv/GetRoute` | 初期ルート取得。plannerのmajor版を受け取り、managerのmajor/minor表現へ変換。 |
| `/update_route` | `tc_route_msgs/srv/UpdateRoute` | 滞留時の再計画。成功時に部分ルートを差し替え、`Route.version` を進める。 |

### Service Server
| 名称 | 型 | 説明 |
|------|----|------|
| `/report_stuck` | `tc_route_msgs/srv/ReportStuck` | `route_follower` からの滞留通報を受け付け、再計画方針と `offset_hint` を返す。 |
| `/select_route_start` | `tc_route_msgs/srv/SelectRouteStart` | 入力鮮度・速度値・座標・距離・世代を確認して既存ルートの開始点を変更し、明示開始待ちにする。走行中も受け付ける。 |
| `/resume_task_a_exit` | `tc_route_msgs/srv/SelectRouteStart` | 手動退出後、Aを未達として固定後半の開始点を設定し、追従側の開始待ちと停止を確認する。 |

### Subscription

| 名称 | 型 | 用途 | QoS |
| --- | --- | --- | --- |
| `/follower_state` | `tc_route_msgs/FollowerState` | 世代を照合して進捗・完了・SHIFTの採用状態を反映。開始点設定時の経路反映も確認する。 | RELIABLE / VOLATILE / depth=10 |
| `/drive_mode_status` | `tc_route_msgs/DriveModeStatus` | 開始点設定時の走行モード・最終出力・自律復帰待ちを確認する。 | RELIABLE / VOLATILE / depth=10 |
| `odom` | `nav_msgs/Odometry` | 開始点設定時の実速度を確認する。共通bringupでは `/ypspur_ros/odom` へremapする。 | RELIABLE / VOLATILE / depth=10 |
| `/localization/pose_enu` | `geometry_msgs/PoseWithCovarianceStamped` | 開始点設定時の座標系と現在地からの距離を確認する。 | RELIABLE / VOLATILE / depth=10 |

滞留の詳細は `/report_stuck` 要求から取得します。単独起動で開始点選択を使う場合も、
`odom` を実際の車輪オドメトリへremapしてください。

## パラメータ
| 名称 | 型 | 既定値 | 概要 |
|------|----|--------|------|
| `start_label` | string | `""` | 初期ルート要求時の開始ラベル。空文字で先頭から開始。 |
| `goal_label` | string | `""` | 初期ルート要求時の終了ラベル。空文字で末尾まで。 |
| `checkpoint_labels` | string[] | `[]` | 追加で通過させたいチェックポイント一覧。 |
| `planner_timeout_sec` | double | `5.0` | `/update_route` 呼び出し時のサービス待機タイムアウト。 |
| `planner_retry_count` | int | `2` | 読み込むだけで、再試行処理を持たない。 |
| `planner_connect_timeout_sec` | double | `10.0` | `/get_route` 接続待ちの打ち切り時間。 |
| `state_publish_rate_hz` | double | `1.0` | タイマー周期の計算に使うが、そのコールバックは何もしない。状態の再送は 1 Hz 固定。 |
| `image_encoding_check` | bool | `false` | 読み込むだけで、画像の符号化を検査しない。 |
| `report_stuck_timeout_sec` | double | `5.0` | 読み込むだけで、滞留報告の処理に時間制限を適用しない。 |
| `offset_step_max_m` | double | `1.0` | Shift 回避で適用する横方向オフセットの上限値[m]。 |
| `task_a_enabled` | bool | `false` | 課題Aを含む走行で退出後の再開操作を有効にする。 |
| `task_a_entry_label` | string | `""` | A進入前の固定区間の停止点。つくば経路では `E04`。 |
| `task_a_exit_label` | string | `""` | A退出後の固定区間の一意な先頭点。つくば経路では `WP0739`。空文字では再開操作を無効にする。 |

再計画の時間制限は状態機械側の 5.0 秒で固定されており、ROS パラメータを持たない。

## 状態管理・処理フロー
### FSM 状態遷移
`manager_fsm.py` に実装された FSM は以下の状態を持ちます。FSM の状態名はログにのみ現れます。

| FSM 状態 | 説明 |
|----------|------|
| `IDLE` | 起動直後・ルート未取得 |
| `REQUESTING` | `/get_route` 応答待ち |
| `ACTIVE` | ルート配信中 |
| `WAITING_REROUTE` | 滞留中で再計画実行中 |
| `UPDATING` | 明示的な `/update_route` 応答待ち |
| `COMPLETED` | ルート完走（follower から完了通報） |
| `ERROR` | 初期経路取得・明示的な部分更新の失敗・タイムアウト・例外 |

### 配信する状態

`/manager_status.state` と `/route_state.status` は FSM の状態名ではなく、Core が設定する
公開状態文字列から作ります。実際に渡されるのは次の 4 種です。

| 公開状態 | 設定する契機 | `/route_state.status` |
|----------|--------------|------------------------|
| `idle` | 初期値、開始点選択 | `STATUS_IDLE` |
| `running` | 経路の受理、shift / skip / 再配信の成立 | `STATUS_RUNNING` |
| `holding` | 再計画の全段階が失敗 | `STATUS_HOLDING` |
| `completed` | follower の完了通知 | `STATUS_COMPLETED` |

`/manager_status` には上表の `state` と `decision`（none / replan_first / update / shift /
skip / road_blocked_fixed / failed / start_selected / task_a_failed_exit）を出力します。

再計画が全段階失敗した場合、公開状態は`holding`、FSMは`ACTIVE`となり、
次の`/report_stuck`を受け付けます。再計画の無応答・例外も現在の経路を保持して失敗を返します。詳細は
[詳細設計](docs/route_manager_詳細設計書.md)の 6.4 節を参照してください。

開始点選択後はFSMが `ACTIVE`、公開状態は `idle` で待機し、同じ世代のfollowerの `RUNNING` または `ALIGNING_STOP` を受けて `running` にする。

`route_manager` は起動直後に初期ルートを要求します。通常ルートの開始タイミングは
`route_follower` の `start_immediately` が決めます。開始点を選択したルートは
`require_manual_start=true` とし、このパラメータにかかわらず新しい `/manual_start=true` を待ちます。

### `/report_stuck` に対する再計画フロー
1. Core が滞留報告を受理し、ルートバージョン・現在 index・滞留理由を検証する。
   現在点が `line_stop` または `signal_stop` なら `stop_waypoint_blocked` で失敗を返し、
   経路を変更・再配信せず `holding` にする。停止点の解除前に自動更新・shift・skipを行わない。
2. 通常の可変区間では `/update_route` を試す。固定区間ではplanner更新を省略する。
3. `/update_route` が失敗した場合は、現在 waypoint 自体を `offset_step_max_m` を上限として横へずらした経路を生成する（shift）。滞留理由が `front_blocked`・`avoidance_failed`・列挙外の場合のみ試す。
4. それでも走行不能な場合は現在 index を次へ進めた経路を再配信する（skip）。waypoint の配列は変えず、1 つの経路につき 1 回まで、`not_skip` または停止属性のある点では行わない。
5. すべて失敗した場合は `decision_code=FAILED` とし、`note` に原因を格納する。
6. `offset_hint` には shift の横ずれ量（m、左は負）を設定する。follower はこの値を記録するだけで、追従判断には使わない。

停止属性のない現在点の `ROAD_BLOCKED` は別分岐で、固定区間は現行経路を再配信し、可変区間はplanner再計画だけを試します。
この場合はshift／skipを行いません。[詳細設計](docs/route_manager_詳細設計書.md)を参照してください。

停止点の再計画が失敗してもfollowerは経路を保持し、不明として通常20秒・待機列60秒で
局所回避を再評価する。未解除停止点を越える候補は拒否し、到達後の手動・信号解除条件を保つ。
停止点の自動変更拒否はCore試験と隔離DDS試験、失敗後の再試行は模擬時計のCore試験で確認する。
繰り返し回避を含む実機走行は未検証である。

## 動作確認手順
1. `route_planner` を起動し、`/get_route` `/update_route` サービスが利用可能であることを確認する。
2. 上記コマンドで `route_manager` を起動し、初期ルート取得後に `/active_route` が Publish されることを確認する。
3. 隔離した模擬環境で、実際のroute_version・index・labelに合わせて `/report_stuck` を呼び出す。
   ```bash
   ros2 service call /report_stuck tc_route_msgs/srv/ReportStuck \
     "{route_version: 100, current_index: 5, current_wp_label: 'W5',
        current_pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 0.0}}},
        reason_code: 1, reason_detail: 'front_blocked', avoid_trial_count: 2, last_hint_blocked: true,
        last_applied_offset_m: 0.5}"
   ```
   応答の `decision_code` や `offset_hint` を `/manager_status` と合わせて確認する。
4. `/route_state` や `/manager_status` を `ros2 topic echo` で監視し、FSM 状態遷移が意図どおりであることを確認する。

## デバッグのヒント
- `/manager_status` の `decision` が `skip` の場合、Core が現在 index を次へ進めた経路を `minor` 版を上げて再配信している。waypoint は削除されない。
- `/update_route` が連続で失敗する場合は、`route_planner` 側の閉塞ノード指定や YAML 設定を確認する。現在 index が 0 のときは前の点が無いため要求自体を出さない。
- `/get_route` が未起動のまま `planner_connect_timeout_sec` を超えると、error ログを出して初期要求を行わない。FSM は `IDLE` のままで `ERROR` にはならない。
- 本ノードは `MultiThreadedExecutor` を前提とする。単一スレッドで動かすと滞留報告の処理中にプランナ応答を受け取れずデッドロックする。

## 操作者による開始点の選択

`select_route_start` (`tc_route_msgs/srv/SelectRouteStart`) は表示したルートの
`expected_route_version` と0始まりの `waypoint_index` を受け取る。
受信鮮度・速度値の妥当性・座標系・100 m以内の距離を検証し、全ウェイポイントと
属性を保持したまま `start_index` を変更する。再計画と直列化し、処理中は拒否する。
新しい世代のルートに `require_manual_start=true` を付け、managerはidle、
FSMはACTIVEで待機する。完走後も選択できる。古い世代の進捗・滞留報告は受理しない。

`drive_mode_status`、`odom`、`localization/pose_enu`、`follower_state` を購読する。
`resume_guard.ResumePolicy` が受理条件を保持し、`ResumeGuard` が受信状態を管理する。
運用時は以下の固定値を使用し、ROSパラメータとしての変更は提供しない。

| 条件 | 値・境界 |
| --- | --- |
| 各入力の検査時の受信経過 | 1秒以内。新鮮な入力が揃えば再開できる。 |
| 各入力の計測時刻 | 過去1秒以内、未来0.2秒以内。 |
| 出力・実測の並進・角速度 | 有限値。走行中・旋回中も開始点を設定できる。 |
| 現在地から選択点までの距離 | 有効な同一座標系のENU位置で100 m以内。 |

走行モードが自律または手動で、自律復帰待ちでないこと、followerに同じルート世代が
反映されていることも要求する。新しい開始点のルートを受けるとfollowerがIDLEへ移り、
navigatorは有効目標を破棄して自律指令をゼロにする。サービスは速度指令を直接送らず、
手動操縦の速度指令には介入しない。走行開始と接続経路の探索は行わない。

操作者は最新ルート上の開始点を選ぶ。車輪が動いている場合も設定できる。成功後は返却された世代が
followerへ反映されてIDLEになることを確認し、周囲・選択点までの経路を確認してから開始する。
拒否理由に従って入力状態を復旧し、ルートが更新された場合は候補を再取得する。
通信のタイムアウト時は設定が反映済みの可能性があるため、配信ルートと世代を確認してから再操作する。
距離と入力鮮度の閾値はサービスの受理条件であり、経路の通行可能性や実機停止精度の保証ではない。

## 課題Aの手動退出後の再開

Aの自律走行を継続できない場合、操作者が非常停止し、ゲート出口などで車体を停止する。
退出後の再開点までの接続経路と周囲を確認して車体を停止し、GUIのA退出後の再開準備を選ぶ。
この操作はAを未達として扱い、自律帰還や自動発進は行わない。

サービス要求は `/task_a_recovery` の `route_version` と `exit_index` を使用する。
再開点は固定後半の一意なラベルからサーバが決め、A進入前の固定停止点から可変区間を経た接続を検査する。
初回の準備では実測停止と有効な自己位置を確認して `require_manual_start=true` の新しいルートを配信する。
物理非常停止中は古い自律速度指令が残り得るため、指令停止は配信後に確認する。
追従側が新しい世代の退出点で `IDLE`・有効目標なしとなり、最終速度指令も停止した場合に成功を返す。
閾値は[詳細設計7.7節](docs/route_manager_詳細設計書.md#77-a退出後の再開条件)に定める。

`/task_a_recovery` は `enabled`、`available`、`route_version`、`entry_label`、`exit_index`、
`exit_label`、`outcome`、`entered`、`past_exit`、`recovery_state`、`reason` を含む。
`outcome` は専用退出操作未実施の `not_attempted`、A未達を確定した `failed` のいずれかで、A成功を認定するものではない。
`recovery_state` は操作前 `none`、反映確認中 `waiting_for_stop`、確認済み `ready`、確認未完了 `unconfirmed` とする。
`available` は設定・経路進捗に基づく操作候補であり、現在地・停止・入力鮮度の受理を保証しない。

確認未完了でも開始点の変更は適用済みのため、そのまま走行開始しない。入力状態を復旧したうえで同じ操作を再実行すると、
最新世代の停止確認だけを行い、経路を重ねて変更しない。確認済みになったら非常停止を解除し、周囲を確認して通常の開始操作を行う。
物理非常停止の押下・解除状態は本サービスでは取得できない。
通常経路へ退出した後、またはA未達を確定した後は、この走行内でA以前の開始点や再計画へ戻らない。
未達状態は新しい初期ルートの取得成功でリセットする。プロセス再起動後は新しい走行として扱う。
