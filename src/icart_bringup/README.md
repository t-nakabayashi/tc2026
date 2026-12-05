# i-Cart mini 共通起動

実機とデジタルツインで同じ経路・原点・融合・走行UIを使用する。
起動直後はmanual_start待ちとし、走行開始は既存UIから行う。

## 同梱されたつくば2026地図で確認する

```bash
ros2 run icart_bringup run_digital_twin --output log/digital_twin/session01 --start-ui
```

固定地図を検証・展開し、simulation専用の共通起動へ渡す。地図の再取得・再生成は不要。
保存先は新規のみ。並行試験には `--domain-id 87` など別DDS domainを指定する。
[同梱地図・閲覧・準備手順](../obstacle_route_sim/maps/tsukuba2026/README.md)を参照する。

## 別の地図を使う

```bash
ros2 run icart_bringup prepare_session --trial <IMU追加済み地形ディレクトリ> --output <新規設定ディレクトリ>
ros2 run icart_bringup run_session --session <設定ディレクトリ>/session.yaml --environment simulation --start-ui
```

このCLI一括起動ではUIから同じprofileを再起動せず、manual_startだけを操作する。
UI起動管理から操作する別手順は設計書に記載する。

実機では全停止後、実機の取付・接続設定を持つsessionを`--environment real`で起動する。
`simulation_hardware.yaml`を含むsessionは模擬専用で、実機起動を拒否する。
実機sessionの準備は下記「実機の準備と保存経路の走行」を参照する。
run_sessionがDDS domainも設定する。実機のドライバはsession.yamlのhardware_launchで
既存の起動ファイルを指定するか、別に起動する。実機固有のIPやポートを自動推測しない。
[構成・確認手順](docs/共通起動設計.md)を参照する。

ウェイポイント保存はroute_plannerのCSV仕様に合わせる。
prepare_sessionは`routes/fixed/waypoints.csv`をLLH正本（高度空欄）として保存し、
`routes/route_config.yaml`を生成する。ENUはroute_plannerが投影設定から生成する。
セッション生成の出力先は新規ディレクトリとする。
実走の点群地図とGNSS品質からの生成は[実走地図の模擬環境](../obstacle_route_sim/README.md#実走地図を使う模擬環境)を参照する。
この構成では観測範囲と平面床の仮定範囲を区別し、歩行者密度を0にする。
実測品質の適用時は開始FIXを無効にする。

模擬環境でも`session.yaml`の`localization_mode: icp`と`icp_map_manifest`を指定すると、
実機と同じICPノード・照合条件で走行する。`simulation_mount`を持つtrialからの準備時は
模擬車体用の取付設定を生成し、実機と共通の幾何変換でICPへ渡す。
必要に応じて`icp_backend_python_path`へsmall_gicpのPythonディレクトリを指定する。
地図は経路と同じ投影のmanifestを指定する。初期FIX・方位または`/initialpose`から
初期照合した姿勢をICP出力に使う。RTK優先が無効な場合は初期照合の成立を待って配信を始める。
全周の検証用正本は`route_planner/routes/tsukuba2026_digital_twin/`に配置した。
本番経路としての現地確認は未実施である。

## 大きな点群の通信設定

Fast DDSを使う点群・FAST-LIO・ICP構成では、起動する端末で共通の通信設定を選択する。
実機と模擬環境の両方に使用できる。環境変数は起動済みノードには反映されない。

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix icart_bringup)/share/icart_bringup/params/fastdds_pointcloud.xml"
```

同梱XMLは共有メモリ領域をparticipantごとに32 MiBとし、UDPv4も有効にする。
Fast DDS 2.14の既定領域512 KiBは、大きな点群を収容するには不足する場合がある。
領域が送信データと同程度以下の場合の欠落条件は
[Fast DDSの仕様](https://fast-dds.docs.eprosima.com/en/2.x/fastdds/transport/shared_memory/shared_memory.html)を参照する。
通信範囲・DDS domain・既存の認証設定を置き換えるための設定ではない。
別のXMLで通信先や認証を管理している環境では、このXMLで上書きせず、管理中の設定へ必要な共有メモリ容量を反映する。
稲城の模擬環境で検証済みであり、実機の点群量・同時起動数での確認は別途必要となる。
点群やLIOが途絶した場合は走行系の復旧手順に従い、入力の連続性とICP初期化の成立を確認してから明示的に再開する。

## 手動で本番経路を採取する

```bash
# simulationは86、realは0。既存ノードを停止してから選択する。
export ROS_DOMAIN_ID=86
ros2 launch icart_bringup survey.launch.py environment:=simulation session:=<session.yaml> output:=<新規採取先> joy_input:=joy_node
```

共通UI・位置推定を起動し、初期走行モードをmanualとする。L1を保持してJoy操縦する。
Joy 0採取開始・1停止点・2信号停止点・3採取終了。実機はenvironment:=realとdomainを切り替える。
既にJoy配信中ならjoy_input:=externalとする。採取中に自律走行を開始しない。
編集画面の生成・段差判定の制約はroute_survey/README.mdを参照する。

実機の `real_survey.launch.py` は `localization_mode=gnss` が既定。
GNSS/LIO融合で手動記録し、既存のICP地図を必要としない。
ログ記録はGNSS/LIO融合専用で、ICP指定はエラーとする。ICP地図照合は自律走行の `icp_route.launch.py` で使う。
`output_root=auto` の保存先は場所に応じた `maps/inagi/日時/` または `maps/tsukuba/日時/`。
起動ごとに新規ディレクトリを作成し、設定は `session/`、任意の経路採取は `survey/` に保存する。
設定・経路の検査に失敗した場合は保存や起動へ進まない。保存中にエラーが起きた場合は原因を解消して再実行する。
GUIの「ログ記録」でbag保存を開始・終了する。起動だけではbag記録は始まらない。
既存sessionを渡す `survey.launch.py` はそのsessionの方式を使い、未指定はGNSS融合。
route_surveyの比較表示では、GNSS単独軌跡と自己位置推定軌跡を切替できる。
ICPは良好なFIX＋方位または手動初期位置で開始し、追跡中は地図照合とLIO予測を使う。
初期化前は記録開始できない。照合不良中の予測点には要確認の品質を保存する。
LIO途絶中は新規点を採取せず、終了・保存を受け付ける。LIOの連続性が失われた後は、新鮮なFIXと有効な方位から現在位置でICP照合し直す。
自動初期化を無効にした場合は手動初期位置を使う。
GNSSの標準公開先は実機・模擬とも `/rtk_gps/{fix,heading,rtk_status,ntrip_status,time_sync}`。
GUI・融合・座標変換・経路採取はこの公開名を使用する。

## GNSS単独診断

```bash
ros2 launch icart_bringup gnss.launch.py site:=つくば station:=地域の既定局
```

GNSSのみを起動する。地域と補正局は実機共通起動と同じ
`params/rtk_stations.yaml`から選ぶ。`station`は地域内の局ID、地域の既定局、NTRIPなし、custom。
customでは接続先・マウントポイント・認証を含むYAMLを`ntrip_config`に指定する。
`config`は任意の受信機設定YAML、未指定なら`params/hardware.yaml`のシリアル設定を使う。
局・場所・測定UTCの設定は両起動経路で共通に適用する。
切替は停止・再起動で行い、同じ受信機を二重起動しない。

## ランダム歩行者

```bash
ros2 run icart_bringup run_digital_twin --output log/digital_twin/people01 --start-ui --pedestrian-density 0.1 --pedestrian-seed 42
```

`session.yaml` の `pedestrian_density` は目標密度（人/100m²、既定0.1）、
`pedestrian_seed` は乱数seed（既定42）。既存セッションにも指定できる。
実行中は同じDDS domainの端末から変更できる。

```bash
ROS_DOMAIN_ID=86 ros2 param set /pedestrian_simulator density 0.5
```

- ロボットのSDFから全LiDARの最大到達距離と取付位置を読み取り、その外側3mで生成する。
  開始時も範囲内には生成しないため、人が歩いて入ってくるまで待ち時間がある。
- 密度は周辺円面積から算出する目標人数で、上限200人。地図境界・障害物・流入時間により
  実際にセンサ内で観測する密度は変動する。0は新規追加を停止し、既存の人は範囲外でのみ削除する。
- 計算対象はロボット周辺と最大6mの生成・削除用余白のみ。範囲内で人を再配置しない。
- 歩行速度は0.6～1.4m/s。ランダムに方向を変え、地形面に追従し、建物・樹幹・歩行者・
  ロボットへの侵入を避ける。地図外と急斜面には進まない。
- 胴体・頭・両脚の簡易形状をGazeboのvisual/collisionとして配置するため、URGとMID-360の
  レイ計測・遮蔽に反映される。歩行アニメーションや群衆の社会行動モデルは含まない。
- シミュレーション時刻を使用し、一時停止中は進まない。真値欠落時は更新を停止する。
  seedによる再現には同じロボット軌跡・時間刻みが必要。歩道の意味分類は使用しない。

実測品質を指定しない構成では、開始地点は安定したGNSS区域として、最初の有効な真値位置を中心とする半径10mを
FIX条件にする。`session.yaml` の `gnss_start_fix_radius_m` で半径[m]を変更できる。
0で無効。区域外は建物によるFLOAT・誤差モデルを使用し、区域はロボットに追従しない。
明示的な受信途絶の試験設定はFIX区域内でも有効。

## 実機の準備と保存経路の走行

自己位置推定は共通launchの`localization_mode:=gnss|icp`で選択する。
ICPでは固定地図にLIO点群を照合し、GNSS系と同じ`/localization/pose_enu`へ出力する。
`icp_route.launch.py` は `rtk_primary:=false` を既定とする。
GUIの「ICPのみ」はfalse、「ICP＋RTK自動切替」はtrueを明示する。
trueでは良質なRTKで水平位置と方位を更新しながら背景で地図照合を続ける。
アンテナ間隔は起動後の安定したFIX観測から自動で確定し、ノード再起動まで基準を保持する。
GUI・走行launchに間隔の入力項目はない。取得条件と未確定時の動作は[ICPの運用手順](../icp_localization/README.md)を参照する。
推定姿勢が無効になった場合は、新鮮なFIXと有効な方位から自動で初期照合を行う。
GUIの「実機／自律走行」で自己位置「ICPのみ」または「ICP＋RTK自動切替」を選択した構成は`icp_route.launch.py`を使う。
同じ記録ルートに加えて`icp_map_manifest`を指定する。
両方式で `traffic_signal_perception.launch.py` を含め、YOLOv8信号検知とGO/STOP判定を起動する。
信号用画像は `/usb_cam/image_raw` の640×480を使い、実機設定のカメラ有効化が必要である。
推論と判定は `/recog_flag=1` の間だけ有効になる。信号処理の環境解決・設定は
[信号認識README](../traffic_signal_recognizer/README.md)を参照する。
通常版のICPプリセットは `maps/tsukuba2026_active/route/` と
`maps/tsukuba2026_active/map/map_manifest.json` を一組で参照する。
標準の `current` は2026-11-29のRTK・ICP拘束地図と、r008の1,525点の経路である。
ホテル裏・固定障害物3か所・平行コーン列・信号待機列の通過経路を補正している。
E06の復路は石柱間を通り、E10の往路は最初の緑コーンの道路方向1.5m手前で車道側へ戻る。
横断歩道ではE07・E11から登録方位で約1m直進してから往路を南側、復路を北側へ寄せる。
往路WP1142・復路WP2939から先は現行の上がり口への座標列と向きを保持する。停止16点の全属性と全点の停止・信号・スキップ属性を保持する。左右の回避幅は各点・各側でr006とPR 15の最大値を採用し、横断禁止区間の幅0を保持する。信号付近の固定区間の回避幅は左右1mを上限とする。
課題Aは現行の可変グラフとO11・O13の経由設定を使い、通常経路と同じ固定CSVを参照する。
地図・経路の読み込みと属性はオフライン検査済みで、補正経路の実機走行と離隔は未検証である。
既存のsmall_gicpライブラリを使い、ICP本体・起動ファイル・GUIを通常の`install`へ
ビルドして利用する。r008の経路データと幅の出典は[採用経路](../route_planner/routes/tsukuba2026_r008/README.md)に保存する。
稼働用の地図・実機設定・記録ログはGit管理外であり、別PCでは対応するセットを一式で配置する。
同梱分割CSVの正本と間引き条件は[間引きルート](../route_planner/routes/tsukuba2026_5m/README.md)を参照する。
設定・初期位置・品質診断は[ICP自己位置推定](../icp_localization/README.md)を参照する。

### 地図と経路の切替・復元

`maps/tsukuba2026_sets/20261129_rtk_icp_r008/`（`current`）、
`maps/tsukuba2026_sets/20261129_rtk_icp_r007/`（`r007`）、
`maps/tsukuba2026_sets/20261129_rtk_icp_r005/`（`r006`）、
`maps/tsukuba2026_sets/20261129_rtk_icp/`（`r000`）、`maps/tsukuba2026_sets/previous_icp/`（`previous`）に
地図・経路・実機設定の独立コピーを保存し、`maps/tsukuba2026_active` は選択中の一組へのリンクとする。
`r007` は横断歩道の端寄せ前の経路、`r006` は幅調整前の経路、`r000` はRTK・ICP地図とホテル裏補正までの経路、`previous` は旧ICP地図と旧経路を復元する。
旧原本の `maps/tsukuba2026_base/` と
`maps/tsukuba2026_registered_5m/` も保持する。切替は次回起動から有効であり、
起動済みの走行構成や保存済みsessionは書き換えない。

走行と起動中の構成を停止してから、通常の `install/setup.bash` を読み込んだ端末で実行する。
このコマンドは地図・経路の検査と既定値の選択だけを行い、機器や走行を起動しない。

```bash
ros2 run icart_bringup select_tsukuba_map.py status
ros2 run icart_bringup select_tsukuba_map.py previous
ros2 run icart_bringup select_tsukuba_map.py r000
ros2 run icart_bringup select_tsukuba_map.py current
```

上から順に、選択中の構成の検査・表示、旧ICP構成の選択、ホテル裏補正までの構成の選択、r008構成の選択である。
ファイルの欠損・ハッシュ・投影・経路参照に異常があれば切替を中止し、現在のリンクを保持する。
復旧は保存された一式を戻して検査を再実行する。セット内のファイルを直接編集しない。
GUIとCLIのルート・地図の指定は `tsukuba2026_active` を使う。個別に指定したパスには切替が及ばないため、
GUIに別のパスを入力している場合は両欄を上記の既定パスへ戻してから起動する。
主GNSSアンテナの走行時設定は `master_forward_m=-0.044` を継承し、旧地図への復元でも変更しない。

[実機ハードウェア統合](docs/実機ハードウェア統合.md)に接続・操作・設定生成をまとめる。
`prepare_real_session --site inagi|tsukuba --station <局> --output <新規出力先>`で準備する。
同梱設定はMID-360のroll −0.6°・pitch +26.9°・車軸上0.414 m、
主アンテナは車軸後方0.044 m、副アンテナは主アンテナ後方0.248 mとする。
設定の正本は `params/hardware.yaml` で、生成済みsessionは独立コピーである。

GUIの「実機／自律走行」で自己位置「GNSS・LIO融合」を選んだ構成は `recorded_route.launch.py` を使う。
`route_directory` に終了済みの採取フォルダを指定し、経路と投影原点を走行用設定へコピーする。
GNSS・ICPとも `output_root=auto` はルートの場所に対応した `maps/場所/runs/日時/session/` に設定を保存する。
実機共通起動はNTP同期を待たずにセンサ・車輪・位置推定・走行制御を起動し、manual_startを待つ。
NTPの未同期・喪失・品質低下、時刻監視情報の欠落は起動待ち・減速・停止の条件にしない。
PTPは専用LANの接続時にPC時計を配信し、NTP状態と独立して動作する。
時刻状態はGUIの診断表示だけに使用する。走行入力の途絶や障害物による停止は各制御ノードが判定する。
NTP未成立・喪失時のPTP継続と起動構成は自動試験対象で、実機走行は未検証。
詳しい条件は[共通起動設計](docs/共通起動設計.md)を参照する。

### 選択課題Aを含む経路

`icp_route.launch.py` の既定はICP＋RTK自動切替・選択課題Aありである。
通常コースだけを走る場合は `task_a_enabled:=false` を指定する。
ICPのみで走る場合は `rtk_primary:=false task_a_enabled:=false` を指定する。
`task_a_enabled:=true` は、選択した記録ルートの `route_config_task_a.yaml` を使う。
自己位置は `localization_mode:=icp`・`rtk_primary:=true` が必要で、通常経路は既定のfalseを使う。
固定前半、Aの可変通路グラフ、固定後半をひと続きにし、参照するCSV一式を今回のsessionへ保存する。
通常経路の `fixed/waypoints.csv` と採取時の投影・実機設定は保持する。

つくば経路ではE04で一時停止し、再開操作後にWP0738付近のGからAへ進入する。
O11・O13を必須訪問点とし、通常の探索経路はO13→O11で公式CP通過線を横切ってGへ戻り、
WP0739から固定後半を続ける。同じ通路で局所回避が3回失敗すると、その通路を両方向とも除外してウェイポイントを組み直す。
CP未通過ならO11–O13をいずれかの向きに横切る経路、通過済みならGに戻る経路を探索する。
条件を満たす経路がなければ停止を維持する。
E04で位置推定方式やノードを再起動しない。
信号停止点E07・E11の属性も引き継ぐ。入口確認専用モードはなく、現地の走行試験では
A進入への遷移を確認した後、進入禁止区域の手前で操作者が緊急停止する。

登録経路へのA設定の配置は、同梱固定前半・後半と登録済み通常経路の全行が一致する場合だけ行う。
次のコマンドは設定を配置するだけで、ROSノードや機器を起動しない。

```bash
python3 -m icart_bringup.task_a_registration \
  --source src/route_planner/routes/tsukuba2026_5m \
  --destination maps/tsukuba2026_registered_5m/route
```

不一致や既存ファイルの変更を検出した場合は配置を拒否する。通常経路・停止属性を確認してから
配置し直す。Aのグラフファイル欠損・経路外への参照・自己位置の選択不一致は起動前に拒否する。
設定保存と正常経路の接続は自動試験対象で、A内の実走は未検証である。
閉塞時の安全な帰還、RTK欠測中の地図外走行、駐車車両との離隔確保を保証する構成ではない。

## 記録から地図作成・走行へ

GUIの「起動・設定」で実行環境「実機」、作業「ログ記録」、場所と補正局を選び、
GNSS/LIO融合の構成を起動する。「ログ記録」でbagを保存し、保存後はRTK評価、
「地図作成」で地図生成とルート・幅候補の確認へ進む。走行するルートと地図は利用者が確認して選択する。
`real_survey.launch.py` の `master_height_ground_m` は地面から主アンテナ基準点までの実測高さで、
空欄は既存設定を継承する。採取sessionへ地面基準の高さと車軸基準への換算に必要な取付設定を保存し、
地図生成・ICP走行へ引き継ぐ。`record_bag=false` はGUI側の明示操作による記録に使う。
操作・異常時の扱いは[屋外記録・地図作成・走行の運用](../../docs/公園テスト運用.md)を参照する。

## 自律走行の自動記録とAI助言

`record_bag` と `bag_directory` も受け取り、共通起動へそのまま渡す。
実機自律走行はrosbagを自動記録する。保存先は `bag_directory` の指定を優先し、
未指定なら今回の `session/` と並ぶ `bags/` を使う。
`output_root=auto` の自律走行では `maps/場所/runs/日時/bags/` になる。
各bagの隣に `.context.json` を保存し、解析から今回の取付・原点を持つsessionを参照する。
長時間の記録に必要な空き容量を確保し、外部媒体へ保存する場合は保存先を指定する。
開始時に空き容量が1 GiB未満なら記録しない。記録中は0.25秒ごとに確認し、
512 MiB未満になると保存付きで記録を停止する。走行は継続し、理由は起動ログへ出す。
同じ保存先で別の記録が動作している場合、後からの開始はロックで拒否する。
ログ採取用の `survey` は `record_bag=false` が既定で、GUIから明示的に開始・停止する。

```bash
# 記録先を指定して走る
ros2 run icart_bringup run_session --session <session.yaml> --environment real \
  bag_directory:=/media/<媒体>/rosbags

# 記録しない
ros2 run icart_bringup run_session --session <session.yaml> --environment real \
  record_bag:=false
```
`run_session` の末尾へ `key:=value` を並べると共通launchへそのまま渡る。
`session`・`environment`・`start_ui` は `run_session` が決めるため指定できない。

実機・模擬ともGPT分類は既定で無効で、回避幅に使うLiDAR層観測だけを付帯起動する。
通常区間は停止確認から初回20秒、回避失敗・候補不足後は10秒ごとに局所回避を再評価する。
`use_ai_advice:=true`で分類を明示的に有効にした場合だけ、写真の外部送信、Codex認証、ネットワークを使う。
自動記録と助言ノードの終了は走行全体の停止条件にしない。
詳細と記録失敗時の確認方法は[共通起動設計](docs/共通起動設計.md)を参照する。
