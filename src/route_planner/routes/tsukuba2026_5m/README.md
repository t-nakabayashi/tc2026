# つくば2026 間引きルート

つくばの個別起動カード用の間引き原本。固定区間は1,525点（part1: 279点、part2: 1,246点）である。
原本は `../tsukuba2026/` にあり、このディレクトリには独立したCSVを置く。
実機ICPプリセットの標準は、この原本を局所補正した[r005経路](../tsukuba2026_r005/README.md)と対応地図である。

`route_survey/params/default.yaml` の `spacing_m: 5.0` を距離上限として使う。
始終点、停止16点、Eラベル、課題A接続点WP0738、回避幅とスキップ属性が変わる両端を保持する。
元の折れ線からの偏差を最大0.06 mに抑えるため、曲がり角などでは5 m未満になる。
採用した行のラベル・座標・方位・停止属性・回避幅は原本と同一である。
固定区間のラベル列は保存済みの1,525点を使用し、左右幅だけを原本の同じラベルから取得する。
`thinning.json` の `selection: preserved_labels` と非幅列のハッシュがこの条件を表す。
全点が5 m等間隔になるわけではなく、回避幅や位置精度を実機で保証するものでもない。

停止16点の内訳は手動停止14点、信号停止2点である。往路E07・復路E11では
`line_is_stop=0, signal_is_stop=1` とし、停止中に信号認識を有効化してGOで再開する。
直前のE06・E10は手動停止を保持し、信号が赤になるタイミングでオペレータが再開する。
信号の残時間計測・周期推定は行わない。対象灯器・入力鮮度・横断先の安全確認は別の確認対象である。

`route_config.yaml` は固定区間を連結し、`route_config_task_a.yaml` は課題Aの通路網を挟む。
課題Aの各エッジも同じ条件で間引く。ノード・接続関係は原本と同じである。
課題Aは航空写真上の通路中央に配置した11ノード・13エッジで、写真位置精度と実機通行可否は未検証。
既定の課題A区間は62点・約244 m、固定区間を含む全体は1,587点になる。
O11・O13を必須訪問点とし、通常の経路はO13→O11で公式CP通過線を横切る。
再探索時も、CP未通過ならO11–O13通路の横断を必須とする。横断と出口への復帰を両立できなければ停止を維持する。
`projection.yaml` はFIX拘束地図の原点を持ち、実機sessionはこれを引き継ぐ。

## 起動と選択

- 既定カード: `route_planner/params/tsukuba2026.yaml`（課題Aなし）、`tsukuba2026_task_a.yaml`（課題Aあり）。
- 密な原本のカード: `tsukuba2026_dense.yaml`、`tsukuba2026_task_a_dense.yaml`。
  `route_manager/params/` にも同名カードがある。
- 共通実機起動で場所をつくばにすると、このディレクトリを使う。
- ICP走行の起動引数とGUI初期値は `maps/tsukuba2026_active/route/` を指す。
  標準はホテル裏・固定障害物・平行コーン列・信号周辺を補正した1,525点の[r005経路](../tsukuba2026_r005/README.md)である。
  停止16点の位置・向き、停止・信号・スキップ属性を保持し、信号通過区間の回避幅を設定する。
  このディレクトリのCSVは座標補正前の原本として保持する。
  実機設定付きの登録形式を使用し、この分割CSVディレクトリを直接渡す形式ではない。
  地図と経路の選択・旧構成の復元は[共通起動](../../../icart_bringup/README.md#地図と経路の切替復元)を参照する。
  密な登録済みルートは `maps/tsukuba2026_registered/route/` を使う。
  `route_directory` には各保存先への絶対パスを指定する。これらはGit管理外で、別PCでは配置が必要である。
- 既存sessionの経路は自動更新しない。新しいsessionの作成時に反映する。

## 再生成と確認

ワークスペースで次を実行する。出力先は存在しないディレクトリを指定し、生成後に内容を確認する。
既存出力の上書きは拒否する。
このコマンドは点の選び方も計算するため、固定区間のラベル列を保存する幅のみの更新には使用しない。
幅のみを更新する場合は同一ラベルの幅2列を対応付け、非幅列のハッシュを保持し、
原本ハッシュを更新する。幅の切替両端が既存ラベル列に含まれることも検査する。

```bash
PYTHONPATH=src/geo_pose_converter python3 src/route_survey/tools/thin_route.py \
  --source src/route_planner/routes/tsukuba2026 \
  --output /tmp/tsukuba2026_5m_review \
  --spacing-config src/route_survey/params/default.yaml \
  --projection src/route_planner/routes/tsukuba2026_5m/projection.yaml
python3 -m pytest src/route_survey/tests/test_thin_route.py \
  src/route_planner/tests/test_tsukuba2026_route.py
colcon build --packages-select route_planner route_manager route_survey icart_bringup robot_console
```

`thinning.json` に距離上限、許容偏差、CSVごとの点数と原本のSHA-256を記録する。
テストは原本の同一性、元の行と属性の保持、全出力線分の偏差、最大間隔、停止点と
課題A接続点、既定カードからの経路組み立てを検査する。
実機走行での幅・停止位置・全区間の通行可否は未検証である。
