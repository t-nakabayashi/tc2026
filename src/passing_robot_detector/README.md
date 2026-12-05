# passing_robot_detector

## 1. 概要

選択課題E（すれ違いロボットの認識）のためのノードである。URG の `/scan` で自車の横を
通過した物体を検知し、通過前後のカメラ画像を外部 CLI の AI エージェントへ渡して、
ロボットかどうかとナンバーを判定させる。評価区間で最初にロボットと判定した候補の
ナンバーを、画面とスピーカーで報告する。

走行系へは何も出力しない。購読だけで動き、起動・停止・異常終了は走行に影響しない。
判定の考え方と制約は [詳細設計書](docs/passing_robot_detector_詳細設計書.md) を参照する。

## 2. 前提

- 入力: `/scan`（URG）、`/ypspur_ros/odom`、`/usb_cam/image_raw`、`/follower_state`、
  `/avoidance_status`。共通起動（`icart_bringup`）で走行系とセンサが動いていること。
- AI 判定: `codex`（主）または `claude`（予備）の CLI が、ログイン済みで
  ネットワークへ接続できること。
- 音声: `robot_voice` の日本語音声データ（`ros2 run robot_voice prepare_voice_runtime`）。
  未導入なら音声なしで動き、画面だけで報告する。
- 画面: `DISPLAY` があること。無ければ画面なしで動く。

## 3. ビルド

```bash
colcon build --symlink-install --packages-select passing_robot_detector
source install/setup.bash
```

## 4. 起動

走行系とは別の端末で起動する。

```bash
ros2 launch passing_robot_detector passing_robot_detector.launch.py
```

AI 判定の既定は `gpt-6.2-sol`、推論 `medium`、Fast 要求である。
Codex は保存済み認証を使い、ユーザー設定・プラグイン・シェル・Web検索を読み込まない。
作業ディレクトリの `classification_instructions.txt` に判定専用の指示を保存し、
指定画像と要求文を渡す。Fast の可否と応答時間はアカウント・回線・サービス状態に依存する。

AI 判定は `codex exec` で行い、異常終了、タイムアウト、応答の形式不備、候補の回答漏れが
あれば、未判定の候補を `claude -p` で判定し直す。実行ファイルが見つからない CLI は起動時に外す。
起動ログの「AI 判定の CLI: primary:codex → fallback:claude」で使う CLI を確認できる。
同じ CLI が 2 回続けて失敗すると、次の判定から他方を先に試す。

起動後の流れ:

1. 起動直後は「区間待ち」（画面表示 `waiting_section`）。すれ違いを検知しても判定しない。
2. `/follower_state` の目標が `WP1150` 以降（往路の信号あり横断歩道 E07 を渡り切った先）に
   なると、自動で区間に入る（`active`）。以後、区間外へは戻らない。
3. 対象のすれ違いを通過時刻順に判定する（`active (AI judging)`）。先に通過した候補を
   判定できなければ、`judgement_blocked` と表示して `reset` まで報告を保留する。
4. ロボットと判定すると、画面に `PASSED ROBOT No. <番号>` と通過前後の画像を表示し、
   「すれ違ったロボットのナンバーは、ゼロ、ロク、ゴー、です。」を 2 回読み上げる
   （`REPORTED`）。以後の検知は判定しない。

操作者のコマンド（`std_msgs/String` を `~/command` へ送る）:

| コマンド | 動作 |
| --- | --- |
| `arm` | 区間内として扱う。自動の区間判定が働かない場合に使う |
| `disarm` | 処理中の判定を取り消し、`arm` まで区間外として扱う |
| `reset` | 報告と処理中の判定を取り消し、現在の区間設定で判定をやり直す |
| `repeat` | 報告を再度読み上げる |
| `test_voice` | 「イチ、ニー、サン」を読み上げる |

```bash
ros2 topic pub --once /passing_robot_detector/command std_msgs/msg/String "{data: arm}"
```

`arm` などの操作者の介入は、ロボットによる報告の代わりにはならない。本走行で使う場合は、
随行委員の判断に従う。

## 5. パラメータ

利用者が変更しうるものだけを示す。全体は `params/default.yaml` と詳細設計書 4 章を参照する。

| 名前 | 型 | 既定値 | 変更時に何が変わるか |
| --- | --- | --- | --- |
| `section_start_wp_index` | int | 1150 | 区間開始とみなす目標ウェイポイント番号 |
| `require_section` | bool | true | false で起動直後から区間内（記録再生の確認用）。launch 引数でも指定できる |
| `include_avoidance_overtake` | bool | true | false で回避中の追い越しを対象外にする |
| `cli_command` | string[] | gpt-6.2-sol / medium / Fast 要求 | 主の CLI。`{prompt}` を要求文、`{images}` を画像引数へ置換する |
| `cli_image_arg` | string | `--image={path}` | 主の CLI の画像 1 枚ごとの引数。空なら作業ディレクトリの画像を開かせる |
| `fallback_cli_command` | string[] | claude -p | 予備の CLI。`[""]` で予備を使わない |
| `fallback_cli_image_arg` | string | `""` | 予備の CLI の画像引数 |
| `cli_timeout_sec` | float | 90.0 | AI 判定を待つ上限 [s] |
| `min_robot_confidence` | float | 0.5 | ロボットとして報告する確信度の下限 |
| `audio_device` | string | default | ALSA の出力先 |
| `show_window` | bool | true | 報告画面の表示。launch 引数でも指定できる |

## 6. 確認方法

```bash
ros2 topic echo /passing_robot_detector/status     # 1 Hz の状態（区間・AI 判定中・報告済み）
ros2 topic echo /passing_robot_detector/events     # 検知と AI 判定の記録
ros2 topic echo /passing_robot_detector/report     # 報告内容（最後の 1 件を保持）
```

AI への要求と応答は、作業ディレクトリ（既定はシステムの一時ディレクトリ配下の
`passing_robot_detector/<日時>_<id>/`）に `prompt.txt`・画像・`response.txt` として残る。

記録した bag での確認:

```bash
# 検知だけを一覧する（AI 判定なし）
python3 src/passing_robot_detector/tools/evaluate_bag.py <bag_dir> --start 560 --end 660

# ノードを動かして AI 判定まで確認する
ros2 launch passing_robot_detector passing_robot_detector.launch.py require_section:=false
ros2 bag play <bag_dir> --start-offset 585 --playback-duration 40 \
  --topics /scan /ypspur_ros/odom /usb_cam/image_raw /follower_state /avoidance_status
```

実走行での検知率・誤検知率は確認していない。確認済みの範囲は詳細設計書 9 章に示す。

## 7. 関連文書

- [詳細設計書](docs/passing_robot_detector_詳細設計書.md)
- [robot_voice](../robot_voice/README.md)（音声データの準備）
- [avoidance_advisor](../avoidance_advisor/README.md)（同じ CLI 実行部を使う AI 助言）
- [つくばチャレンジ2026 公式情報参照ガイド](../../docs/references/tsukuba_challenge_2026/README.md)
