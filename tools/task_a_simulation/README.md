# 選択課題Aの経路検証

r008の13区間それぞれを開通または完全封鎖として扱う。独立した到達可能性探索で、入口GからO11–O13を横断してGに戻れる配置を選び、各配置で経路生成と追従制御を2D車体モデルに接続する。対象区間では前方閉塞と車体の滞留を与える。帰還側の空間は観測済みとして扱う。

ワークスペースをビルドしてROS環境を読み込み、ルートディレクトリで実行する。結果は `output/task_a_simulation/` に保存する。

```bash
source install/setup.bash
python3 tools/task_a_simulation/check.py 0 1
python3 tools/task_a_simulation/results.py
```

通路途中で遭遇する試験では、進入側端点からの位置を通路長に対する百分率で指定する。出力JSONの `reports` は再計画要求と応答、`trace` は時刻と車体のXY座標、`cp` はCP断面の横断時刻を示す。

```bash
python3 tools/task_a_simulation/sim.py O10-O12@25 O10-O12@50 O10-O12@75 O11-O10@50
```
