from pathlib import Path
import json
import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
p=Path("output/task_a_simulation")
d=json.loads((p/"O10-O12+O10-O11.json").read_text())
font=FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
mpl.rcParams["pdf.fonttype"]=42
f=plt.figure(figsize=(6.4,9.4),facecolor="white")
def line(y,s,size=11,c="#173348"):
 f.text(.07,y,s,fontproperties=font,fontsize=size,color=c,va="top",linespacing=1.5)
line(.968,"つくばチャレンジ 2026     ／     経路 r008",10,"#15736e")
line(.929,"選択課題A　封鎖時のリルート",23)
line(.87,"通行可能な全172配置で、CP横断後に本線へ復帰",15,"#146960")
line(.821,"全8,192配置を独立に探索。CP横断と帰還を両立できない8,020配置を除外。\n封鎖なし1件・単独封鎖9件・複数封鎖162件を2Dモデルで個別に走行した。",10)
line(.747,"単独封鎖　全13区間の結果",14)
line(.698,"5件　迂回して復帰　　 O4–O8、O8–O10、O10–O12、O12–O13、O10–O11",9.8)
line(.665,"4件　元の経路で復帰　 O4–O5、O8–O9、O9–O5、O9–O11",9.8)
line(.632,"4件　経路がなく停止　 G–O2、O2–O3、O3–O4（入口側）、O11–O13（CP）",9.8)
line(.572,"二重封鎖　2回目の再探索後の走行軌跡",14)
a=f.add_axes([.06,.225,.53,.305]); tr=[r for r in d['trace'] if r[0]>=265.9]
a.plot([r[1] for r in tr],[r[2] for r in tr],color="#13867c",lw=2)
n=d['nodes']
for k,b in [('O10','O11'),('O10','O12')]:
 x,y=zip(n[k],n[b]);a.plot(x,y,'--',color="#bc513f",lw=1.2)
for k in ['G','O8','O10','O11','O13']:
 x,y=n[k];a.scatter(x,y,s=12,color="#163a47");a.annotate(k,(x,y),xytext=(4,1),textcoords='offset points',fontsize=8)
x,y=[sum(v)/2 for v in zip(n['O11'],n['O13'])];a.plot(x,y,'D',color='#c78212',ms=5);a.annotate('CP',(x,y),xytext=(3,3),textcoords='offset points',fontsize=8)
a.axis('equal');a.axis('off')
f.text(.60,.505,"緑実線　走行軌跡\n赤破線　封鎖区間\n黄の◆　CP判定断面の中心",fontproperties=font,fontsize=9,va='top',linespacing=1.6)
f.text(.60,.416,"178.1秒　O10–O12封鎖\n265.9秒　O10–O11封鎖\n414.0秒　初回CP横断\n633.1秒　WP0739到達",fontproperties=font,fontsize=9,va='top',linespacing=1.65)
line(.203,"封鎖の判定と検証条件",14)
line(.157,"同じ通路で局所回避が3回失敗すると既知の封鎖を除いて再探索する。試験では\n封鎖区間で進めない条件を与え、O11–O13の中間断面の横断、出口への帰還、\nWP0739到達を確認した。実機の障害物検知と車両との離隔は未検証。",9.8)
f.savefig('docs/reports/task-a-reroute-r008.pdf')
