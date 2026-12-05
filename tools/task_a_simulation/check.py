"""r008 の静的な完全封鎖を全列挙し、CP横断・帰還が可能な各配置で閉ループ走行する。"""
import csv
import json
from pathlib import Path
from itertools import combinations
import sys

import sim
ROOT = sim.OUT
with (sim.RDIR / 'variable/edges.csv').open() as f:
    edges = [(r['source'], r['target']) for r in csv.DictReader(f)]
cp = {'O11','O13'}
def reachable(closed):
    todo = [('G', False)]
    seen = set(todo)
    while todo:
        node, crossed = todo.pop()
        if crossed and node == 'G':
            return True
        for a,b in edges:
            if (a,b) in closed or node not in (a,b):
                continue
            state = (a if node == b else b, crossed or {a,b} == cp)
            if state not in seen:
                seen.add(state)
                todo.append(state)
    return False
def name(closed):
    return '+'.join('-'.join(e) for e in closed) or 'clear'
cases = [c for n in range(14) for c in combinations(edges,n) if reachable(c)]
if __name__ == '__main__':
    part,total = map(int,sys.argv[1:])
    print('feasible',len(cases),flush=True)
    sim.rclpy.init(args=['--ros-args','-p',f'config_yaml_path:={sim.RDIR}/route_config_task_a.yaml','-p',f'csv_base_dir:={sim.RDIR}','-p',f'projection_config_path:={sim.RDIR}/projection.yaml'])
    for c in cases[part::total]:
        node=sim.RoutePlannerNode()
        try: sim.run(node,name(c))
        finally: node.destroy_node()
    sim.rclpy.shutdown()
