"""最終回復の座標・経路検査。ROSとGPTに依存しない。"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RecoveryScan:
    pose: tuple
    ranges: tuple
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    offset_x: float = .075


def recovery_scan_metadata_valid(scan):
    """参考scanの座標・角度・距離の定義を検査する。各光線の欠測値は許す。"""
    return (len(scan.pose) == 3 and len(scan.ranges) >= 3
            and all(math.isfinite(v) for v in (
                *scan.pose, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max, scan.offset_x))
            and scan.angle_increment > 0
            and 0 <= scan.range_min < scan.range_max
            and math.isfinite(scan.angle_min+(len(scan.ranges)-1)*scan.angle_increment))


def local_point(point, origin):
    dx, dy = point[0]-origin[0], point[1]-origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return (c*dx+s*dy, -s*dx+c*dy)


def world_point(point, origin):
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return (origin[0]+c*point[0]-s*point[1], origin[1]+s*point[0]+c*point[1])


def path_samples(points, step=.10):
    for a, b in zip(points, points[1:]):
        count = max(1, math.ceil(math.dist(a, b)/step))
        for i in range(count+1):
            yield (a[0]+(b[0]-a[0])*i/count, a[1]+(b[1]-a[1])*i/count)


def scan_path_clear(points, scan, radius, *, outside_view_observed=False, require_returns=False):
    """円形車体の掃引を光線の観測範囲と照合する。遮蔽・欠測・視野外は拒否する。"""
    if (len(points) < 2 or not recovery_scan_metadata_valid(scan)
            or not math.isfinite(radius) or radius <= 0):
        return False
    local = [local_point(p, scan.pose) for p in points]
    # 開始時に車体が既に占める円は観測不要。新しく占める領域だけを検査する。
    start = local[0]
    offsets = [(0., 0.)]+[(radius*math.cos(i*math.pi/16), radius*math.sin(i*math.pi/16)) for i in range(32)]
    for x, y in path_samples(local):
        for ox, oy in offsets:
            px, py = x+ox, y+oy
            if math.hypot(px-start[0], py-start[1]) < radius-.05:
                continue
            sx = px-scan.offset_x
            distance = math.hypot(sx, py)
            angle = math.atan2(py, sx)
            # 全周scanの表現をangle_minに合わせる。
            while angle < scan.angle_min:
                angle += 2*math.pi
            index = (angle-scan.angle_min)/scan.angle_increment
            lo = math.floor(index)
            if lo < 0 or lo >= len(scan.ranges):
                if outside_view_observed:
                    continue
                return False
            following=lo+1
            if following >= len(scan.ranges):
                if scan.angle_increment*(len(scan.ranges)-1) < 2*math.pi-1e-5:
                    if outside_view_observed:
                        continue
                    return False
                following=0
            for value in (scan.ranges[lo],scan.ranges[following]):
                if require_returns and not scan.range_min < value <= scan.range_max:
                    return False
                if math.isnan(value) or value <= scan.range_min or value == -math.inf:
                    return False
                limit = scan.range_max if value == math.inf else min(value, scan.range_max)
                # サンプリング間隔と角度量子化を余裕に含める。
                if distance+.08+distance*scan.angle_increment > limit:
                    return False
    return True


def corridor_contains(point, route_points):
    """経路中心線からの符号付き横距離を各区間の許容幅と比較する。"""
    for a, b in zip(route_points, route_points[1:]):
        dx, dy = b['x']-a['x'], b['y']-a['y']
        length = math.hypot(dx, dy)
        if length < 1e-6:
            continue
        rx, ry = point[0]-a['x'], point[1]-a['y']
        along = (rx*dx+ry*dy)/length
        lateral = (dx*ry-dy*rx)/length
        if (-1e-6 <= along <= length+1e-6
                and -min(a['right'], b['right'])-1e-6 <= lateral <= min(a['left'], b['left'])+1e-6):
            return True
    return False


def validate_plan(payload, context):
    """モデルが作れるのは0〜3点と既存の復帰点IDだけ。座標の上書きは許さない。"""
    if not isinstance(payload, dict) or set(payload) != {'waypoints', 'rejoin_index', 'rationale'}:
        return None, 'recovery_schema'
    points = payload['waypoints']
    index = payload['rejoin_index']
    if (not isinstance(points, list) or len(points) > 3 or isinstance(index, bool)
            or not isinstance(index, int) or not isinstance(payload['rationale'], str)):
        return None, 'recovery_schema'
    rejoin = next((p for p in context['rejoin_candidates'] if p['index'] == index), None)
    if rejoin is None:
        return None, 'recovery_rejoin'
    result = []
    for point in points:
        if not isinstance(point, dict) or set(point) != {'x', 'y'}:
            return None, 'recovery_schema'
        values = (point['x'], point['y'])
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
            return None, 'recovery_coordinates'
        if math.hypot(*values) > context['max_distance_m']:
            return None, 'recovery_range'
        result.append(tuple(values))
    result.append((rejoin['x'], rejoin['y']))
    chain = [(0., 0.)]+result
    if any(math.dist(a,b) < .15 for a,b in zip(chain, chain[1:])):
        return None, 'recovery_duplicate_point'
    if sum(math.dist(a,b) for a,b in zip(chain, chain[1:])) > 2*context['max_distance_m']:
        return None, 'recovery_length'
    if not context.get('allow_outside_corridor', False) and not all(
            corridor_contains(p, context['corridor']) for p in path_samples(chain)):
        return None, 'recovery_corridor'
    return result, ''


@dataclass(frozen=True)
class GroundGrid:
    origin: tuple
    resolution: float
    width: int
    height: int
    cells: tuple

    def inflated(self, radius):
        import numpy as np
        from scipy.ndimage import distance_transform_edt
        if (self.width <= 0 or self.height <= 0 or len(self.cells) != self.width*self.height
                or not math.isfinite(self.resolution) or self.resolution <= 0):
            return None
        data=np.asarray(self.cells).reshape(self.height,self.width)
        distance=distance_transform_edt(np.pad(data==0,1))[1:-1,1:-1]
        clearance=distance*self.resolution-self.resolution*math.sqrt(2)
        safe=np.where(clearance>=radius+.05,0,100)
        return GroundGrid(self.origin,self.resolution,self.width,self.height,tuple(safe.ravel()))

    def supports(self, point):
        if (not math.isfinite(self.resolution) or self.resolution <= 0
                or len(self.cells) != self.width*self.height):
            return False
        x,y=local_point(point,self.origin)
        ix,iy=math.floor(x/self.resolution),math.floor(y/self.resolution)
        return (0 <= ix < self.width and 0 <= iy < self.height
                and self.cells[iy*self.width+ix] == 0)

    def path_supported(self, points):
        return all(self.supports(p) for p in path_samples(points, min(.05,self.resolution/2)))


def supported_route_within_width(grid, context):
    """観測済み車体中心セルだけで、通常幅内に復帰可能な連結領域があるか調べる。"""
    from collections import deque
    origin=context['origin_map']
    def cell(point):
        x,y=local_point(point,grid.origin)
        return math.floor(x/grid.resolution),math.floor(y/grid.resolution)
    start=cell(origin[:2])
    targets={cell(world_point((p['x'],p['y']),origin)) for p in context['rejoin_candidates']}
    seen=set();queue=deque([start])
    while queue:
        x,y=queue.popleft()
        if (x,y) in seen or not (0<=x<grid.width and 0<=y<grid.height):
            continue
        seen.add((x,y))
        if grid.cells[y*grid.width+x] != 0:
            continue
        point=world_point(((x+.5)*grid.resolution,(y+.5)*grid.resolution),grid.origin)
        if not corridor_contains(local_point(point,origin),context['corridor']):
            continue
        if (x,y) in targets:
            return True
        queue.extend(((x+1,y),(x-1,y),(x,y+1),(x,y-1)))
    return False


def recovery_route_indices(waypoints, start, origin, max_waypoints=5, max_distance=15.):
    """未通過の同一進行区間を固定する。近接する復路・再訪・STOPの先へ飛ばさない。"""
    if not 0 <= start < len(waypoints):
        return []
    def xy(index):
        p=waypoints[index].pose
        return p.x,p.y
    def vector(a,b):
        dx,dy=b[0]-a[0],b[1]-a[1]
        length=math.hypot(dx,dy)
        return (dx/length,dy/length) if math.isfinite(length) and length>1e-6 else None
    anchor=xy(start)
    incoming=next((v for i in range(start-1,-1,-1)
                   if (v:=vector(xy(i),anchor)) is not None),None)
    if incoming is None:
        incoming=next((v for i in range(start+1,len(waypoints))
                       if (v:=vector(anchor,xy(i))) is not None),None)
    if incoming is None:
        incoming=vector(origin,anchor) or (math.cos(waypoints[start].pose.yaw),math.sin(waypoints[start].pose.yaw))
    def opposite(v):
        return v is not None and v[0]*incoming[0]+v[1]*incoming[1] < -1e-6
    result=[];distance=math.dist(origin,anchor)
    for i in range(start,min(len(waypoints),start+max_waypoints+1)):
        p=xy(i)
        if not all(math.isfinite(v) for v in p):
            break
        if i>start:
            distance+=math.dist(xy(i-1),p)
            if opposite(vector(xy(i-1),p)) or any(math.dist(xy(j),p)<.05 for j in result):
                break
        if not math.isfinite(distance) or distance>max_distance:
            break
        stop=waypoints[i].line_stop or waypoints[i].signal_stop
        outgoing=next((v for j in range(i+1,len(waypoints))
                       if (v:=vector(p,xy(j))) is not None),None)
        if i>start and not stop and opposite(outgoing):
            break
        result.append(i)
        if stop or opposite(outgoing):
            break
    return result


def nearest_recovery_waypoint(waypoints, indices, position):
    """候補を広げず、同じ進行区間のWPを距離・経路順で選ぶ。車体の旋回方位は使わない。"""
    valid=[i for i in indices if 0<=i<len(waypoints)
           and all(math.isfinite(v) for v in (waypoints[i].pose.x,waypoints[i].pose.y))]
    return min(valid,key=lambda i:(math.dist(position,(waypoints[i].pose.x,waypoints[i].pose.y)),i)) if valid else None
