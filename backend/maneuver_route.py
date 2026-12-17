"""Vehicle-footprint roadmap with lane-centred travel and forward/reverse connectors."""
import heapq
import hashlib
import itertools
import json
import math
import time
try:from backend.planning_cancel import check_cancelled
except ModuleNotFoundError:from planning_cancel import check_cancelled
from copy import copy
from pathlib import Path

try:
    from backend.kinematic_route import _direction, _footprint_drivable, _seam_aware_locator, _direct_curve
    from backend.hybrid_astar import forward_connections
except ModuleNotFoundError:
    from kinematic_route import _direction, _footprint_drivable, _seam_aware_locator, _direct_curve
    from hybrid_astar import forward_connections
try:
    from backend.reeds_shepp_vendor import generate_path
    from backend.planning_map import body_polygon
except ModuleNotFoundError:
    from reeds_shepp_vendor import generate_path
    from planning_map import body_polygon


def angle(value):
    return (value + 180.) % 360. - 180.


def rear_pose(center, offset):
    forward = _direction(center[2]) * offset
    return center[0] - forward.real, center[1] - forward.imag, center[2]


def center_pose(rear, offset):
    forward = _direction(rear[2]) * offset
    return rear[0] + forward.real, rear[1] + forward.imag, rear[2]


def gears(rows):
    directions = []
    last = 1
    for a,b in zip(rows,rows[1:]):
        heading = math.radians(a[2] + angle(b[2]-a[2]) / 2.)
        projection = (b[0]-a[0])*math.cos(heading)+(b[1]-a[1])*math.sin(heading)
        if abs(projection) > 1e-7:
            last = 1 if projection > 0. else -1
        directions.append(last)
    return directions + [last]


def validate(rows, start, goal, wheelbase, steer, free, offset):
    if not rows:
        raise ValueError('规划未返回轨迹')
    for row, expected in ((rows[0],start),(rows[-1],goal)):
        if math.hypot(row[0]-expected[0],row[1]-expected[1]) > 1e-4 or abs(angle(row[2]-expected[2])) > 1e-3:
            raise ValueError('轨迹未精确连接起终点位姿')
    limit = math.tan(math.radians(steer))/wheelbase
    dense = [rows[0]]
    for a,b in zip(rows,rows[1:]):
        ds = math.hypot(b[0]-a[0],b[1]-a[1])
        delta = math.radians(angle(b[2]-a[2]))
        if ds < 1e-7:
            if abs(delta) > 1e-5:
                raise ValueError('轨迹包含原地航向跳变')
            continue
        arc = ds if abs(delta)<1e-6 else ds*abs(delta)/(2.*math.sin(abs(delta)/2.))
        if abs(delta)/arc > limit+1e-3 or abs(a[3]) > limit+1e-3:
            raise ValueError('轨迹超过车辆转弯曲率限制')
        count = max(1,math.ceil(ds/.06),math.ceil(abs(delta)/math.radians(1.)))
        for index in range(1,count+1):
            t = index/count
            row = (a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),a[2]+math.degrees(delta)*t,a[3],a[4])
            if not free(row[0],row[1],row[2]):
                raise ValueError('轨迹整车扫掠越出可行驶区域')
            dense.append(row)
    if not free(*rows[0][:3]):
        raise ValueError('起点车身超出可行驶区域')
    centers = [tuple(center_pose(row,offset))+(row[3],row[4]) for row in dense]
    return centers,dense


def _length(rows):
    return sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(rows,rows[1:]))


_SURFACES = {}


def driving_surface(road_map):
    """Union actual lane-width strips; rectangle coverage checks the whole body."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    from shapely.prepared import prep
    key = hashlib.sha256(road_map.to_opendrive().encode()).hexdigest()
    if key not in _SURFACES:
        polygons = []
        for wp in road_map.generate_waypoints(.5):
            if str(wp.lane_type).split('.')[-1]!='Driving':
                continue
            for child in wp.next(.5):
                if str(child.lane_type).split('.')[-1]!='Driving':
                    continue
                a,b = wp.transform,child.transform
                first,last = complex(a.location.x,a.location.y),complex(b.location.x,b.location.y)
                n0,n1 = 1j*_direction(a.rotation.yaw)*wp.lane_width/2.,1j*_direction(b.rotation.yaw)*child.lane_width/2.
                points = (first-n0,last-n1,last+n1,first+n0)
                polygon = Polygon([(p.real,p.imag) for p in points])
                if polygon.is_valid:
                    polygons.append(polygon)
        # Only bridge sub-centimetre survey seams in the imported OpenDRIVE.
        surface = unary_union(polygons).buffer(.025,join_style=2).buffer(-.01,join_style=2)
        _SURFACES[key] = prep(surface)
    return _SURFACES[key]


def analytic(start,goal,base,wheelbase,steer,free,reverse=True,max_length=None):
    distance = math.hypot(goal[0]-start[0],goal[1]-start[1])
    if distance < 1e-5 and abs(angle(goal[2]-start[2])) < 1e-3:
        return [tuple(start)+(0.,base)]
    limit = max_length or distance+16.
    # Quintic lane-change connections avoid Dubins loops for small offsets.
    for direction in ((1,-1) if reverse else (1,)):
        a,b = (start,goal) if direction>0 else ((start[0],start[1],start[2]+180.),(goal[0],goal[1],goal[2]+180.))
        bearing = math.degrees(math.atan2(b[1]-a[1],b[0]-a[0]))
        if distance > .05 and abs(angle(b[2]-a[2])) < 35. and abs(angle(bearing-a[2])) < 70.:
            try:
                raw = _direct_curve(a,b,base,steps_per_metre=12.,wheelbase=wheelbase,max_steer=steer)
                rows = raw if direction>0 else [(x,y,yaw-180.,-curvature,wp) for x,y,yaw,curvature,wp in raw]
                if _length(rows)<=limit and all(free(*row[:3]) for row in rows):
                    return rows
            except ValueError:
                pass
    if reverse:
        candidate = reeds_shepp(start,goal,base,wheelbase,steer,free,limit)
        if candidate:
            return candidate
    for direction in ((1,-1) if reverse else (1,)):
        a,b = (start,goal) if direction>0 else ((start[0],start[1],start[2]+180.),(goal[0],goal[1],goal[2]+180.))
        def check(x,y,yaw=None):
            return free(x,y,None if yaw is None else yaw-(180. if direction<0 else 0.))
        for raw in forward_connections(a,b,wheelbase,steer,is_free=check,spacing=.12,max_length=limit):
            if _length(raw)>limit:
                continue
            return [(x,y,yaw-(180. if direction<0 else 0.),curvature*direction,base) for x,y,yaw,curvature in raw]
    return None


def reeds_shepp(start,goal,base,wheelbase,steer,free,max_length=math.inf):
    candidates = []
    for factor in (1.,1.3,1.7,2.2):
        curvature = math.tan(math.radians(steer))/wheelbase/factor
        for path in generate_path((start[0],start[1],math.radians(start[2])),(goal[0],goal[1],math.radians(goal[2])),curvature,1e-5):
            length = path.L/curvature
            if length<=max_length:
                changes = sum(a*b<0 for a,b in zip(path.lengths,path.lengths[1:]))
                candidates.append((length+.6*changes,path,curvature))
    for _,path,limit in sorted(candidates,key=lambda row:row[0]):
        x,y,yaw = start[0],start[1],math.radians(start[2])
        rows = [(x,y,start[2],0.,base)]
        valid = True
        for mode,normalized in zip(path.ctypes,path.lengths):
            curvature = limit*(1. if mode=='L' else -1. if mode=='R' else 0.)
            length = normalized/limit
            count = max(1,math.ceil(abs(length)/.12))
            ds = length/count
            # At a cusp the outgoing curvature/gear belongs to this segment.
            rows[-1] = rows[-1][:3]+(curvature,base)
            for _ in range(count):
                next_yaw = yaw+curvature*ds
                if abs(curvature)<1e-8:
                    x,y = x+ds*math.cos(yaw),y+ds*math.sin(yaw)
                else:
                    x += (math.sin(next_yaw)-math.sin(yaw))/curvature
                    y += (math.cos(yaw)-math.cos(next_yaw))/curvature
                yaw = next_yaw
                if not free(x,y,math.degrees(yaw)):
                    valid = False
                    break
                rows.append((x,y,math.degrees(yaw),curvature,base))
            if not valid:
                break
        if valid and math.hypot(x-goal[0],y-goal[1])<1e-4 and abs(angle(math.degrees(yaw)-goal[2]))<1e-3:
            rows[-1] = tuple(goal)+(rows[-1][3],base)
            return rows
    return None


def hybrid(start,goal,base,wheelbase,steer,free,deadline,heuristic=None,lane_rules=None,offset=0.,validate_candidate=None,lattice=(.36,.68)):
    """Exact bicycle lattice, analytic forward/reverse goal links, and cusp stops."""
    limit = math.tan(math.radians(steer))/wheelbase
    directed = lane_rules is not None
    def key(node):
        grid = lattice[0] if directed else .18
        return round(node[0]/grid),round(node[1]/grid),round(angle(node[2])/4.),node[3]
    def estimate(node):
        distance = math.hypot(goal[0]-node[0],goal[1]-node[1])
        if heuristic:
            query = center_pose(node,offset) if directed else node
            estimate_from_map = heuristic(query[0],query[1])
            distance = estimate_from_map if directed else max(distance,estimate_from_map)
        return distance+(.025 if directed else .03)*abs(angle(goal[2]-node[2]))
    serial = itertools.count()
    source = tuple(start)+(1,)
    queue = [(estimate(source),next(serial),0.,source,None,None)]
    best = {key(source):0.}
    parents = {}
    expansions = 0
    while queue and time.monotonic()<deadline:
        check_cancelled()
        _,_,cost,node,parent,edge = heapq.heappop(queue)
        k = key(node)
        if cost>best.get(k,math.inf)+1e-8 or k in parents:
            continue
        parents[k] = parent,edge,node
        expansions += 1
        distance = math.hypot(goal[0]-node[0],goal[1]-node[1])
        if expansions%(13 if directed else 30)==1 and distance<(10. if directed else 12.):
            tail = analytic(node[:3],goal,base,wheelbase,steer,free,max_length=distance+(12. if directed else 8.))
            if tail:
                chain = []
                current = k
                while parents[current][0] is not None:
                    previous,segment,_ = parents[current]
                    chain.append(segment)
                    current = previous
                result = [tuple(start)+(0.,base)]
                for segment in reversed(chain):
                    result.extend(segment)
                result.extend(tail[1:])
                if not validate_candidate or validate_candidate(result):
                    return result
        directions = (node[3],-node[3]) if directed else (1,-1)
        fractions = (0.,-1.,1.,-.5,.5) if directed else (-1.,-.5,0.,.5,1.)
        for direction in directions:
            for fraction in fractions:
                curvature = limit*fraction
                step = lattice[1] if directed else .45 if distance>2. else .25
                x,y,yaw = node[0],node[1],math.radians(node[2])
                segment = []
                count = 4 if directed else math.ceil(step/.12)
                ds = direction*step/count
                for _ in range(count):
                    next_yaw = yaw+curvature*ds
                    if abs(curvature)<1e-8:
                        x,y = x+ds*math.cos(yaw),y+ds*math.sin(yaw)
                    else:
                        x += (math.sin(next_yaw)-math.sin(yaw))/curvature
                        y += (math.cos(yaw)-math.cos(next_yaw))/curvature
                    yaw = next_yaw
                    if not free(x,y,math.degrees(yaw)):
                        break
                    if directed:
                        cx,cy,heading = center_pose((x,y,math.degrees(yaw)),offset)
                        reference = lane_rules.reference(cx,cy)
                        if reference and not lane_rules.is_bidirectional(cx,cy) and not lane_rules.endpoint_maneuver(cx,cy) and abs(angle(heading + (180. if direction<0 else 0.) - reference['yaw'])) > lane_rules.settings.get('lane_heading_tolerance_deg',100.):
                            break
                    segment.append((x,y,math.degrees(yaw),curvature,base))
                if len(segment)!=count:
                    continue
                child = x,y,math.degrees(yaw),direction
                ck = key(child)
                if directed:
                    new_cost = cost+step*(1. if direction>0 else 1.4)+(.9 if direction!=node[3] else 0.)+.03*abs(fraction)
                else:
                    new_cost = cost+step*(1. if direction>0 else 1.35)+(.8 if direction!=node[3] else 0.)+.05*step*abs(fraction)
                if new_cost<best.get(ck,math.inf):
                    best[ck] = new_cost
                    heapq.heappush(queue,(new_cost+(1.6 if directed else 1.15)*estimate(child),next(serial),new_cost,child,k,segment))
    return None


class Roadmap:
    def __init__(self,road_map,locate,base,wheelbase,steer,width,length,offset,planning_surface=None,region_revision=0,traffic_rules=None):
        self.map,self.base,self.wheelbase,self.steer,self.offset = road_map,base,wheelbase,steer,offset
        self.map_hash = hashlib.sha256(road_map.to_opendrive().encode()).hexdigest()
        self.locate = _seam_aware_locator(road_map,locate,base)
        self.width,self.length = width,length
        self.region_revision=region_revision
        self.traffic_rules=traffic_rules
        if planning_surface is None:
            self.surface=driving_surface(road_map)
        else:
            from shapely.prepared import prep
            self.surface=prep(planning_surface)
        self.footprint=lambda x,y,yaw:self.surface.covers(body_polygon(x,y,yaw,width,length,margin=.015))
        self.exact=lambda x,y,yaw:self.surface.covers(body_polygon(x,y,yaw,width,length))
        self._road_map = road_map
        self._nodes = None
        self._base_neighbors = None
        self.edges = {}

    @property
    def nodes(self):
        if self._nodes is None:
            self._build_nodes(self._road_map, self.offset)
        return self._nodes

    def _build_nodes(self, road_map, offset):
        self._nodes,self.waypoints = [],[]
        for wp in road_map.generate_waypoints(3.):
            if str(wp.lane_type).split('.')[-1]!='Driving':
                continue
            location = wp.transform.location
            for reverse_heading in (0.,180.):
                center = location.x,location.y,wp.transform.rotation.yaw+reverse_heading
                if self.footprint(*center) and self.free(*rear_pose(center,offset)):
                    self._nodes.append(rear_pose(center,offset))
                    self.waypoints.append(wp)
        self.edges = {}
        self.load_roadmap()

    def load_roadmap(self):
        path = Path('/home/d223/carlaDT-service/runtime/global-route-coverage-20261210.json')
        if not path.exists():
            return
        try:
            document = json.loads(path.read_text())
            expected = document['parameters']
            if document.get('map_hash') != self.map_hash or abs(expected['steer']-self.steer)>.01:
                return
            if len(document['nodes']) != len(self.nodes) or any(abs(expected[key]-value)>.003 for key,value in (('wheelbase',self.wheelbase),('width',self.width),('length',self.length),('offset',self.offset))):
                return
            if any(math.hypot(a[0]-b[0],a[1]-b[1])>.01 or abs(angle(a[2]-b[2]))>.01 for a,b in zip(document['nodes'],self.nodes)):
                return
            for edge in document['edges']:
                i,j = edge['a'],edge['b']
                route = [tuple(row)+(self.waypoints[i],) for row in edge['rows']]
                if any(not self.free(*row[:3]) for row in route):
                    continue
                self.edges[i+2,j+2] = route
                reverse = list(reversed(route))
                reverse = [(row[0],row[1],row[2],reverse[min(index+1,len(reverse)-1)][3],row[4]) for index,row in enumerate(reverse)]
                self.edges[j+2,i+2] = reverse
        except (OSError,ValueError,KeyError,TypeError):
            self.edges = {}

    def free(self,x,y,yaw=None):
        if yaw is None:
            from shapely.geometry import Point
            return self.surface.covers(Point(x,y))
        from shapely.geometry import Polygon
        center = center_pose((x,y,yaw),self.offset)
        forward = _direction(yaw)
        points = [complex(center[0],center[1])+forward*complex(dx,dy) for dx,dy in ((-self.length/2,-self.width/2),(self.length/2,-self.width/2),(self.length/2,self.width/2),(-self.length/2,self.width/2))]
        rules=getattr(self,'traffic_rules',None)
        return self.surface.covers(Polygon([(p.real,p.imag) for p in points])) and (rules is None or rules.allows_heading(*center))

    def validate(self,rows,start,goal):
        centers,rear=validate(rows,start,goal,self.wheelbase,self.steer,self.free,self.offset)
        if self.traffic_rules:
            self.traffic_rules.validate(centers)
        return centers,rear

    def forward_turn(self, start, goal, time_budget=18.):
        """Try a wider turn through the local road surface, with the original poses."""
        from shapely.geometry import Point
        if not self.traffic_rules or math.hypot(goal[0]-start[0], goal[1]-start[1]) > 36.:
            return None
        padded = copy(self)
        # Use stable dimensions for the search. Its footprint margin covers the
        # sub-millimetre precision of the native CARLA geometry.
        padded.width = round(self.width,3) + .065
        padded.length = round(self.length,3) + .065
        padded.offset = round(self.offset,3)
        # The lane search has its own sampling order at road boundaries.
        # Use one fresh cache for the fallback and its final traffic audit.
        self.traffic_rules.cache.clear()
        source, target = rear_pose(start,padded.offset), rear_pose(goal,padded.offset)
        grid = .6
        ox,oy = min(source[0],target[0])-27., min(source[1],target[1])-17.
        width = int((max(source[0],target[0])-ox+18.)/grid)
        height = int((max(source[1],target[1])-oy+15.)/grid)
        def cell(x,y):
            return round((x-ox)/grid), round((y-oy)/grid)
        free = set()
        for i in range(width):
            for j in range(height):
                x,y = ox+i*grid, oy+j*grid
                if all(self.surface.covers(Point(x+dx,y+dy)) for dx,dy in ((0,0),(1.4,0),(-1.4,0),(0,1.4),(0,-1.4))):
                    free.add((i,j))
        end = cell(*goal[:2])
        distances, queue = {end:0.}, [(0.,end)]
        neighbors = [(i,j,grid*math.hypot(i,j)) for i in (-1,0,1) for j in (-1,0,1) if i or j]
        while queue:
            check_cancelled()
            distance,(i,j) = heapq.heappop(queue)
            if distance != distances[i,j]:
                continue
            for di,dj,step in neighbors:
                child = i+di,j+dj
                if child in free and distance+step < distances.get(child,math.inf):
                    distances[child] = distance+step
                    heapq.heappush(queue,(distance+step,child))
        def heuristic(x,y):
            i,j = cell(x,y)
            distance = distances.get((i,j))
            if distance is None:
                distance = min(distances.get((i+dx,j+dy),math.inf)+grid*math.hypot(dx,dy) for dx in range(-2,3) for dy in range(-2,3))
            return distance if math.isfinite(distance) else 1.3*math.hypot(x-goal[0],y-goal[1])
        validated = None
        def accept(rows):
            nonlocal validated
            if -1 in gears(rows):
                return False
            try:
                validated = padded.validate(rows,source,target)
            except ValueError:
                return False
            return True
        # A small change of starting pose can move a viable connection between lattice cells.
        curvature = math.tan(math.radians(self.steer))/self.wheelbase
        padded.wheelbase = round(self.wheelbase,3)
        padded.steer = math.degrees(math.atan(curvature*padded.wheelbase))
        for fraction, lattice in ((1.,(.32,.60)), (1.,(.36,.68)), (.99,(.36,.68))):
            steer = math.degrees(math.atan(curvature*padded.wheelbase*fraction))
            hybrid(source,target,self.base,padded.wheelbase,steer,padded.free,time.monotonic()+time_budget/3,heuristic=heuristic,lane_rules=padded.traffic_rules,offset=padded.offset,validate_candidate=accept,lattice=lattice)
            if validated:
                return validated
        return validated

    def plan(self,start,goal,time_budget=35.,endpoint_edges=None):
        deadline = time.monotonic()+time_budget
        rear_start,rear_goal = rear_pose(start,self.offset),rear_pose(goal,self.offset)
        if not self.exact(*start) or not self.exact(*goal):
            raise ValueError('起点或终点的完整车身不在可行驶区域内')
        # Short manoeuvres can require several forward/reverse moves.
        direct = analytic(rear_start,rear_goal,self.base,self.wheelbase,self.steer,self.free,reverse=True)
        if direct and math.hypot(goal[0]-start[0],goal[1]-start[1])<12. and (self.traffic_rules is None or math.isfinite(self.traffic_rules.route_cost(direct,self.offset))):
            return self.validate(direct,rear_start,rear_goal)
        nodes = [rear_start,rear_goal]+self.nodes
        self.edges = {key:value for key,value in self.edges.items() if key[0]>=2 and key[1]>=2}
        if endpoint_edges:
            self.edges.update(endpoint_edges)
        bases = [self.base,self.base]+self.waypoints
        if self._base_neighbors is None:
            base_nb = {}
            n_static = len(self.nodes)
            for idx_s in range(n_static):
                p = self.nodes[idx_s]
                nearby = []
                for j_s in range(n_static):
                    if j_s == idx_s:
                        continue
                    q = self.nodes[j_s]
                    dx, dy = q[0] - p[0], q[1] - p[1]
                    if abs(dx) > 15. or abs(dy) > 15.:
                        continue
                    d = math.hypot(dx, dy)
                    if d <= 15. and abs(angle(q[2] - p[2])) < 100.:
                        nearby.append((d, j_s + 2))
                nearby.sort()
                base_nb[idx_s + 2] = [j for _, j in nearby[:14]]
            self._base_neighbors = base_nb
        neighbors = {}
        # Start node (0) neighbors
        near0 = []
        for j in range(1, len(nodes)):
            q = nodes[j]
            d = math.hypot(q[0] - rear_start[0], q[1] - rear_start[1])
            if d <= 22. and (j == 1 or abs(angle(q[2] - rear_start[2])) < 110.):
                near0.append((d, j))
        near0.sort()
        neighbors[0] = list(dict.fromkeys([j for _, j in near0[:30]] + [j for i, j in self.edges if i == 0]))
        if math.hypot(rear_start[0] - rear_goal[0], rear_start[1] - rear_goal[1]) <= 20. and 1 not in neighbors[0]:
            neighbors[0].insert(0, 1)
        neighbors[1] = []
        edge_out = {}
        for i, j in self.edges:
            edge_out.setdefault(i, []).append(j)
        for index in range(2, len(nodes)):
            p = nodes[index]
            nb = list(self._base_neighbors.get(index, ()))
            extra = edge_out.get(index)
            if extra:
                nb = list(dict.fromkeys(nb + extra))
            if math.hypot(p[0] - rear_goal[0], p[1] - rear_goal[1]) <= 20.:
                nb.insert(0, 1)
            neighbors[index] = nb
        serial = itertools.count()
        costs,parents = {0:0.},{}
        queue = [(math.hypot(goal[0]-start[0],goal[1]-start[1]),next(serial),0.,0)]
        failed = []
        while queue and time.monotonic()<deadline:
            check_cancelled()
            _,_,cost,index = heapq.heappop(queue)
            if cost!=costs.get(index):
                continue
            if index==1:
                parts = []
                current = index
                while current!=0:
                    previous,route = parents[current]
                    parts.append(route)
                    current = previous
                rows = [tuple(rear_start)+(0.,self.base)]
                for route in reversed(parts):
                    rows.extend(route[1:])
                return self.validate(rows,rear_start,rear_goal)
            for child in neighbors[index]:
                if time.monotonic()>=deadline:
                    break
                cache_key = (index,child)
                if cache_key not in self.edges:
                    dist_ij = math.hypot(nodes[index][0]-nodes[child][0],nodes[index][1]-nodes[child][1])
                    ep_edge = (index == 0 or child == 1)
                    edge_route = analytic(nodes[index],nodes[child],bases[index],self.wheelbase,self.steer,self.free,reverse=False,max_length=dist_ij+10.)
                    if not edge_route and ep_edge and dist_ij <= 16.:
                        edge_route = analytic(nodes[index],nodes[child],bases[index],self.wheelbase,self.steer,self.free,reverse=True,max_length=dist_ij+12.)
                    self.edges[cache_key] = edge_route
                route = self.edges[cache_key]
                traffic_cost=self.traffic_rules.route_cost(route,self.offset) if route and self.traffic_rules else 0.
                if not math.isfinite(traffic_cost):
                    continue
                if not route:
                    if index==0 or child==1:
                        failed.append((index,child))
                    continue
                directions = gears(route)
                reverse_fraction = sum(d<0 for d in directions)/len(directions)
                new_cost = cost+_length(route)*(1.+.35*reverse_fraction)+.5*sum(a!=b for a,b in zip(directions,directions[1:]))+traffic_cost
                if new_cost<costs.get(child,math.inf):
                    costs[child] = new_cost
                    parents[child] = index,route
                    heuristic = math.hypot(nodes[child][0]-rear_goal[0],nodes[child][1]-rear_goal[1])
                    heapq.heappush(queue,(new_cost+heuristic,next(serial),new_cost,child))
        # A heading-mismatched endpoint can sit between all roadmap headings.
        # Search only its local connection, then reuse the validated lane graph.
        if endpoint_edges is None:
            additions = {}
            for source,target in ((0,None),(None,1)):
                pose = rear_start if source==0 else rear_goal
                choices = sorted((math.hypot(q[0]-pose[0],q[1]-pose[1])+.03*abs(angle(q[2]-pose[2])),i) for i,q in enumerate(nodes[2:],2) if math.hypot(q[0]-pose[0],q[1]-pose[1])<18.)
                found_ep = False
                for _,other in choices[:6]:
                    i,j = (0,other) if source==0 else (other,1)
                    if self.edges.get((i,j)):
                        found_ep = True
                        break
                    route = analytic(nodes[i],nodes[j],bases[i],self.wheelbase,self.steer,self.free,reverse=True,max_length=math.hypot(nodes[i][0]-nodes[j][0],nodes[i][1]-nodes[j][1])+14.)
                    if route and (self.traffic_rules is None or math.isfinite(self.traffic_rules.route_cost(route,self.offset))):
                        additions[i,j] = route
                        found_ep = True
                        break
                if not found_ep:
                    for _,other in choices[:4]:
                        i,j = (0,other) if source==0 else (other,1)
                        route = hybrid(nodes[i],nodes[j],bases[i],self.wheelbase,self.steer,self.free,time.monotonic()+1.6)
                        if route and (self.traffic_rules is None or math.isfinite(self.traffic_rules.route_cost(route,self.offset))):
                            additions[i,j] = route
                            break
            if additions:
                return self.plan(start,goal,time_budget=max(4.,min(8.,time_budget/2.)),endpoint_edges=additions)
        local_deadline = max(deadline,time.monotonic()+4.5)
        def acceptable(candidate):
            try:
                self.validate(candidate,rear_start,rear_goal)
                return True
            except ValueError:
                return False
        route = hybrid(rear_start,rear_goal,self.base,self.wheelbase,self.steer,self.free,local_deadline,validate_candidate=acceptable)
        if route:
            return self.validate(route,rear_start,rear_goal)
        raise ValueError('在规划预算内未找到满足整车边界的换道/倒车路线')

    def resolve_pose(self,pose,maximum=None,align_heading=False):
        """Keep feasible poses or move a blocked target to the nearest full-body free pose."""
        def feasible(candidate):
            return self.exact(*candidate) and self.free(*rear_pose(candidate,self.offset))

        def launchable(candidate):
            if not feasible(candidate):
                return False
            # Verify the vehicle can roll forward 0.45 m (straight or gentle left/right arc)
            # without immediately clipping a curved road boundary.
            x0, y0, yaw0 = candidate
            rad0 = math.radians(yaw0)
            k_max = math.tan(math.radians(min(self.steer, 25.0))) / max(self.wheelbase, 0.5)
            for k in (0.0, 0.7 * k_max, -0.7 * k_max):
                ok = True
                for ds in (0.20, 0.45):
                    dyaw = math.degrees(k * ds)
                    mid = rad0 + 0.5 * k * ds
                    if not self.exact(x0 + ds * math.cos(mid), y0 + ds * math.sin(mid), angle(yaw0 + dyaw)):
                        ok = False
                        break
                if ok:
                    return True
            return False

        if launchable(pose):
            return pose
        # First try small inward lateral/radial shifts (<= 0.55 m map, ~3.5 cm physical)
        # keeping the measured heading intact so curb-grazing starts can steer smoothly inward.
        shift_dirs = [complex(math.cos(i * math.tau / 32), math.sin(i * math.tau / 32)) for i in range(32)]
        for shift in (0.10, 0.20, 0.30, 0.40, 0.55):
            cands = []
            for d in shift_dirs:
                cand = (pose[0] + shift * d.real, pose[1] + shift * d.imag, pose[2])
                if launchable(cand):
                    cands.append(cand)
            if cands:
                return min(cands, key=lambda item: math.hypot(item[0] - pose[0], item[1] - pose[1]))
        yaw_offsets = [0.]
        for degrees in range(5,181,5):
            yaw_offsets.extend((float(degrees),float(-degrees)))
        for offset in yaw_offsets:
            candidate=(pose[0],pose[1],angle(pose[2]+offset))
            if launchable(candidate):
                return candidate
        for offset in yaw_offsets:
            candidate=(pose[0],pose[1],angle(pose[2]+offset))
            if feasible(candidate):
                return candidate
        bounds=self.surface.context.bounds
        maximum=maximum if maximum is not None else math.hypot(bounds[2]-bounds[0],bounds[3]-bounds[1])
        directions = []
        for index in range(32):
            direction=complex(math.cos(index*math.tau/32),math.sin(index*math.tau/32))
            directions.append(direction)
        shift=.05
        while shift<=maximum:
            candidates=[]
            for direction in directions:
                candidate=(pose[0]+shift*direction.real,pose[1]+shift*direction.imag,pose[2])
                if feasible(candidate):candidates.append(candidate)
            if candidates:
                best=min(candidates,key=lambda item:math.hypot(item[0]-pose[0],item[1]-pose[1]))
                radius=math.hypot(best[0]-pose[0],best[1]-pose[1])
                for refined in (max(.01,radius-.05),max(.01,radius-.03),max(.01,radius-.01)):
                    for index in range(64):
                        direction=complex(math.cos(index*math.tau/64),math.sin(index*math.tau/64))
                        candidate=(pose[0]+refined*direction.real,pose[1]+refined*direction.imag,pose[2])
                        if feasible(candidate):return candidate
                return best
            shift+=.05
        if align_heading:
            location=self.base.transform.location
            query=type(location)(x=pose[0],y=pose[1],z=location.z)
            nearest=self.map.get_waypoint(query)
            if nearest:
                from collections import deque
                pending=deque([(nearest,0.)]);visited=set();best=None
                while pending and len(visited)<2000:
                    waypoint,travelled=pending.popleft()
                    key=waypoint.road_id,waypoint.lane_id,round(waypoint.s,2)
                    if key in visited:continue
                    visited.add(key);point=waypoint.transform.location
                    distance=math.hypot(point.x-pose[0],point.y-pose[1])
                    if distance<=maximum and str(waypoint.lane_type).split('.')[-1]=='Driving':
                        for yaw in (waypoint.transform.rotation.yaw,waypoint.transform.rotation.yaw+180.):
                            candidate=(point.x,point.y,angle(yaw))
                            if feasible(candidate) and (best is None or distance<best[0]):best=(distance,candidate)
                    if travelled>maximum+1.:continue
                    for neighbor in waypoint.next(.5)+waypoint.previous(.5):
                        next_key=neighbor.road_id,neighbor.lane_id,round(neighbor.s,2)
                        next_distance=travelled+math.hypot(neighbor.transform.location.x-point.x,neighbor.transform.location.y-point.y)
                        if next_key not in visited and next_distance<=maximum+1.:pending.append((neighbor,next_distance))
                if best:return best[1]
        raise ValueError('所选位姿无法容纳完整车身，请调整道路内位置或航向')
