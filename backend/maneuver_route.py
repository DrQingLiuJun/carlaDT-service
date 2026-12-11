"""Vehicle-footprint roadmap with lane-centred travel and forward/reverse connectors."""
import heapq
import hashlib
import itertools
import json
import math
import time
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
        for raw in forward_connections(a,b,wheelbase,steer,is_free=check,spacing=.12):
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


def hybrid(start,goal,base,wheelbase,steer,free,deadline,heuristic=None):
    """Exact bicycle lattice, analytic forward/reverse goal links, and cusp stops."""
    limit = math.tan(math.radians(steer))/wheelbase
    def key(node):
        return round(node[0]/.18),round(node[1]/.18),round(angle(node[2])/4.),node[3]
    def estimate(node):
        distance = math.hypot(goal[0]-node[0],goal[1]-node[1])
        if heuristic:
            distance = max(distance,heuristic(node[0],node[1]))
        return distance+.03*abs(angle(goal[2]-node[2]))
    serial = itertools.count()
    source = tuple(start)+(1,)
    queue = [(estimate(source),next(serial),0.,source,None,None)]
    best = {key(source):0.}
    parents = {}
    expansions = 0
    while queue and time.monotonic()<deadline:
        _,_,cost,node,parent,edge = heapq.heappop(queue)
        k = key(node)
        if cost>best.get(k,math.inf)+1e-8 or k in parents:
            continue
        parents[k] = parent,edge,node
        expansions += 1
        distance = math.hypot(goal[0]-node[0],goal[1]-node[1])
        if expansions%30==1 and distance<12.:
            tail = analytic(node[:3],goal,base,wheelbase,steer,free,max_length=distance+8.)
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
                return result
        for direction in (1,-1):
            for fraction in (-1.,-.5,0.,.5,1.):
                curvature = limit*fraction
                step = .45 if distance>2. else .25
                x,y,yaw = node[0],node[1],math.radians(node[2])
                segment = []
                count = math.ceil(step/.12)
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
                    segment.append((x,y,math.degrees(yaw),curvature,base))
                if len(segment)!=count:
                    continue
                child = x,y,math.degrees(yaw),direction
                ck = key(child)
                new_cost = cost+step*(1. if direction>0 else 1.35)+(.8 if direction!=node[3] else 0.)+.05*step*abs(fraction)
                if new_cost<best.get(ck,math.inf):
                    best[ck] = new_cost
                    heapq.heappush(queue,(new_cost+1.15*estimate(child),next(serial),new_cost,child,k,segment))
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
        self.nodes,self.waypoints = [],[]
        for wp in road_map.generate_waypoints(3.):
            if str(wp.lane_type).split('.')[-1]!='Driving':
                continue
            location = wp.transform.location
            for reverse_heading in (0.,180.):
                center = location.x,location.y,wp.transform.rotation.yaw+reverse_heading
                if self.footprint(*center) and self.free(*rear_pose(center,offset)):
                    self.nodes.append(rear_pose(center,offset))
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
        neighbors = {}
        for index,p in enumerate(nodes):
            nearby = [(math.hypot(q[0]-p[0],q[1]-p[1]),j) for j,q in enumerate(nodes) if j!=index]
            nearby = [row for row in nearby if row[0] <= (20. if index==0 else 15.)]
            nearby.sort()
            neighbors[index] = [j for _,j in nearby if j==1 or abs(angle(nodes[j][2]-p[2]))<100.][:(30 if index==0 else 14)]
            neighbors[index] = list(dict.fromkeys(neighbors[index]+[j for i,j in self.edges if i==index]))
            if index!=1 and math.hypot(p[0]-rear_goal[0],p[1]-rear_goal[1])<=18.:
                neighbors[index].insert(0,1)
        serial = itertools.count()
        costs,parents = {0:0.},{}
        queue = [(math.hypot(goal[0]-start[0],goal[1]-start[1]),next(serial),0.,0)]
        failed = []
        while queue and time.monotonic()<deadline:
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
                    self.edges[cache_key] = analytic(nodes[index],nodes[child],bases[index],self.wheelbase,self.steer,self.free,max_length=math.hypot(nodes[index][0]-nodes[child][0],nodes[index][1]-nodes[child][1])+10.)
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
                choices = sorted((math.hypot(q[0]-pose[0],q[1]-pose[1])+.03*abs(angle(q[2]-pose[2])),i) for i,q in enumerate(nodes[2:],2) if math.hypot(q[0]-pose[0],q[1]-pose[1])<14.)
                for _,other in choices[:4]:
                    i,j = (0,other) if source==0 else (other,1)
                    if self.edges.get((i,j)):
                        break
                    route = hybrid(nodes[i],nodes[j],bases[i],self.wheelbase,self.steer,self.free,time.monotonic()+3.)
                    if route:
                        additions[i,j] = route
                        break
            if additions:
                return self.plan(start,goal,time_budget=max(5.,time_budget/2.),endpoint_edges=additions)
        local_deadline = max(deadline,time.monotonic()+6.)
        route = hybrid(rear_start,rear_goal,self.base,self.wheelbase,self.steer,self.free,local_deadline)
        if route:
            return self.validate(route,rear_start,rear_goal)
        raise ValueError('在规划预算内未找到满足整车边界的换道/倒车路线')

    def resolve_pose(self,pose,maximum=1.5,align_heading=False):
        """Keep feasible poses; optionally snap an infeasible goal to a safe lane pose."""
        def feasible(candidate):
            return self.exact(*candidate) and self.free(*rear_pose(candidate,self.offset))

        if feasible(pose):
            return pose
        location = self.base.transform.location
        query = type(location)(x=pose[0],y=pose[1],z=location.z)
        nearest = self.map.get_waypoint(query)
        directions = []
        if nearest:
            delta = complex(nearest.transform.location.x-pose[0],nearest.transform.location.y-pose[1])
            if abs(delta)>1e-5:
                directions.append(delta/abs(delta))
        directions.extend(complex(math.cos(i*math.pi/12),math.sin(i*math.pi/12)) for i in range(24))
        for shift in (.04,.08,.12,.2,.3,.45,.6,.8,1.,1.25,maximum):
            for direction in directions:
                candidate = pose[0]+shift*direction.real,pose[1]+shift*direction.imag,pose[2]
                if feasible(candidate):
                    return candidate
        if align_heading and nearest:
            from collections import deque
            pending = deque([(nearest,0.)])
            visited,best = set(),None
            while pending and len(visited)<256:
                waypoint,travelled = pending.popleft()
                key = waypoint.road_id,waypoint.lane_id,round(waypoint.s,2)
                if key in visited:
                    continue
                visited.add(key)
                point = waypoint.transform.location
                distance = math.hypot(point.x-pose[0],point.y-pose[1])
                if distance<=maximum and str(waypoint.lane_type).split('.')[-1]=='Driving':
                    for yaw in (waypoint.transform.rotation.yaw,waypoint.transform.rotation.yaw+180.):
                        candidate = point.x,point.y,angle(yaw)
                        heading_delta = abs(angle(candidate[2]-pose[2]))
                        if heading_delta<=90. and feasible(candidate):
                            score = distance+.01*heading_delta
                            if best is None or score<best[0]:
                                best = score,candidate
                if travelled>maximum+.3:
                    continue
                for neighbor in waypoint.next(.2)+waypoint.previous(.2):
                    next_key = neighbor.road_id,neighbor.lane_id,round(neighbor.s,2)
                    next_distance = travelled+math.hypot(neighbor.transform.location.x-point.x,neighbor.transform.location.y-point.y)
                    if next_key not in visited and next_distance<=maximum+.5:
                        pending.append((neighbor,next_distance))
            if best:
                return best[1]
        raise ValueError('所选位姿无法容纳完整车身，请调整道路内位置或航向')
