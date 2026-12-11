"""Lane direction constraints and centreline preference on the editable map."""
import json
import math
from pathlib import Path


def angle(value):
    return (value+180.)%360.-180.


def load_rules(root):
    path=Path(root)/'config/traffic_rules.json'
    return json.loads(path.read_text()) if path.exists() else {}


def inside_polygon(x,y,points):
    inside=False
    for a,b in zip(points,points[1:]+points[:1]):
        if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
            inside=not inside
    return inside


class LaneRules:
    def __init__(self,road_map,base,settings,start,goal):
        self.map,self.base,self.settings=road_map,base,settings
        self.start,self.goal=start,goal
        name=road_map.name.rsplit('/',1)[-1]
        self.bidirectional=settings.get('bidirectional_regions',[]) if name==settings.get('map_name') else []
        self.cache={}

    def reference(self,x,y):
        if any(inside_polygon(x,y,polygon) for polygon in self.bidirectional):
            return None
        key=round(x,2),round(y,2)
        if key in self.cache:
            return self.cache[key]
        location=self.base.transform.location
        query=type(location)(x=x,y=y,z=location.z)
        waypoint=self.map.get_waypoint(query,project_to_road=False)
        if waypoint is None:
            nearest=self.map.get_waypoint(query)
            if nearest:
                p=nearest.transform.location
                if math.hypot(p.x-x,p.y-y)<=max(0.,nearest.lane_width/2.)+.15:
                    waypoint=nearest
        if waypoint is None or str(waypoint.lane_type).split('.')[-1]!='Driving' or waypoint.lane_width<.5:
            self.cache[key]=None
            return None
        p=waypoint.transform.location
        heading=math.radians(waypoint.transform.rotation.yaw)
        lateral=abs(-(x-p.x)*math.sin(heading)+(y-p.y)*math.cos(heading))
        result=dict(yaw=waypoint.transform.rotation.yaw,lateral=lateral,waypoint=waypoint)
        self.cache[key]=result
        return result

    def endpoint_maneuver(self,x,y):
        radius=self.settings.get('endpoint_maneuver_radius',1.2)
        return any(math.hypot(x-pose[0],y-pose[1])<radius for pose in (self.start,self.goal))

    def allows_heading(self,x,y,yaw):
        if self.endpoint_maneuver(x,y):
            return True
        reference=self.reference(x,y)
        if reference is None:
            if any(inside_polygon(x,y,polygon) for polygon in self.bidirectional):
                return True
            return any(self.reference(*pose[:2]) is None and math.hypot(x-pose[0],y-pose[1])<=self.settings.get('endpoint_connector_radius',14.) for pose in (self.start,self.goal))
        return abs(angle(yaw-reference['yaw']))<=self.settings.get('lane_heading_tolerance_deg',100.)

    def transition_allowed(self,previous,current):
        a,b=previous['waypoint'],current['waypoint']
        if a.road_id!=b.road_id or a.lane_id==b.lane_id or a.is_junction or b.is_junction:
            return True
        if abs(angle(previous['yaw']-current['yaw']))>45.:
            return False
        for side,name in (('get_left_lane','left_lane_marking'),('get_right_lane','right_lane_marking')):
            neighbor=getattr(a,side)()
            if neighbor and neighbor.lane_id==b.lane_id:
                marking=getattr(a,name,None)
                kind=str(marking.type).split('.')[-1] if marking else 'NONE'
                return 'Solid' not in kind
        return True

    def analyze(self,rows,offset=0.):
        wrong,off_center,changes=0.,0.,0
        previous_reference=None
        for a,b in zip(rows,rows[1:]):
            ds=math.hypot(b[0]-a[0],b[1]-a[1])
            if ds<1e-6:
                continue
            yaw=a[2]+angle(b[2]-a[2])/2.
            x=(a[0]+b[0])/2.+offset*math.cos(math.radians(yaw))
            y=(a[1]+b[1])/2.+offset*math.sin(math.radians(yaw))
            reference=self.reference(x,y)
            if reference is None or self.endpoint_maneuver(x,y):
                previous_reference=None
                continue
            movement=math.degrees(math.atan2(b[1]-a[1],b[0]-a[0]))
            if abs(angle(movement-reference['yaw']))>self.settings.get('lane_heading_tolerance_deg',100.):
                wrong+=ds
            off_center+=ds*min(4.,reference['lateral']**2)
            if previous_reference:
                previous=previous_reference['waypoint']
                current=reference['waypoint']
                if previous.road_id==current.road_id and previous.lane_id!=current.lane_id:
                    changes+=1
                    if not self.transition_allowed(previous_reference,reference):
                        wrong+=ds
            previous_reference=reference
        return dict(wrong_way_distance=wrong,centerline_cost=off_center,lane_changes=changes)

    def route_cost(self,rows,offset=0.):
        audit=self.analyze(rows,offset)
        if audit['wrong_way_distance']>.05:
            return math.inf
        return self.settings.get('centerline_weight',1.5)*audit['centerline_cost']+self.settings.get('lane_change_penalty',12.)*audit['lane_changes']

    def validate(self,rows,offset=0.):
        audit=self.analyze(rows,offset)
        if audit['wrong_way_distance']>.05:
            raise ValueError('候选轨迹在单向车道逆行或跨越实线，已拒绝该路线')
        return audit
