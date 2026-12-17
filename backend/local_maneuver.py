"""Local lane borrowing with full-body collision checks and ordered goal preservation."""
import math
from copy import copy
from bisect import bisect_left

from shapely.affinity import translate
from shapely.ops import unary_union
from shapely.prepared import prep

try:
    from backend.navigation_limits import lateral_borrow_phases
    from backend.conflict_decision import stations
    from backend.lane_route import _angle, _pose, _rear_pose, _sample_quintic_profile, _validate
    from backend.hybrid_astar import forward_connections
    from backend.maneuver_route import gears
    from backend.planning_map import body_polygon
except ModuleNotFoundError:
    from navigation_limits import lateral_borrow_phases
    from conflict_decision import stations
    from lane_route import _angle, _pose, _rear_pose, _sample_quintic_profile, _validate
    from hybrid_astar import forward_connections
    from maneuver_route import gears
    from planning_map import body_polygon


def straight_anchor(rows, index, limit, start, heading, lane_width):
    axis = complex(math.cos(math.radians(heading)), math.sin(math.radians(heading)))
    origin = complex(*start[:2])
    anchor = None
    for cursor in range(index, min(limit, len(rows)-1)+1):
        row = rows[cursor]
        delta = (complex(*row[:2])-origin)*axis.conjugate()
        if delta.real<-.5:
            continue
        if abs(_angle(row[2]-heading))>12. or abs(delta.imag)>min(1.1,lane_width*.25) or delta.real>65.:
            break
        if delta.real>=10.:
            anchor=cursor
    return anchor


def join_detour(centers, directions, original, original_gears, checkpoints, anchor, checkpoint_tolerance=.02):
    if not centers or len(centers)!=len(directions) or not 0<=anchor<len(original):
        raise ValueError('实时变道不得跳过当前目标点')
    end, join = centers[-1], original[anchor]
    if math.hypot(end[0]-join[0],end[1]-join[1])>.02 or abs(_angle(end[2]-join[2]))>1.:
        raise ValueError('实时变道未能接回原路线')
    end_index=len(centers)-1
    joined_checkpoints=[]
    for checkpoint in checkpoints:
        if checkpoint<anchor:
            nearest=min(range(len(centers)),key=lambda index:math.hypot(centers[index][0]-original[checkpoint][0],centers[index][1]-original[checkpoint][1]))
            if math.hypot(centers[nearest][0]-original[checkpoint][0],centers[nearest][1]-original[checkpoint][1])>checkpoint_tolerance:
                raise ValueError('实时变道未能经过当前目标点')
            joined_checkpoints.append(nearest)
        else:
            joined_checkpoints.append(end_index+checkpoint-anchor)
    return centers[:-1]+original[anchor:], directions[:-1]+original_gears[anchor:], joined_checkpoints


def predicted_clearance(rows, traffic, width, length, speed, horizon=math.inf):
    """Compare predicted vehicle rectangles at matching times along a candidate path."""
    elapsed=0.
    v=max(.35,speed)
    bounds=[(poly,vx,vy,poly.bounds) for poly,vx,vy in traffic]
    radius=math.hypot(width,length)*.5
    for index,row in enumerate(rows):
        if index:
            previous=rows[index-1]
            elapsed+=math.hypot(row[0]-previous[0],row[1]-previous[1])/v
        if elapsed>horizon:
            break
        if index%2 and index<len(rows)-1:
            continue
        ego=body_polygon(*row[:3],width,length)
        for polygon,vx,vy,(left,bottom,right,top) in bounds:
            uncertainty=min(.4,elapsed*.12)
            x,y=row[0]-vx*elapsed,row[1]-vy*elapsed
            if x<left-radius-abs(vx)*uncertainty or x>right+radius+abs(vx)*uncertainty or y<bottom-radius-abs(vy)*uncertainty or y>top+radius+abs(vy)*uncertainty:
                continue
            for dt in (max(0.,elapsed-uncertainty),elapsed,elapsed+uncertainty):
                if ego.intersects(translate(polygon,xoff=vx*dt,yoff=vy*dt)):
                    return False
    return True


def oncoming_threat(ego, observed, axis, max_range=42., max_ttc=10.):
    relative=(complex(observed['x']-ego['x'],observed['y']-ego['y']))*axis.conjugate()
    velocity=complex(observed['vx'],observed['vy'])*axis.conjugate()
    if velocity.real >= -.25:
        if abs(velocity) > .10:
            return None
        if 'yaw' in observed and math.cos(observed['yaw'])*axis.real+math.sin(observed['yaw'])*axis.imag > .5:
            return None
    if relative.real<=0. or relative.real>max_range:
        return None
    closing=max(.7,ego['v'])-velocity.real
    bumper_gap=max(0.,relative.real-(ego['length']+observed['length'])/2.)
    time_to_contact=bumper_gap/closing
    side_gap=abs(relative.imag+velocity.imag*time_to_contact)
    if time_to_contact<=max_ttc and side_gap<(ego['width']+observed['width'])/2.+.45:
        return time_to_contact
    return None


def parked_contact(rows, polygon, width, length):
    """Find the affected interval on the actual route, including bends."""
    hits=[]
    for index,row in enumerate(rows):
        if polygon.intersects(body_polygon(*row[:3],width,length)):
            hits.append(index)
    return (hits[0],hits[-1]) if hits else None


def parked_detour(ctx, rows, contact, traffic, speed, departure_buffer=19.):
    """Try a forward-only connection around a stationary footprint and rejoin after it."""
    width,length=ctx['width'],ctx['length']
    distance=stations(rows)
    first,last=contact
    source_index=bisect_left(distance,max(0.,distance[first]-departure_buffer))
    start=rows[source_index][:3]
    rear_start=_rear_pose(start,ctx['rear_offset'])
    axis=complex(math.cos(math.radians(start[2])),math.sin(math.radians(start[2])))
    stationary=[polygon for polygon,vx,vy in traffic if math.hypot(vx,vy)<.12]
    roadmap=copy(ctx['roadmap'])
    surface=roadmap.surface.context.difference(unary_union(stationary))
    roadmap.surface=prep(surface)
    roadmap.traffic_rules=copy(roadmap.traffic_rules)
    if roadmap.traffic_rules is not None:
        roadmap.traffic_rules.cache={}
    can_fit=lambda row:roadmap.surface.covers(body_polygon(*row[:3],width,length))
    candidates=sorted({min(len(rows)-1,bisect_left(distance,distance[last]+extra)) for extra in (2.,4.,6.,9.)})
    for anchor in candidates:
        if anchor<=last or not can_fit(rows[anchor]):
            continue
        goal=rows[anchor][:3]
        if roadmap.traffic_rules is not None:
            roadmap.traffic_rules.start,roadmap.traffic_rules.goal=start,goal
        rear_goal=_rear_pose(goal,ctx['rear_offset'])
        connectors=forward_connections(rear_start,rear_goal,roadmap.wheelbase,roadmap.steer,is_free=roadmap.free,spacing=.10)
        for connector in connectors:
            try:
                rear=[tuple(row[:4])+(roadmap.base,) for row in connector]
                centers,rear=roadmap.validate(rear,rear_start,rear_goal)
            except ValueError:
                continue
            if not any((complex(row[0]-start[0],row[1]-start[1])*axis.conjugate()).imag<-.75 for row in centers):
                continue
            if predicted_clearance(centers,traffic,width,length,speed):
                path=rows[:source_index]+centers
                offsets=[]
                for row in centers:
                    nearest=min(range(source_index,anchor+1),key=lambda index:math.hypot(rows[index][0]-row[0],rows[index][1]-row[1]))
                    reference=rows[nearest]
                    dx,dy=row[0]-reference[0],row[1]-reference[1]
                    offsets.append(-dx*math.sin(math.radians(reference[2]))+dy*math.cos(math.radians(reference[2])))
                local_phases=lateral_borrow_phases(offsets)
                phases=tuple(source_index+phase for phase in local_phases) if local_phases else None
                if phases is None or abs(_angle(centers[local_phases[3]][2]-goal[2]))>=12.:
                    continue
                return path, [1]*source_index+gears(rear), anchor, source_index, phases
    return None


def oncoming_detour(ctx, start, goal, lane, traffic, speed):
    """Try a left lane change, hold the adjacent lane and return to the original route."""
    heading=_pose(lane)[2]
    reverse=abs(_angle(start[2]-heading))>90.
    if reverse:
        heading=_angle(heading+180.)
    if abs(_angle(start[2]-heading))>20. or abs(_angle(goal[2]-heading))>15.:
        return None
    direction=complex(math.cos(math.radians(heading)),math.sin(math.radians(heading)))
    origin=complex(*_pose(lane)[:2])
    adjacent=lane.get_right_lane() if reverse else lane.get_left_lane()
    lateral=None
    if adjacent is not None and str(adjacent.lane_type).split('.')[-1]=='Driving':
        if min(abs(_angle(_pose(adjacent)[2]-heading)),abs(_angle(_pose(adjacent)[2]-heading+180.)))<=20.:
            lateral=((complex(*_pose(adjacent)[:2])-origin)*direction.conjugate()).imag
    if lateral is None or lateral>=-1.:
        # Across junction segments (where OpenDRIVE omits adjacent lane links), probe the
        # parallel left corridor using lane width and let full-body surface validation verify it.
        lateral=-max(3.8,float(getattr(lane,'lane_width',4.2) or 4.2))
    offset=ctx['rear_offset']
    source=(complex(*_rear_pose(start,offset)[:2])-origin)*direction.conjugate()
    target=(complex(*_rear_pose(goal,offset)[:2])-origin)*direction.conjugate()
    start_slope=math.tan(math.radians(_angle(start[2]-heading)))
    goal_slope=math.tan(math.radians(_angle(goal[2]-heading)))
    available=target.real-source.real
    # Try compact and delayed departures as well as tight lateral shifts when road space is tight.
    lat_choices=(lateral,max(lateral,-3.8)) if lateral<-3.9 else (lateral,)
    for lat in lat_choices:
        for depart in (0.,2.5,5.0):
            rem=available-depart
            if rem<18.:
                continue
            for span in (14.,13.,12.,11.2,10.5,9.5):
                if 2*span+0.5>rem:
                    continue
                if depart>0.5:
                    knots=[(source.real,source.imag,start_slope),(source.real+depart,0.,0.),(source.real+depart+span,lat,0.),(target.real-span,lat,0.),(target.real,target.imag,goal_slope)]
                else:
                    knots=[(source.real,source.imag,start_slope),(source.real+span,lat,0.),(target.real-span,lat,0.),(target.real,target.imag,goal_slope)]
                rear=_sample_quintic_profile(knots,origin,direction,heading,lane)
                try:
                    centers,rear=_validate(rear,start,goal,ctx['wheelbase'],ctx['planning_steer'],ctx['width'],ctx['length'],offset,ctx['locate_driving'],ctx['roadmap'].exact)
                except ValueError:
                    continue
                if all(predicted_clearance(centers,traffic,ctx['width'],ctx['length'],estimate) for estimate in (speed*.75,speed,speed*1.15)):
                    return centers,rear
    return None
