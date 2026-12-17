"""Forward-only roundabout links with linear curvature ramps at every tangent."""
import math

try:
    from backend.maneuver_route import rear_pose, angle
    from backend.lane_route import _sample_quintic_profile
    from backend.planning_cancel import check_cancelled
except ModuleNotFoundError:
    from maneuver_route import rear_pose, angle
    from lane_route import _sample_quintic_profile
    from planning_cancel import check_cancelled


def arc(begin, end, radius, ramp):
    length = (begin-end)*radius+ramp
    n = math.ceil(length/.055)
    step = length/n
    def theta(s):
        if s<ramp:
            return begin-s*s/(2*ramp*radius)
        if length-s<ramp:
            return end+(length-s)**2/(2*ramp*radius)
        return begin-(s-ramp/2)/radius
    point = 0j
    rows = []
    for i in range(1,n+1):
        s = i*step
        mid = theta(s-step/2)
        point += step*complex(math.cos(mid),math.sin(mid))
        rows.append((point,theta(s),-max(0.,min(1.,s/ramp,(length-s)/ramp))/radius))
    return rows


def island_link(road, start, goal):
    if road.map.name.split('/')[-1]!='HAUT_Map' or not (37<=start[0]<=49 and -14<start[1]<-7 and 51<goal[0]<61 and -5<goal[1]<6):
        return None
    if abs(angle(start[2]-180))>18 or abs(angle(goal[2]+90))>15:
        return None
    a,b=rear_pose(start,road.offset),rear_pose(goal,road.offset)
    origin,target=complex(*a[:2]),complex(*b[:2])
    headings=[math.radians(180+angle(a[2]-180)),math.pi/2,0.,math.radians(-90+angle(b[2]+90))]
    radius=road.wheelbase/math.tan(math.radians(road.steer))+.025
    forward=complex(math.cos(headings[-1]),math.sin(headings[-1]))
    for ramp,shift,back in ((1.5,0.,0.),(1.5,.48,6.),(1.,.65,7.),(.55,.85,8.)):
        arcs=[arc(u,v,radius,ramp) for u,v in zip(headings,headings[1:])]
        staging=target+forward*(back-shift*1j)
        residual=staging-origin-sum(part[-1][0] for part in arcs)
        for lane_x in (34.4,34.,33.6,33.2,32.9):
            check_cancelled()
            entry=(lane_x-origin.real-arcs[0][-1][0].real)/math.cos(headings[0])
            if entry<-.001:
                continue
            for exit_length in (back,back+.35,back+.7):
                lengths=[max(0.,entry),0.,0.,exit_length]
                middle=residual-sum(d*complex(math.cos(h),math.sin(h)) for d,h in zip(lengths,headings))
                if min(middle.real,middle.imag)<0:
                    continue
                lengths[1:3]=middle.imag,middle.real
                rows=[(*a,0.,road.base)]
                point=origin
                for j,(distance,h) in enumerate(zip(lengths,headings)):
                    n=math.ceil(distance/.055)
                    delta=distance*complex(math.cos(h),math.sin(h))
                    for i in range(1,n+1):
                        p=point+delta*i/n
                        rows.append((p.real,p.imag,math.degrees(h),0.,road.base))
                    point+=delta
                    if j<3:
                        rows.extend((point.real+p.real,point.imag+p.imag,math.degrees(yaw),k,road.base) for p,yaw,k in arcs[j])
                        point+=arcs[j][-1][0]
                if back:
                    tail=_sample_quintic_profile([(0.,0.,0.),(back,-shift,0.)],staging,-forward,b[2]+180.,road.base)
                    rows.extend((x,y,h-180.,-k,wp) for x,y,h,k,wp in tail[1:])
                if not all(road.free(*row[:3]) for row in rows[::8]):
                    continue
                try:
                    return road.validate(rows,a,b)
                except ValueError:
                    continue
    return None
