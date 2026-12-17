"""Persist only validated global geometry, never live traffic or control state."""
import hashlib
import json
import math
import os
import time

try:
    from backend.maneuver_route import analytic, angle, center_pose, gears, rear_pose
    from backend.planning_cancel import check_cancelled
except ModuleNotFoundError:
    from maneuver_route import analytic, angle, center_pose, gears, rear_pose
    from planning_cancel import check_cancelled


def bucket(root, key):
    profile = key[:2] + key[4:]
    return root/'global-legs-v2'/hashlib.sha256(repr(profile).encode()).hexdigest()


def store(folder, start, goal, rows):
    try:
        folder.mkdir(parents=True, exist_ok=True)
        name = '_'.join('%.5f' % v for v in (*start, *goal))
        temp = folder/(name+'.%d.tmp' % os.getpid())
        temp.write_text(json.dumps([r[:4] for r in rows], allow_nan=False))
        temp.replace(folder/(name+'.json'))
        for stale in sorted(folder.glob('*.json'), key=lambda p:p.stat().st_mtime, reverse=True)[64:]:
            stale.unlink()
    except (OSError, ValueError):
        pass


def reuse(folder, road, start, goal):
    candidates = []
    for path in folder.glob('*.json'):
        try:
            values = tuple(map(float, path.stem.split('_')))
            if len(values)!=6:
                continue
            distances = [math.hypot(p[0]-v[0],p[1]-v[1]) for p,v in ((start,values),(goal,values[3:]))]
            heading = max(abs(angle(start[2]-values[2])), abs(angle(goal[2]-values[5])))
            if max(distances)<=3. and heading<=12.:
                candidates.append((sum(distances)+.1*heading,path))
        except ValueError:
            continue
    deadline = time.monotonic()+.35
    source, target = rear_pose(start,road.offset), rear_pose(goal,road.offset)
    for _,path in sorted(candidates)[:3]:
        check_cancelled()
        if time.monotonic()>deadline:
            break
        try:
            rows = [tuple(r)+(road.base,) for r in json.loads(path.read_text())]
            if len(rows)<2 or any(len(r)!=5 or not all(map(math.isfinite,r[:4])) for r in rows):
                continue
            adjusted = False
            for front,pose in ((True,source),(False,target)):
                endpoint = rows[0 if front else -1]
                if math.hypot(endpoint[0]-pose[0],endpoint[1]-pose[1])<1e-5 and abs(angle(endpoint[2]-pose[2]))<1e-4:
                    continue
                adjusted = True
                travel = 0.
                for i in range(1,len(rows)//2):
                    j = i if front else len(rows)-1-i
                    prev = rows[j-1 if front else j+1]
                    travel += math.hypot(prev[0]-rows[j][0],prev[1]-rows[j][1])
                    if travel<8. or abs(rows[j][3])>.035:
                        continue
                    a,b = (pose,rows[j][:3]) if front else (rows[j][:3],pose)
                    link = analytic(a,b,road.base,road.wheelbase,road.steer,road.free,False,travel+4.)
                    if not link:
                        raise ValueError('connector')
                    rows = link[:-1]+rows[j:] if front else rows[:j]+link
                    break
                else:
                    raise ValueError('short leg')
            validated = road.validate(rows,source,target)
            if adjusted:
                return (*validated,False,'cached_splice',goal)
            # Dense interpolation is for collision checks only. Preserve the original control samples.
            centers = [tuple(center_pose(row,road.offset)) + row[3:] for row in rows]
            return centers,rows,False,'cached_leg',goal
        except (OSError,ValueError,TypeError,IndexError):
            continue


def parking_entry(road, start, goal):
    source,target = rear_pose(start,road.offset),rear_pose(goal,road.offset)
    axis = complex(math.cos(math.radians(goal[2])),math.sin(math.radians(goal[2])))
    delta = (complex(*source[:2])-complex(*target[:2]))*axis.conjugate()
    if .2<delta.real<2.5*road.length and abs(delta.imag)<road.width:
        link = analytic(source,target,road.base,road.wheelbase,road.steer,road.free,True,2.8*road.length)
        if link and all(d<0 for d in gears(link)):
            return road.validate(link,source,target)
    for factor in (1.2,.85,1.6):
        check_cancelled()
        lead = complex(*target[:2])+factor*road.length*axis
        staging = (lead.real,lead.imag,goal[2])
        if not road.free(*staging):
            continue
        back = analytic(staging,target,road.base,road.wheelbase,road.steer,road.free,True,2*road.length)
        if not back or any(d>0 for d in gears(back)):
            continue
        approach = analytic(source,staging,road.base,road.wheelbase,road.steer,road.free,False)
        if approach:
            return road.validate(approach[:-1]+back,source,target)
