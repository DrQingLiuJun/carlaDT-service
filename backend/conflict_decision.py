"""Progress-based conflict windows for Rcar1; no wall-clock reservations."""
import itertools
import math
from bisect import bisect_left,bisect_right


def stations(rows):
    result=[0.]
    for a,b in zip(rows,rows[1:]):
        result.append(result[-1]+math.hypot(b[0]-a[0],b[1]-a[1]))
    return result


def rectangle(row,length,width,margin):
    yaw=math.radians(row[2])
    return row[0],row[1],math.cos(yaw),math.sin(yaw),length/2.+margin,width/2.+margin


def overlap(a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    for tx,ty in ((a[2],a[3]),(-a[3],a[2]),(b[2],b[3]),(-b[3],b[2])):
        ra=a[4]*abs(tx*a[2]+ty*a[3])+a[5]*abs(-tx*a[3]+ty*a[2])
        rb=b[4]*abs(tx*b[2]+ty*b[3])+b[5]*abs(-tx*b[3]+ty*b[2])
        if abs(dx*tx+dy*ty)>ra+rb:
            return False
    return True


def sampled_indices(rows,cumulative):
    indices=[0]
    for index in range(1,len(rows)-1):
        if cumulative[index]-cumulative[indices[-1]]>=.3:
            indices.append(index)
    if len(rows)>1:
        indices.append(len(rows)-1)
    return indices


def travel_heading(rows,index):
    a,b=rows[max(0,index-1)],rows[min(len(rows)-1,index+1)]
    return math.degrees(math.atan2(b[1]-a[1],b[0]-a[0])) if math.hypot(b[0]-a[0],b[1]-a[1])>1e-6 else rows[index][2]


def follows_heading(rows,index,yaw,tolerance):
    body=(rows[index][2]-yaw+180.)%360.-180.
    movement=(travel_heading(rows,index)-yaw+180.)%360.-180.
    return abs(body)<tolerance and abs(movement)<80.


class ConflictDecision:
    def __init__(self,trajectories,settings=None):
        self.settings=settings or {}
        self.trajectories={key:dict(value) for key,value in trajectories.items()}
        self.progress={key:0 for key in trajectories}
        self.zones=[]
        self.terminal_holds={}
        self.state=dict(state='cruise',waiting_for=None,reason='无侧向冲突',target_speed_kmh=0.)
        for value in self.trajectories.values():
            value['stations']=stations(value['rows'])
            value['indices']=sampled_indices(value['rows'],value['stations'])
        if 'ego' in trajectories:
            for other in trajectories:
                if other!='ego':
                    self.zones.extend(self.conflicts(other))
            own=self.trajectories['ego']
            for key,other in self.trajectories.items():
                if key=='ego' or other.get('stationary'):
                    continue
                if overlap(rectangle(own['rows'][-1],own['length'],own['width'],0.),rectangle(other['rows'][-1],other['length'],other['width'],0.)):
                    label={'obstacle-1':'Rcar2','obstacle-2':'Rcar3'}.get(key,key)
                    raise ValueError('Rcar1 与 '+label+' 的终点车身重叠，无法同时安全停车')
                margin=max(.2,self.settings.get('clearance',.8)/2.+.025)
                parked=rectangle(other['rows'][-1],other['length'],other['width'],margin)
                touched_indices=[i for i in own['indices'] if overlap(rectangle(own['rows'][i],own['length'],own['width'],margin),parked)]
                touched=[own['stations'][i] for i in touched_indices]
                encounters=[zone for zone in self.zones if zone['other']==key]
                if touched and encounters and max(touched)<own['stations'][-1]-.05:
                    zone=min(encounters,key=lambda item:item['ego_entry'])
                    release=min(own['stations'][-1]-.05,max(touched)+.25)
                    # A parked follower can be released once the leader has
                    # merged ahead; ordinary following protects their shared lane.
                    parking_yaw=other['rows'][-1][2]
                    heading_limit=self.settings.get('following_heading_deg',25.)
                    same_direction=follows_heading(other['rows'],len(other['rows'])-1,parking_yaw,heading_limit) and all(follows_heading(own['rows'],i,parking_yaw,heading_limit) for i in touched_indices)
                    merge_exit=max(item['ego_exit'] for item in encounters)+self.settings.get('merge_release_buffer',.3)
                    following=same_direction and merge_exit<release
                    self.terminal_holds[key]=dict(stop_station=max(0.,zone['other_entry']-self.settings.get('stop_buffer',.8)),release_station=min(release,merge_exit) if following else release,released=False,release_mode='merge_following' if following else 'parking_clearance')

    def conflicts(self,key):
        own,other=self.trajectories['ego'],self.trajectories[key]
        margin=max(.2,self.settings.get('clearance',.8)/2.+.025)
        own_boxes=[rectangle(own['rows'][i],own['length'],own['width'],margin) for i in own['indices']]
        other_boxes=[rectangle(other['rows'][i],other['length'],other['width'],margin) for i in other['indices']]
        cell_size=5.
        cells={}
        for j,body in enumerate(other_boxes):
            cells.setdefault((math.floor(body[0]/cell_size),math.floor(body[1]/cell_size)),[]).append(j)
        contacts=set()
        for i,body in enumerate(own_boxes):
            cx,cy=math.floor(body[0]/cell_size),math.floor(body[1]/cell_size)
            for dx,dy in itertools.product(range(-2,3),repeat=2):
                for j in cells.get((cx+dx,cy+dy),[]):
                    if overlap(body,other_boxes[j]):
                        own_row,other_row=own['rows'][own['indices'][i]],other['rows'][other['indices'][j]]
                        relative=(own_row[2]-other_row[2]+180.)%360.-180.
                        movement=(travel_heading(own['rows'],own['indices'][i])-travel_heading(other['rows'],other['indices'][j])+180.)%360.-180.
                        if not other.get('stationary') and max(abs(relative),abs(movement))<self.settings.get('following_heading_deg',25.):
                            continue
                        contacts.add((i,j))
        result=[]
        while contacts:
            pending=[contacts.pop()]
            component=list(pending)
            while pending:
                i,j=pending.pop()
                for di,dj in itertools.product((-1,0,1),repeat=2):
                    candidate=i+di,j+dj
                    if candidate in contacts:
                        contacts.remove(candidate)
                        pending.append(candidate)
                        component.append(candidate)
            ia=[own['indices'][i] for i,_ in component]
            ib=[other['indices'][j] for _,j in component]
            first_a,first_b=min(ia),min(ib)
            before_a=max(0,bisect_left(own['stations'],max(0.,own['stations'][first_a]-3.)))
            before_b=max(0,bisect_left(other['stations'],max(0.,other['stations'][first_b]-3.)))
            relative=(own['rows'][before_a][2]-other['rows'][before_b][2]+180.)%360.-180.
            movement=(travel_heading(own['rows'],before_a)-travel_heading(other['rows'],before_b)+180.)%360.-180.
            # Same-direction leaders stay under the existing following control.
            if max(abs(relative),abs(movement))<self.settings.get('following_heading_deg',25.) and not other.get('stationary'):
                continue
            result.append(dict(id=key+'-'+str(len(result)),other=key,ego_entry=max(0.,own['stations'][min(ia)]-.35),ego_exit=min(own['stations'][-1],own['stations'][max(ia)]+.35),other_entry=max(0.,other['stations'][min(ib)]-.35),other_exit=min(other['stations'][-1],other['stations'][max(ib)]+.35),confirmed=0.,committed=False))
        return sorted(result,key=lambda zone:zone['ego_entry'])

    def project(self,key,pose):
        rows=self.trajectories[key]['rows']
        previous=self.progress[key]
        index=min(range(max(0,previous-4),min(len(rows),previous+100)),key=lambda i:math.hypot(rows[i][0]-pose['x'],rows[i][1]-pose['y']))
        self.progress[key]=max(previous,index)
        return self.trajectories[key]['stations'][self.progress[key]]

    def ego_exit_time(self,start,end,speed,limit):
        own=self.trajectories['ego']
        cumulative=own['stations']
        index=max(0,bisect_right(cumulative,start)-1)
        elapsed=self.settings.get('startup_delay',2.2) if speed<.15 else 0.
        station=start
        acceleration=max(.1,self.settings.get('acceleration',.4))
        for i in range(index,min(len(own['rows'])-1,bisect_left(cumulative,end))+1):
            target=min(end,cumulative[min(i+1,len(cumulative)-1)])
            ds=max(0.,target-station)
            if ds<1e-8:
                continue
            curvature=abs(own['rows'][i][3]) if len(own['rows'][i])>3 else 0.
            cap=min(limit,math.sqrt(1.5/max(curvature,1e-6)))
            next_speed=min(cap,math.sqrt(max(0.,speed*speed+2.*acceleration*ds)))
            elapsed+=2.*ds/max(.05,speed+next_speed)
            speed=next_speed
            station=target
            if station>=end-1e-6:
                break
        return elapsed

    def refresh_ego_trajectory(self, rows, ignore_keys=(), start_index=0, splice=None):
        """Refresh ego's trajectory and recompute lateral conflict zones after online replanning."""
        if 'ego' not in self.trajectories or not rows:
            return
        own = self.trajectories['ego']
        old_stations=own['stations']
        own['rows'] = rows
        own['stations'] = stations(rows)
        if splice is not None:
            old_anchor,new_anchor=splice
            before,after=old_stations[old_anchor],own['stations'][new_anchor]
            for hold in self.terminal_holds.values():
                if not hold['released']:
                    hold['release_station']=after+max(0.,hold['release_station']-before)
        own['indices'] = sampled_indices(rows, own['stations'])
        self.progress['ego'] = min(max(0,start_index),len(rows)-1)
        ignore = set(ignore_keys or ())
        self.zones = []
        for other in self.trajectories:
            if other != 'ego' and other not in ignore:
                self.zones.extend(self.conflicts(other))

    def reservation_limit(self,key,poses):
        hold=self.terminal_holds.get(key)
        if hold is None or hold['released'] or key not in poses or 'ego' not in poses:
            return None
        if self.project('ego',poses['ego'])>=hold['release_station']:
            hold['released']=True
            return None
        remaining=hold['stop_station']-self.project(key,poses[key])
        return 0. if remaining<=.2 else 3.6*math.sqrt(2.*max(.1,self.settings.get('deceleration',.9))*max(0.,remaining-.08))

    def update(self,poses,cruise_kmh,allowed_kmh,dt=.05):
        if 'ego' not in poses or 'ego' not in self.trajectories:
            return self.state
        current={key:self.project(key,poses[key]) for key in poses if key in self.trajectories}
        s=current['ego']
        own_speed=max(0.,poses['ego']['v'])
        factor=max(1.,min(2.,self.settings.get('speed_factor',1.35)))
        burst=min(allowed_kmh,self.settings.get('maximum_speed_kmh',12.),cruise_kmh*factor)
        target=min(cruise_kmh,allowed_kmh)
        decisions=[]
        for zone in self.zones:
            key=zone['other']
            if key not in current or s>zone['ego_exit']+.2:
                continue
            other=self.trajectories[key]
            other_s=current[key]
            if other_s>zone['other_exit']+.2 or (self.progress[key]>=len(other['rows'])-1 and zone['other_exit']<other['stations'][-1]-.1):
                continue
            gate=max(0.,zone['ego_entry']-self.settings.get('stop_buffer',.8))
            remaining=gate-s
            other_speed=max(poses[key]['v'],other.get('cruise',0.)*1.1,.05)
            other_enter=max(0.,(zone['other_entry']-other_s)/other_speed-self.settings.get('arrival_uncertainty',.35))
            hold_limit=self.reservation_limit(key,poses)
            hold=self.terminal_holds.get(key)
            held=hold_limit==0. and poses[key]['v']<.10 and other_s<=hold['stop_station']+.25
            if held:
                margin=max(.2,self.settings.get('clearance',.8)/2.+.025)
                seen=poses[key]
                parked=rectangle((seen['x'],seen['y'],math.degrees(seen.get('yaw',math.radians(other['rows'][self.progress[key]][2])))),other['length'],other['width'],margin)
                own=self.trajectories['ego']
                hit=next((own['stations'][i] for i in own['indices'] if s-.35<=own['stations'][i]<=zone['ego_exit']+.35 and overlap(rectangle(own['rows'][i],own['length'],own['width'],margin),parked)),None)
                if hit is None:
                    continue
                gate=max(0.,hit-self.settings.get('stop_buffer',.8)-.35)
                cap=3.6*math.sqrt(2.*max(.1,self.settings.get('deceleration',.9))*max(0.,gate-s-.2))
                decisions.append(dict(state='blocked' if cap==0. else 'yield',waiting_for=key,reason='静止车辆车身占用当前路线',speed=min(target,cap),stop_station=gate,ego_clearance_eta=None,other_arrival_eta=None))
                continue
            stopping_distance=poses[key]['v']**2/(2.*max(.1,self.settings.get('deceleration',.9)))+.3
            reserved=hold_limit is not None and other_s+stopping_distance<zone['other_entry']
            if reserved:
                other_enter=math.inf
            exit_time=self.ego_exit_time(s,zone['ego_exit'],own_speed,max(.05,burst/3.6))
            occupied=zone['other_entry']-.1<=other_s<=zone['other_exit']+.2
            stationary=other.get('stationary',False) or (self.progress[key]>=len(other['rows'])-1 and occupied)
            can_pass=not stationary and not occupied and exit_time+self.settings.get('time_gap',1.2)<other_enter
            zone['confirmed']=zone['confirmed']+dt if can_pass else 0.
            inside=s>zone['ego_entry']+.05
            if can_pass and (zone['committed'] or zone['confirmed']>=self.settings.get('confirmation_time',.25)):
                zone['committed']=True
                decisions.append(dict(state='accelerate',waiting_for=key,reason='侧向车已预约在冲突区外等待' if reserved else '可在侧向车到达前留足间隔通过',speed=burst,stop_station=gate,ego_clearance_eta=exit_time,other_arrival_eta=None if reserved else other_enter))
            elif inside and zone['committed']:
                decisions.append(dict(state='crossing',waiting_for=key,reason='已进入冲突区，保持通过',speed=burst,stop_station=gate,ego_clearance_eta=exit_time,other_arrival_eta=None if reserved else other_enter))
            else:
                zone['committed']=False
                deceleration=max(.1,self.settings.get('deceleration',.9))
                cap=0. if remaining<=.2 else 3.6*math.sqrt(2.*deceleration*max(0.,remaining-.08))
                # Rolling yield pacing: when the conflicting vehicle is actively moving through the
                # turn and approaching exit, pace smoothly toward the gate rather than prematurely
                # stalling, while never exceeding the safe stopping envelope before the gate.
                if not stationary and remaining > 0.45 and poses[key]['v'] > 0.25 and other_s > zone['other_entry'] - 3.5:
                    other_exit_eta = max(0.05, (zone['other_exit'] + 0.2 - other_s) / max(poses[key]['v'], other.get('cruise', 0.) * 0.85, 0.2))
                    pace_kmh = 3.6 * max(0.0, (remaining - 0.15) / (other_exit_eta + 0.25))
                    brake_env = 3.6 * math.sqrt(2. * max(1.6, deceleration) * max(0., remaining - 0.08))
                    cap = min(brake_env, max(cap, min(target, pace_kmh)))
                phase='blocked' if stationary else 'waiting' if remaining<.2 else 'yield'
                decisions.append(dict(state=phase,waiting_for=key,reason='侧向车占用或无法提前清空冲突区',speed=min(target,cap),stop_station=gate,ego_clearance_eta=exit_time,other_arrival_eta=None if reserved else other_enter))
        if decisions:
            waiting=[decision for decision in decisions if decision['state'] in ('yield','waiting','blocked')]
            selected=min(waiting or decisions,key=lambda decision:decision['speed'])
            target=selected.pop('speed')
            self.state=dict(selected,target_speed_kmh=target)
        else:
            self.state=dict(state='cruise',waiting_for=None,reason='冲突已解除或无侧向冲突',target_speed_kmh=target)
        return self.state

    def snapshot(self):
        return dict(self.state,conflict_count=len(self.zones),terminal_holds=self.terminal_holds)
