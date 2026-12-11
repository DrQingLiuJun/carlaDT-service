"""Align CARLA spawn poses to fresh, calibrated motion-capture poses."""
import math
import time

ACTOR_TO_RIGID_BODY={'ego':'Rcar1','obstacle-1':'Rcar2','obstacle-2':'Rcar3'}

"""Align CARLA spawn poses to fresh, calibrated motion-capture poses.

只返回位姿可用的车辆；离线或位姿过期的车辆直接跳过，由调用方决定是否提示，
这样 1 号车离线时仍可生成/启动 2、3 号车。
"""
def aligned_actor_specs(actors,fleet,now=None,keep_offline=False):
    #keep_offline=False：离线车辆直接跳过（生成场景时用）
    #keep_offline=True ：离线车辆沿用原有位姿保留（一般不再使用，导航不要求必须有 1 号车）
    now=time.time() if now is None else now
    vehicles={v['id']:v for v in fleet.get('vehicles',[])}
    result=[]
    for actor in actors:
        body=ACTOR_TO_RIGID_BODY.get(actor['id'])
        if body is None:raise ValueError('虚实同步没有该车辆的动捕对应关系：'+actor['id'])
        pose=vehicles.get(body,{})
        values=[pose.get(k) for k in ('x','y','yaw')]
        stamp=pose.get('pose_timestamp')
        if (not pose.get('pose_valid') or not pose.get('online') or not isinstance(stamp,(int,float))
                or not 0<=now-stamp<=2.0 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in values)):
            if keep_offline:result.append(dict(actor))
            continue
        yaw=(math.degrees(values[2])+180)%360-180
        result.append(dict(actor,x=values[0],y=values[1],yaw=yaw))
    if not result:
        raise ValueError('没有车辆具备实时动捕位姿，请检查动捕服务与 /vrpn_mocap/*/pose')
    return result
