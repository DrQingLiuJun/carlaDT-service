"""Per-actor parameters shared by the console and native CARLA process."""
import math


def parameter(key,label,default,lo,hi,unit='',group=''):
    step=1 if type(default) is int else .001
    return dict(key=key,label=label,default=default,min=lo,max=hi,unit=unit,group=group,step=step,help='')


p=parameter
MODEL=[
    p('wheelbase','轴距',None,.5,12.,'m','运动学模型'),p('track_width','轮距',None,.1,8.,'m','运动学模型'),
    p('rear_offset','后轴至车身中心',None,0.,12.,'m','运动学模型'),p('max_steer_deg','最大前轮内侧转角',None,5.,55.,'°','CARLA 转向'),
    p('max_yaw_rate','偏航角速度上限',1.,.05,3.,'rad/s','运动学限制'),p('overtake_speed_limit','借道速度上限',.23,.05,.35,'m/s（实物）','运动学限制'),
]
GLOBAL=[
    p('lane_budget','车道搜索预算',3.,.1,25.,'s','搜索'),p('arrival_distance','中间目标与终点容差',None,.1,2.,'m','终点'),
    p('curvature_reserve','规划曲率使用比例',.90,.5,.95,'','搜索'),
    p('lane_heading_tolerance_deg','单向车道航向容差',None,45.,110.,'°','通行规则'),
    p('endpoint_maneuver_radius','端点机动区域半径',None,.2,3.,'m','通行规则'),
    p('endpoint_connector_radius','端点衔接搜索半径',None,3.,25.,'m','通行规则'),
    p('centerline_weight','偏离车道中心线代价',None,0.,8.,'','通行规则'),
    p('lane_change_penalty','换道代价',None,0.,30.,'','通行规则'),
    p('start_transition_length','起点衔接长度',None,0.,20.,'m','通行规则'),
]
HYBRID=GLOBAL+[
    p('smooth_budget','中心线转弯预算',3.,.1,15.,'s','搜索'),p('roadmap_budget','整车路网搜索预算',25.,1.,55.,'s','搜索'),
    p('wide_turn_budget','宽转弯搜索预算',18.,1.,35.,'s','搜索'),
]
LOCAL=[
    p('check_interval','重规划检测周期',.25,.1,2.,'s','检测'),p('overtake_budget','超车候选搜索预算',1.2,.1,5.,'s','超车'),
    p('overtake_range','超车检测距离',30.,10.,55.,'m','超车'),p('overtake_gap','超车最小车距',8.4,6.,20.,'m','超车'),
    p('return_budget','回归搜索预算',.45,.1,4.,'s','超车'),p('return_curvature_ratio','回归曲率使用比例',.84,.5,.95,'','超车'),
    p('oncoming_range','迎面威胁检测距离',42.,12.,65.,'m','迎面避让'),p('oncoming_ttc','迎面威胁时间范围',10.,3.,16.,'s','迎面避让'),
    p('parked_range','静止障碍搜索前视距离',56.,20.,75.,'m','静止绕行'),p('parked_duration','静止障碍确认时间',2.5,.2,6.,'s','静止绕行'),
    p('parked_clearance','静止障碍缓冲距离',.55,.35,2.,'m','静止绕行'),p('parked_departure','预留变道距离',19.,10.,30.,'m','静止绕行'),
    p('parked_speed','绕行速度上限',1.8,.5,2.5,'m/s','静止绕行'),
]
VIRTUAL=[
    p('heading_gain','航向反馈增益',1.45,0.,4.,'','横向控制'),p('lateral_gain','横向反馈增益',1.05,0.,4.,'','横向控制'),
    p('lateral_speed_floor','横向反馈速度偏置',.55,.05,2.,'m/s','横向控制'),p('steering_rate','归一化转向变化率',3.5,.2,8.,'1/s','横向控制'),
    p('kp','速度比例增益',.14,0.,1.,'','纵向控制'),p('ki','速度积分增益',.18,0.,1.,'','纵向控制'),
    p('feedforward_offset','基础油门前馈',.142,0.,.4,'','纵向控制'),p('feedforward_gain','速度前馈增益',.042,0.,.2,'','纵向控制'),
    p('acceleration','速度指令加速度',.15,.01,.5,'m/s²（实物）','纵向控制'),p('deceleration','速度指令减速度',.24,.05,.8,'m/s²（实物）','纵向控制'),
    p('throttle_limit','巡航油门上限',.62,.1,.85,'','纵向控制'),p('launch_throttle','起步油门上限',None,.1,.75,'','纵向控制'),
    p('throttle_rate','油门变化率',1.6,.2,5.,'1/s','纵向控制'),p('brake_gain','制动反馈增益',.45,.05,2.,'','纵向控制'),
    p('brake_limit','正常制动上限',.85,.3,1.,'','纵向控制'),
    p('min_gap','跟车最小间距',None,.3,5.,'m','跟车'),
    p('lateral_acceleration','弯道横向加速度上限',1.5,.2,3.,'m/s²','速度约束'),
    p('tight_turn_speed','紧弯速度上限',.065,.03,.2,'m/s（实物）','速度约束'),
    p('terminal_deceleration','终点制动减速度',.8,.1,2.5,'m/s²','速度约束'),
    p('final_heading_tolerance','到位航向容差',10.,1.,25.,'°','速度约束'),
    p('reverse_throttle_gain','倒车油门比例增益',.45,.1,1.,'','倒车控制'),
    p('reverse_throttle_offset','倒车油门前馈',.18,.05,.35,'','倒车控制'),
    p('reverse_throttle_limit','倒车油门上限',.5,.2,.65,'','倒车控制'),
    p('reverse_brake_gain','倒车制动增益',1.5,.2,3.,'','倒车控制'),
]

LANE_RULES={'lane_heading_tolerance_deg':100.,'endpoint_maneuver_radius':1.2,'endpoint_connector_radius':14.,'centerline_weight':1.5,'lane_change_penalty':12.,'start_transition_length':8.}

SERVER_PARAMS={'kinematic':MODEL,'hybrid_astar':HYBRID,'astar':GLOBAL,'realtime_lane':LOCAL,'local_off':[],'ackermann_pi':VIRTUAL}
SERVER_SELECTION={'model':'kinematic','planning':'hybrid_astar','local':'realtime_lane','virtual_control':'ackermann_pi'}


def car_name(key):
    return {'ego':'Rcar1','obstacle-1':'Rcar2','obstacle-2':'Rcar3'}.get(key,key)


def profile(config,key):
    algorithms=config.get('algorithms') or {}
    return (algorithms.get('vehicles') or {}).get(car_name(key),{})


def selection(config,key,category):
    fallback='local_off' if category=='local' and key!='ego' else SERVER_SELECTION.get(category)
    chosen=profile(config,key).get('selection',{}).get(category,fallback)
    allowed={'planning':('hybrid_astar','astar'),'local':('realtime_lane','local_off')}.get(category,(fallback,))
    return chosen if chosen in allowed else fallback


def server_values(config,key,algorithm):
    supplied=profile(config,key).get('values',{}).get(algorithm,{})
    return {field['key']:supplied.get(field['key'],field['default']) for field in SERVER_PARAMS[algorithm]}


def validate_values(fields,values):
    if not isinstance(values,dict):
        raise ValueError('参数需要以对象提交')
    available={field['key']:field for field in fields}
    for key,value in values.items():
        field=available.get(key)
        if not field or type(value) not in (int,float) or not math.isfinite(value):
            raise ValueError('未知或无效参数 '+key)
        if (field['min'] is not None and value<field['min']) or (field['max'] is not None and value>field['max']):
            raise ValueError(field['label']+' 超出允许范围')
