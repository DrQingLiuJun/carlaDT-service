"""算法目录：规划层 / 车端控制 / 编队规划。

当前启用项与参数值存放在 ConsoleConfig.algorithms 里（随 config.json 持久化），
页面通过 /api/config 保存，这里只负责目录定义与"下发到车端"。

车端约定（实测自 1 号车 sunrise@192.168.31.222）：
  控制器源码   ~/ros2_ws/src/dt_dynamic_nav/
  控制器参数   ~/ros2_ws/src/dt_dynamic_nav/config/rcarN_<controller>.yaml
  控制器服务   rcarN-<controller>-controller.service
  编队节点     ~/ros2_ws/src/leader_control_ros2/leader_control_ros2/neso_tube_mpc_controller.py
"""
import os
import subprocess
import json
import math
import re
import time

from .algorithm_profiles import SERVER_PARAMS, SERVER_SELECTION, parameter, validate_values

CAR_IPS = {'Rcar1': '192.168.31.222', 'Rcar2': '192.168.31.223', 'Rcar3': '192.168.31.206'}
CAR_PASSWORD = os.environ.get("CARLADT_CAR_PASSWORD", "")
CAR_USER = os.environ.get('CARLADT_CAR_USER', 'sunrise')
DYNAMIC_NAV = '~/ros2_ws/src/dt_dynamic_nav'
FORMATION_PKG = '~/ros2_ws/src/leader_control_ros2'


def _p(key, label, default, unit='', lo=None, hi=None, step=None, group='', help=''):
    return dict(key=key, label=label, default=default, unit=unit, min=lo, max=hi,
                step=step if step is not None else (0.01 if isinstance(default, float) else 1),
                group=group, help=help)


PLANNING_COMMON = [
    _p('base_min_distance', '采样点最小间距', 0.4, 'm', 0.1, 2.0, 0.05, '搜索', '轨迹采样的最小间距'),
    _p('max_steering', '最大转向量', 1.0, '', 0.3, 1.0, 0.05, '搜索', '横向控制量的归一化上限'),
    _p('plan_budget', '规划时间预算', 1.5, 's', 0.3, 8.0, 0.1, '搜索', '单次规划超时即放弃'),
    _p('plan_tries', '最多尝试次数', 6, '次', 1, 20, 1, '搜索', '车道不通时的重试上限'),
    _p('arrival_distance', '到达判定距离', 1.5, 'm', 0.1, 6.0, 0.1, '终点', '小于该距离视为已到达'),
    _p('smooth_spacing', '平滑采样间距', 1.4, 'm', 0.3, 5.0, 0.1, '平滑', '曲率平滑的采样间隔'),
    _p('widen_turns', '转弯自动加宽', 1, '开关', 0, 1, 1, '平滑', '1 开启转弯处车道加宽'),
]

CATEGORIES = [
    dict(id='planning', label='规划层', hint='CARLA 虚拟车路径规划', icon='route',
         desc='决定虚拟车从起点到终点走哪条路，参数在下次启动/重置时生效。',
         algorithms=[
             dict(id='hybrid_astar', label='混合 A*', tag='当前主用',
                  desc='航点图搜索 + 曲率约束平滑 + 转弯加宽 + 混合 A* 衔接。',
                  source='backend/kinematic_route.py',
                  params=PLANNING_COMMON),
             dict(id='astar', label='A*', tag='轻量',
                  desc='航点图最短路（Dijkstra/A*），不做平滑与加宽，路径更贴车道中心线。',
                  source='backend/kinematic_route.py',
                  params=[p for p in PLANNING_COMMON if p['key'] not in ('smooth_spacing', 'widen_turns')]),
         ]),
    dict(id='control', label='车端控制', hint='物理车轨迹跟踪控制器', icon='cpu',
         desc='决定物理车用哪套控制器跟踪虚拟车；参数写入车端 YAML，约 1 秒自动生效。',
         algorithms=[
             dict(id='backstepping', label='反步控制', tag='默认',
                  desc='PE 反步控制 + 速度/横向积分环，含倒车转向符号修正。',
                  service='rcar{n}-backstepping-controller.service',
                  params=[
                      _p('k1', '纵向位置误差增益', 1.2, '', 0.05, 5.0, 0.05, 'backstepping', '增大则超前减速、落后追赶更积极'),
                      _p('k2', '横向纠偏增益', 18.0, '', 0.5, 40.0, 0.5, 'backstepping', '低速横向收敛速度'),
                      _p('k3', '航向误差增益', 7.0, '1/m', 0.5, 20.0, 0.5, 'backstepping', '按目标与实测航向偏差修正转向，修正量随速度变化'),
                      _p('linear_feedforward_gain', '线速度前馈倍率', 1.0, '', 0.2, 2.0, 0.05, 'backstepping', '虚拟车线速度前馈倍率'),
                      _p('angular_feedforward_gain', '角速度前馈倍率', 1.0, '', 0.2, 2.0, 0.05, 'backstepping', '虚拟车角速度前馈倍率'),
                      _p('max_speed', '速度上限', 1.0, 'm/s', 0.02, 1.0, 0.01, 'limits', '底盘速度指令绝对值上限，目标速度可设为 0～1 m/s'),
                      _p('max_reference_speed', '目标速度前馈上限', 1.0, 'm/s', 0.02, 1.0, 0.01, 'limits', '车端线速度前馈的绝对值上限'),
                      _p('max_reference_yaw_rate', '转向角速度前馈上限', 1.0, 'rad/s', 0.05, 3.0, 0.05, 'limits', '车身偏航角速度前馈的绝对值上限'),
                      _p('max_steer_deg', '前轮转角上限', 35.0, '°', 5.0, 35.0, 0.5, 'limits', ''),
                      _p('wheelbase', '轴距', 0.194, 'm', 0.1, 0.4, 0.001, 'limits', ''),
                      _p('kp', '速度环 Kp', 0.35, '', 0.0, 2.0, 0.05, 'speed_loop', '期望速度 - 实测速度比例反馈'),
                      _p('ki', '速度环 Ki', 0.6, '', 0.0, 3.0, 0.05, 'speed_loop', '小积分补偿稳态偏差'),
                      _p('ki', '横向环 Ki', 3.0, '', 0.0, 10.0, 0.1, 'lateral_loop', '直线横向积分，转弯时衰减'),
                      _p('position_tolerance', '到位位置容差', 0.015, 'm', 0.005, 0.2, 0.005, 'tracking', ''),
                      _p('heading_tolerance_deg', '到位航向容差', 5.0, '°', 1.0, 30.0, 0.5, 'tracking', ''),
                      _p('max_position_error', '跟踪误差保护', 0.45, 'm', 0.05, 2.0, 0.01, 'safety', '超过即停车'),
                      _p('pose_timeout', '动捕超时保护', 2.0, 's', 0.1, 2.0, 0.1, 'safety', '连续缺失达到设定时长后停车'),
                      _p('target_timeout', '虚拟目标超时保护', 2.0, 's', 0.1, 2.0, 0.1, 'safety', '连续缺失达到设定时长后停车'),
                  ]),
             dict(id='pid', label='PID', tag='对照',
                  desc='纵向/横向/航向/速度四路 PID，参数独立，便于与反步控制对比。',
                  service='rcar{n}-pid-controller.service',
                  params=[
                      _p('kp', '纵向 Kp', 0.8, '', 0.0, 5.0, 0.05, 'pid.longitudinal', '纵向位置误差'),
                      _p('ki', '纵向 Ki', 0.04, '', 0.0, 2.0, 0.01, 'pid.longitudinal', ''),
                      _p('kd', '纵向 Kd', 0.06, '', 0.0, 2.0, 0.01, 'pid.longitudinal', ''),
                      _p('kp', '横向 Kp', 1.8, '', 0.0, 8.0, 0.05, 'pid.lateral', '横向轨迹误差'),
                      _p('ki', '横向 Ki', 0.02, '', 0.0, 2.0, 0.01, 'pid.lateral', ''),
                      _p('kd', '横向 Kd', 0.03, '', 0.0, 2.0, 0.01, 'pid.lateral', ''),
                      _p('kp', '航向 Kp', 1.3, '', 0.0, 8.0, 0.05, 'pid.heading', '航向误差 rad'),
                      _p('ki', '航向 Ki', 0.015, '', 0.0, 2.0, 0.005, 'pid.heading', ''),
                      _p('kd', '航向 Kd', 0.025, '', 0.0, 2.0, 0.005, 'pid.heading', ''),
                      _p('kp', '速度 Kp', 0.45, '', 0.0, 3.0, 0.05, 'pid.speed', '动捕速度反馈'),
                      _p('ki', '速度 Ki', 0.8, '', 0.0, 3.0, 0.05, 'pid.speed', ''),
                      _p('kd', '速度 Kd', 0.01, '', 0.0, 1.0, 0.005, 'pid.speed', ''),
                      _p('max_speed', '速度上限', 1.0, 'm/s', 0.02, 1.0, 0.01, 'limits', ''),
                      _p('max_steer_deg', '前轮转角上限', 20.0, '°', 5.0, 35.0, 0.5, 'limits', ''),
                      _p('wheelbase', '轴距', 0.194, 'm', 0.1, 0.4, 0.001, 'limits', ''),
                      _p('position_tolerance', '到位位置容差', 0.015, 'm', 0.005, 0.2, 0.005, 'tracking', ''),
                      _p('heading_tolerance_deg', '到位航向容差', 5.0, '°', 1.0, 30.0, 0.5, 'tracking', ''),
                      _p('pose_timeout', '动捕超时保护', 0.8, 's', 0.1, 3.0, 0.1, 'safety', ''),
                  ]),
         ]),
    dict(id='formation', label='编队规划', hint='领航-跟随编队与避障', icon='network',
         desc='车端 ROS 节点，负责编队领航、障碍绕行与回队；参数随节点启动生效。',
         algorithms=[
             dict(id='neso_tube_mpc', label='NESO 管状 MPC', tag='车端',
                  desc='非线性扩张状态观测 + 管状 MPC 编队跟随，含障碍绕行、丢失回队与平滑回切。',
                  source='backend/formation/neso_tube_mpc_controller.py',
                  node='neso_tube_mpc_controller', package='leader_control_ros2',
                  params=[
                      _p('wheelbase', '轴距', 0.20, 'm', 0.1, 0.5, 0.01, 'kinematics', ''),
                      _p('max_steer_deg', '前轮转角上限', 35.0, '°', 5.0, 45.0, 0.5, 'kinematics', ''),
                      _p('lookahead', '前视距离', 0.15, 'm', 0.02, 1.0, 0.01, 'tracking', ''),
                      _p('goal_tolerance', '到位容差', 0.08, 'm', 0.005, 0.5, 0.005, 'tracking', ''),
                      _p('v_max', '线速度上限', 0.11, 'm/s', 0.02, 0.5, 0.01, 'control', ''),
                      _p('w_max', '角速度上限', 2.0, 'rad/s', 0.2, 6.0, 0.1, 'control', ''),
                      _p('v_kp', '线速度 Kp', 0.8, '', 0.0, 5.0, 0.05, 'control', ''),
                      _p('w_kp', '角速度 Kp', 2.0, '', 0.0, 10.0, 0.1, 'control', ''),
                      _p('leader_speed_max', '领航速度上限', 0.30, 'm/s', 0.05, 1.0, 0.01, 'formation', ''),
                      _p('lane_width', '编队车道宽度', 0.30, 'm', 0.05, 2.0, 0.01, 'formation', ''),
                      _p('merge_forward_dist', '合流前向距离', 0.80, 'm', 0.1, 5.0, 0.05, 'formation', ''),
                      _p('obstacle_timeout_s', '障碍超时', 0.35, 's', 0.05, 5.0, 0.05, 'obstacle', ''),
                      _p('stabilize_time_s', '稳定判定时间', 1.0, 's', 0.1, 10.0, 0.1, 'obstacle', ''),
                      _p('return_after_obstacle_lost_s', '障碍消失回队延时', 1.5, 's', 0.1, 15.0, 0.1, 'obstacle', ''),
                  ]),
         ]),
]

BY_ID = {a['id']: dict(a, category=c['id'], label_cn=c['label']) for c in CATEGORIES for a in c['algorithms']}
CATEGORY_BY_ID = {c['id']: c for c in CATEGORIES}


def catalog():
    """The live editor exposes only settings read by the deployed code."""
    groups=[
        ('model','车辆模型','car',[('kinematic','运动学模型')]),
        ('planning','全局规划','route',[('hybrid_astar','混合 A*'),('astar','A*')]),
        ('local','局部规划','network',[('realtime_lane','实时借道与避让'),('local_off','关闭实时重规划')]),
        ('virtual_control','虚拟车控制','cpu',[('ackermann_pi','曲率前馈 + 低速 PI')]),
        ('control','物理车控制','cpu',[('backstepping','反步控制'),('pid','PID')]),
    ]
    categories=[dict(id=key,label=label,icon=icon,algorithms=[dict(id=aid,label=name,params=SERVER_PARAMS.get(aid,[])) for aid,name in choices]) for key,label,icon,choices in groups]
    return dict(categories=categories+[CATEGORY_BY_ID['formation']])


def default_values():
    return {a['id']: {p['key']: p['default'] for p in a['params']} for c in CATEGORIES for a in c['algorithms']}


def default_selection():
    return {'planning': 'hybrid_astar', 'control': 'backstepping', 'formation': ''}


def normalize(config_algorithms):
    """把 config 里的算法配置补全成 {selection, values}。"""
    base = dict(selection=default_selection(), values=default_values())
    if isinstance(config_algorithms, dict):
        if isinstance(config_algorithms.get('selection'), dict):
            base['selection'].update({k: v for k, v in config_algorithms['selection'].items() if k in base['selection']})
        if isinstance(config_algorithms.get('values'), dict):
            for aid, vals in config_algorithms['values'].items():
                if aid in base['values'] and isinstance(vals, dict):
                    base['values'][aid].update({k: v for k, v in vals.items() if k in base['values'][aid]})
        if isinstance(config_algorithms.get('vehicles'),dict):
            base['vehicles']=config_algorithms['vehicles']
    return base


def flatten_parameters(data,prefix=''):
    result={}
    for key,value in data.items():
        if key=='schema_version':
            continue
        path=prefix+key
        if isinstance(value,dict):
            result.update(flatten_parameters(value,path+'.'))
        elif type(value) in (int,float) and math.isfinite(value):
            result[path]=value
    return result


# 车端 YAML 里未被上面目录覆盖的参数，仅用于显示中文名与单位（不参与校验）。
CONTROLLER_LABELS={
 'backstepping':{
  'feedforward.preview_speed_m_s':('前馈前视速度','m/s'),
  'feedforward.startup_preview_speed_m_s':('起步前视速度','m/s'),
  'feedforward.steering_weight':('前馈转向权重',''),
  'feedforward.feedback_weight':('前馈反馈权重',''),
  'backstepping.feedback_speed_floor':('反馈速度偏置','m/s'),
  'limits.max_acceleration':('加速度上限','m/s²'),
  'limits.max_deceleration':('减速度上限','m/s²'),
  'limits.max_steer_rate':('转角变化率上限',''),
  'smoothing.reference_tau':('参考量滤波','s'),
  'smoothing.error_tau':('误差滤波','s'),
  'smoothing.steering_tau':('转向滤波','s'),
  'smoothing.steering_speed_floor':('转向速度偏置','m/s'),
  'smoothing.max_prediction':('最大预测时长','s'),
  'motor.forward_gain':('前进电机增益',''),
  'motor.reverse_gain':('倒车电机增益',''),
  'motor.forward_offset':('前进死区补偿',''),
  'motor.reverse_offset':('倒车死区补偿',''),
  'motor.offset_transition':('死区过渡带',''),
  'speed_loop.correction_limit':('速度环修正限幅','m/s'),
  'speed_loop.integral_limit':('速度环积分限幅',''),
  'speed_loop.error_tau':('速度环误差滤波','s'),
  'speed_loop.lead_tolerance':('速度环超前容差',''),
  'lateral_loop.integral_limit':('横向环积分限幅',''),
  'lateral_loop.deadband':('横向环死区','m'),
  'lateral_loop.max_curvature':('曲率上限','1/m'),
  'lateral_loop.min_speed':('横向环最低速度','m/s'),
  'lateral_loop.heading_limit_deg':('横向环航向限幅','°'),
  'driver.steering_command_per_rad':('转向指令/弧度',''),
  'driver.reverse_steering_sign':('倒车转向符号',''),
  'driver.forward_curvature_gain':('前进曲率增益',''),
  'tracking.terminal_speed':('末端速度','m/s'),
  'tracking.terminal_deceleration':('末端减速度','m/s²'),
  'tracking.terminal_k1':('末端位置增益',''),
  'tracking.terminal_reverse_speed':('末端倒车速度','m/s'),
  'safety.max_heading_error_deg':('跟踪航向误差保护','°'),
  'safety.final_timeout':('终点超时保护','s'),
  'safety.stop_hold':('停车保持时长','s'),
  'safety.arm_timeout':('启动超时保护','s'),
  'speed_estimator.sample_interval':('速度估计采样周期','s'),
  'speed_estimator.alpha':('速度估计滤波系数',''),
  'speed_estimator.max_abs_speed':('速度估计上限','m/s'),
 },
}


def controller_settings(status,car):
    if status.get('car')!=car or status.get('controller') not in ('backstepping','pid'):
        raise ValueError('控制器身份未确认')
    config=status.get('config') or {}
    if config.get('error') or not isinstance(config.get('parameters'),dict) or not config.get('version'):
        raise ValueError('控制器未返回已加载的配置')
    values=flatten_parameters(config['parameters'])
    labels={f"{item['group']}.{item['key']}":item for item in BY_ID[status['controller']]['params']}
    extra=CONTROLLER_LABELS.get(status['controller'],{})
    fields=[]
    for path in values:
        group,key=path.rsplit('.',1) if '.' in path else ('',path)
        meta=labels.get(path) or {}
        other=extra.get(path,('',''))
        label=meta.get('label') or other[0] or key
        unit=meta.get('unit') or other[1]
        fields.append(parameter(path,label,None,None,None,unit=unit,group=group))
    return dict(algorithm=status['controller'],values=values,fields=fields,source=config.get('file'),version=config['version'],loaded_at=config.get('loaded_at'))


def save_profile(algorithms,cars,category,algorithm,values):
    choices={group['id']:{item['id']:item for item in group['algorithms']} for group in catalog()['categories']}
    if algorithm not in choices.get(category,{}):
        raise ValueError('未知算法或类别')
    if category!='control':
        validate_values(choices[category][algorithm]['params'],values)
    elif not isinstance(values,dict) or any(type(value) not in (int,float) or not math.isfinite(value) or not re.fullmatch(r'[a-z][a-z0-9_]*(?:\.[a-z][a-z0-9_]*)+',key) for key,value in values.items()):
        raise ValueError('车端参数无效')
    profiles=algorithms.setdefault('vehicles',{})
    for car in cars:
        config=profiles.setdefault(car,dict(selection={},values={}))
        config['selection'][category]=algorithm
        config['values'].setdefault(algorithm,{}).update(values)


CONTROLLER_WRITE = r'''
import json, pathlib, sys, tempfile, os, yaml
from dt_dynamic_nav import backstepping_config, pid_config
path, controller, overrides = sys.argv[1:4]
module = backstepping_config if controller == 'backstepping' else pid_config
source = pathlib.Path(path).resolve()
root = pathlib.Path.home() / 'ros2_ws/src/dt_dynamic_nav/config'
if source.parent != root.resolve() or not source.is_file():
    raise ValueError('unexpected configuration path')
document = yaml.safe_load(source.read_text())
baseline = module.validate_config(document)
for key, value in json.loads(overrides).items():
    *parents, field = key.split('.')
    schema, node = baseline, document
    for group in parents:
        schema = schema[group]
        node = node.setdefault(group,{})
    if field not in schema:
        raise ValueError('unknown tuning parameter '+key)
    node[field] = value
module.validate_config(document)
fd, name = tempfile.mkstemp(prefix=source.name+'.', dir=str(source.parent))
try:
    with os.fdopen(fd,'w') as stream:
        yaml.safe_dump(document,stream,sort_keys=False)
    os.chmod(name, source.stat().st_mode & 0o777)
    os.replace(name,source)
finally:
    if os.path.exists(name):
        os.unlink(name)
'''


def verify_controller(tracker,ip,desired,updates):
    """Read confirmed tuning, and apply only explicit overrides before arming."""
    if desired not in (None,'backstepping','pid'):
        raise ValueError('未知车端控制器')
    status=tracker.request('/status')
    if status.get('active') and (desired or updates):
        raise ValueError('控制器仍在跟踪')
    current=controller_settings(status,tracker.car)
    if desired and desired!=current['algorithm']:
        if not re.fullmatch(r'Rcar[1-9]\d*',tracker.car) or not ip:
            raise ValueError('车端没有可确认的服务地址')
        n=tracker.car[4:]
        prior='rcar%s-%s-controller.service'%(n,current['algorithm'])
        target='rcar%s-%s-controller.service'%(n,desired)
        command='systemctl cat {new} >/dev/null && sudo -n systemctl stop {old} && {{ sudo -n systemctl start {new} || {{ sudo -n systemctl start {old}; exit 1; }}; }}'.format(new=target,old=prior)
        result=_ssh(ip,command,timeout=18)
        if not result['ok']:
            raise ValueError('车端控制器切换失败 '+result['err'])
        current=_wait_controller(tracker,desired,{})
    missing=set(updates)-set(current['values'])
    if missing:
        raise ValueError('部署版本不支持 '+', '.join(sorted(missing)))
    changed={key:value for key,value in updates.items() if current['values'][key]!=value}
    if changed:
        if not ip or not current['source']:
            raise ValueError('车端配置路径不可用')
        prefix='. ~/ros2_ws/install/setup.sh && '
        args=' '.join(_shq(v) for v in (CONTROLLER_WRITE,current['source'],current['algorithm'],json.dumps(changed)))
        result=_ssh(ip,prefix+'python3 -c '+args,timeout=18)
        if not result['ok']:
            raise ValueError('车端拒绝配置 '+result['err'])
        current=_wait_controller(tracker,current['algorithm'],changed)
    return current


def _wait_controller(tracker,algorithm,values):
    deadline=time.monotonic()+6.
    while time.monotonic()<deadline:
        try:
            current=controller_settings(tracker.request('/status'),tracker.car)
            if current['algorithm']==algorithm and all(current['values'].get(key)==value for key,value in values.items()):
                return current
        except (ValueError,OSError):
            pass
        time.sleep(.2)
    raise ValueError('车端未确认所申请的算法或参数')


# ---------------------------------------------------------------- 下发到车端
def _ssh(ip, command, timeout=25):
    if not CAR_PASSWORD:
        return dict(ok=False, code=2, out='', err='CARLADT_CAR_PASSWORD is not configured')
    cmd = ['sshpass', '-p', CAR_PASSWORD, 'ssh', '-n',
           '-o', 'StrictHostKeyChecking=no', '-o', 'UserKnownHostsFile=/dev/null',
           '-o', 'ConnectTimeout=6', '%s@%s' % (CAR_USER, ip), command]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    return dict(ok=proc.returncode == 0, code=proc.returncode,
                out=(proc.stdout or '').strip()[-400:], err=(proc.stderr or '').strip()[-400:])


def _shq(text):
    return "'" + str(text).replace("'", "'\\''") + "'"


def _num(v):
    if isinstance(v, bool):
        return 'true' if v else 'false'
    if isinstance(v, float) and v.is_integer():
        return '%.1f' % v
    return repr(v) if isinstance(v, float) else str(v)


def control_updates(algo, values):
    """把界面上的参数组织成 YAML 的嵌套更新：{section: {key: value}}。"""
    upd = {}
    for p in algo['params']:
        v = values.get(p['key'], p['default'])
        if algo['id'] == 'pid':
            parts = p['group'].split('.')
            if len(parts) > 1:
                upd.setdefault(parts[0], {}).setdefault(parts[1], {})[p['key'].split('_', 1)[1]] = v
            else:
                upd.setdefault(parts[0], {})[p['key']] = v
        else:
            upd.setdefault(p['group'], {})[p['key']] = v
    return upd


def control_yaml(algo, values):
    """预览用：把更新渲染成 YAML 片段。"""
    upd = control_updates(algo, values)
    lines = ['# CARLA DT 控制台下发（合并进车端原文件，未列出的字段保持不变）']
    for section, body in upd.items():
        lines.append('%s:' % section)
        for key, val in body.items():
            if isinstance(val, dict):
                inner = ', '.join('%s: %s' % (k, _num(v)) for k, v in val.items())
                lines.append('  %s: {%s}' % (key, inner))
            else:
                lines.append('  %s: %s' % (key, _num(val)))
        lines.append('')
    return '\n'.join(lines)


MERGE_SCRIPT = r'''
import json, sys, yaml
path, payload = sys.argv[1], json.loads(sys.argv[2])
try:
    data = yaml.safe_load(open(path, encoding="utf-8")) or {}
except FileNotFoundError:
    data = {}
for section, body in payload.items():
    node = data.setdefault(section, {}) or {}
    data[section] = node
    for key, value in body.items():
        if isinstance(value, dict):
            sub = node.get(key) or {}
            sub.update(value)
            node[key] = sub
        else:
            node[key] = value
yaml.safe_dump(data, open(path, "w", encoding="utf-8"), allow_unicode=True, sort_keys=False)
print("merged")
'''



def formation_params(values, algo):
    return {p['key']: values.get(p['key'], p['default']) for p in algo['params']}


def apply_control(controller, values, cars=None):
    """把控制器参数合并进车端 YAML 并切换服务（停旧起新）。"""
    import json as _json
    algo = BY_ID.get(controller)
    if not algo or algo['category'] != 'control':
        raise ValueError('未知的车端控制器：%s' % controller)
    upd = control_updates(algo, values)
    text = control_yaml(algo, values)
    result = {}
    for car, ip in (cars or CAR_IPS).items():
        n = car[-1]
        path = '%s/config/rcar%s_%s.yaml' % (DYNAMIC_NAV, n, controller)
        write = _ssh(ip, 'python3 -c %s %s %s' % (_shq(MERGE_SCRIPT), path, _shq(_json.dumps(upd, ensure_ascii=False))))
        other = 'rcar%s-%s-controller.service' % (n, 'pid' if controller == 'backstepping' else 'backstepping')
        own = 'rcar%s-%s-controller.service' % (n, controller)
        switch = _ssh(ip, 'sudo -n systemctl stop %s; sudo -n systemctl restart %s; systemctl is-active %s' % (other, own, own))
        result[car] = dict(write=write['ok'], active='active' in (switch['out'] or ''), detail=switch['out'] or switch['err'])
    return dict(controller=controller, yaml=text, cars=result)


def apply_formation(values, start=True):
    """把编队节点参数写到领航车，并按需启动节点。"""
    algo = BY_ID.get('neso_tube_mpc')
    params = formation_params(values, algo)
    text = 'neso_tube_mpc_controller:\n  ros__parameters:\n' + ''.join(
        '    %s: %s\n' % (k, _num(v)) for k, v in params.items())
    ip = CAR_IPS['Rcar1']
    path = '%s/formation_params.yaml' % FORMATION_PKG
    write = _ssh(ip, "cat > %s <<'CARLADT_EOF'\n%sCARLADT_EOF" % (path, text))
    started = None
    if start:
        started = _ssh(ip, "pkill -f neso_tube_mpc_controller; sleep 0.5; "
                            "cd %s && nohup ros2 run leader_control_ros2 neso_tube_mpc_controller "
                            "--ros-args --params-file %s >/tmp/formation.log 2>&1 & sleep 2; "
                            "pgrep -f neso_tube_mpc_controller | head -1" % (FORMATION_PKG, path), timeout=40)
    return dict(written=write['ok'], started=started['ok'] if started else None,
                pid=(started['out'] if started else ''), yaml=text,
                detail=(started['err'] if started else write['err']) or '')
