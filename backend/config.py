"""Validated session configuration. Pending changes apply at the next run."""
import os
from pathlib import Path
from typing import Literal
from pydantic import BaseModel, Field, ConfigDict, field_validator, model_validator
from .speed_limits import MAX_MAP_SPEED_KMH

ROOT = Path(__file__).resolve().parents[1]
ALGORITHM_ROOT = Path(os.environ.get('CARLADT_ALGORITHM_ROOT', '/home/d223/carla'))
EXAMPLES_ROOT = Path(os.environ.get('CARLADT_EXAMPLES_ROOT', '/home/d223/carla/PythonAPI/examples'))
_NATIVE_PY = '/home/d223/carlaDT-service/.native/bin/python'
CARLA_PYTHON = os.environ.get(
    'CARLADT_CARLA_PYTHON',
    _NATIVE_PY if os.path.exists(_NATIVE_PY) else '/usr/bin/python3')
RUNTIME = ROOT/'runtime'


class ConsoleConfig(BaseModel):
    model_config = ConfigDict(extra='forbid', validate_assignment=True)
    mode: Literal['virtual', 'physical', 'synchronized'] = 'virtual'
    algorithm: Literal['navigation'] = 'navigation'
    speed_kmh: float = Field(default=21.6, ge=0, le=MAX_MAP_SPEED_KMH)
    dt: float = Field(default=.05, ge=.02, le=.1)
    min_gap: float = Field(default=.8, ge=.3, le=5)
    return_speed_kmh: float = Field(default=8., ge=2, le=20)
    arrival_distance: float = Field(default=.5, ge=.1, le=2)
    record_telemetry: bool = False
    record_video: bool = False
    # 算法目录的启用项与参数值（见 backend/algorithms.py）
    algorithms: dict = Field(default_factory=dict)

    @field_validator('mode')
    @classmethod
    def only_available_transport(cls,value):
        return value


class TargetPose(BaseModel):
    model_config = ConfigDict(extra='forbid')
    id: str = Field(min_length=1, max_length=64)
    x: float = Field(ge=-100000, le=100000)
    y: float = Field(ge=-100000, le=100000)
    yaw: float = Field(default=90, ge=-360, le=360)


class ActorConfig(BaseModel):
    model_config = ConfigDict(extra='forbid')
    id: str = Field(max_length=60)
    role: Literal['ego', 'obstacle'] = 'obstacle'
    blueprint: str = Field(default='vehicle.tesla.model3', pattern=r'^vehicle\.[\w.]+$')
    x: float = Field(ge=-100000, le=100000)
    y: float = Field(ge=-100000, le=100000)
    z: float = Field(default=.5, ge=-1000, le=10000)
    yaw: float = Field(default=90, ge=-360, le=360)
    goals: list[TargetPose] = Field(default_factory=list, max_length=100)
    goal_x: float = Field(default=-1.75, ge=-100000, le=100000)
    goal_yaw: float = Field(default=90, ge=-360, le=360)
    goal_y: float = Field(default=15., ge=-100000, le=100000)
    speed_kmh: float = Field(default=6., ge=0, le=MAX_MAP_SPEED_KMH)
    start_delay_s: float = Field(default=0., ge=0, le=300)
    behavior: Literal['route', 'constant', 'stationary'] = 'route'

    @model_validator(mode='before')
    @classmethod
    def migrate_legacy_goal(cls, values):
        if not isinstance(values, dict):
            return values
        values = dict(values)
        goals = values.get('goals')
        if 'goals' not in values:
            goals = [dict(id='target-1', x=values.get('goal_x', -1.75), y=values.get('goal_y', 15.), yaw=values.get('goal_yaw', 90))]
        values['goals'] = goals
        return values

    @model_validator(mode='after')
    def sync_legacy_goal(self):
        if len({goal.id for goal in self.goals}) != len(self.goals):
            raise ValueError('目标点 ID 不可重复')
        if self.goals:
            goal = self.goals[-1]
            self.goal_x, self.goal_y, self.goal_yaw = goal.x, goal.y, goal.yaw
        else:
            self.goal_x, self.goal_y, self.goal_yaw = self.x, self.y, self.yaw
        return self


DEFAULT_ACTORS = [
    ActorConfig(id='ego', role='ego', blueprint='vehicle.nissan.patrol_2021', x=-1.6, y=-150., goal_y=15, speed_kmh=21.6).model_dump(),
    ActorConfig(id='obstacle-1', x=48, y=-77.45, yaw=180.15, goal_yaw=180.15, goal_x=-35, goal_y=-77.45, speed_kmh=19.8).model_dump(),
    ActorConfig(id='obstacle-2', x=-1.75, y=-61.5, goal_y=60, speed_kmh=3.6).model_dump(),
]

PARAMETERS = [
    ('session', 'speed_kmh', '巡航速度', 'km/h', 0, MAX_MAP_SPEED_KMH),
    ('session', 'dt', '控制周期', 's', .02, .1),
    ('safety', 'min_gap', '归位安全间距', 'm', .3, 5),
    ('reset', 'return_speed_kmh', '导航归位速度', 'km/h', 2, 20),
    ('reset', 'arrival_distance', '归位距离阈值', 'm', .1, 2),
]
