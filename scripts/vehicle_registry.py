"""Read persisted vehicle overrides and scene presentation order."""
import json
import re
from pathlib import Path

BUILT_IN_CARS = ('Rcar1', 'Rcar2', 'Rcar3')
CAR_ID = re.compile(r'Rcar([1-9][0-9]{0,3})\Z')
REGISTRY_PATH = Path(__file__).with_name('enrolled_vehicles.json')
VRPN_PREFIX = '/vrpn_mocap/'


def read_configuration(path=REGISTRY_PATH):
    try:
        value = json.loads(path.read_text(encoding='utf-8'))
    except FileNotFoundError:
        value = {}
    if 'vehicles' not in value:
        value = {'vehicles': value}
    return {
        'vehicles': value['vehicles'],
        'hidden': value.get('hidden', []),
        'scene_order': value.get('scene_order', {}),
        'last_number': value.get('last_number', 3),
    }


def car_order(car):
    return int(CAR_ID.fullmatch(car)[1])


def next_car_id(configuration):
    ids = {*BUILT_IN_CARS, *configuration['vehicles'], *configuration['hidden']}
    return 'Rcar' + str(1 + max(configuration['last_number'], *map(car_order, ids)))


def default_pose(car):
    return f'{VRPN_PREFIX}{car}/pose'


def mocap_car_id(topic):
    if not isinstance(topic, str) or not topic.startswith(VRPN_PREFIX):
        return None
    car, separator, signal = topic[len(VRPN_PREFIX):].partition('/')
    return car if separator and signal and CAR_ID.fullmatch(car) else None
