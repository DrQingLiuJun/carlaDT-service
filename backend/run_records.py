"""Fixed-schema per-run CSV data in a common rigid-body motion-capture frame."""
import csv
import json
import math
import re
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

from .coords import X_SCALE, Y_SCALE, Y_SIGN, map_to_body_mocap, map_to_mocap, display_frame

CARS = {'Rcar1': 'ego', 'Rcar2': 'obstacle-1', 'Rcar3': 'obstacle-2'}
FIELDS = ['time_s', 'wall_time_s', 'simulation_time_s', 'frame', 'car', 'virtual_valid', 'physical_valid', 'virtual_age_s', 'physical_age_s', 'controller_age_s']
FIELDS += [prefix + key for prefix in ('reference_', 'virtual_', 'physical_', 'physical_target_') for key in ('x_m', 'y_m', 'yaw_rad', 'speed_m_s', 'yaw_rate_rad_s')]
FIELDS += [prefix + key for prefix in ('virtual_', 'physical_') for key in ('desired_speed_m_s', 'linear_command_m_s', 'steering_command_rad', 'error_longitudinal_m', 'error_lateral_m', 'error_heading_rad')]
FIELDS += ['virtual_throttle', 'virtual_brake', 'virtual_steer_normalized', 'physical_driver_steer_rad', 'physical_angular_command_rad_s', 'physical_controller_active']
FIELDS += ['physical_cmd_linear_x', 'physical_cmd_linear_y', 'physical_cmd_angular_z']
FIELDS += [prefix + key for prefix in ('virtual_map_', 'reference_map_') for key in ('x_m', 'y_m', 'yaw_rad', 'speed_m_s')]


def number(value):
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) else None


def wrap(value):
    return (value + math.pi) % (2. * math.pi) - math.pi


def pose_values(pose, mapped=False):
    if not isinstance(pose, dict) or any(number(pose.get(key)) is None for key in ('x', 'y', 'yaw')):
        return {}
    x, y, yaw = (pose[key] for key in ('x', 'y', 'yaw'))
    if mapped:
        x, y, yaw = map_to_mocap(x, y, yaw)
    speed = number(pose.get('forward_speed', pose.get('v', pose.get('ref_vx', pose.get('speed')))))
    yaw_rate = number(pose.get('yaw_rate', pose.get('ref_vth')))
    return dict(x_m=x, y_m=y, yaw_rad=wrap(yaw), speed_m_s=speed / abs(X_SCALE) if mapped and speed is not None else speed, yaw_rate_rad_s=yaw_rate / Y_SIGN if mapped and yaw_rate is not None else yaw_rate)


def tracking_error(actual, reference):
    if not actual or not reference:
        return {}
    yaw = reference['yaw_rad']
    dx, dy = actual['x_m'] - reference['x_m'], actual['y_m'] - reference['y_m']
    return dict(error_longitudinal_m=dx * math.cos(yaw) + dy * math.sin(yaw), error_lateral_m=-dx * math.sin(yaw) + dy * math.cos(yaw), error_heading_rad=wrap(actual['yaw_rad'] - yaw))


class RunRecords:
    def __init__(self, root):
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.file, self.writer, self.info = None, None, None
        self.last_sample = -1.
        self.origin = 0.
        self.previous_physical = {}
        for manifest in self.root.glob('*/manifest.json'):
            try:
                info = json.loads(manifest.read_text())
                if info.get('status') == 'recording':
                    info.update(status='interrupted', end_reason='service_restart', ended_at=datetime.now(timezone.utc).isoformat())
                    manifest.write_text(json.dumps(info, ensure_ascii=False, indent=2))
            except (OSError, ValueError):
                pass

    @property
    def active(self):
        return self.file is not None

    def _manifest(self):
        path = self.root / self.info['id'] / 'manifest.json'
        temporary = path.with_suffix('.tmp')
        temporary.write_text(json.dumps(self.info, ensure_ascii=False, indent=2))
        temporary.replace(path)

    def start(self, config, actors):
        with self.lock:
            if self.active:
                raise ValueError('已有运行数据记录，请先停止当前运行')
            name = datetime.now().strftime('%Y%m%d-%H%M%S') + '-' + uuid.uuid4().hex[:6]
            folder = self.root / name
            folder.mkdir()
            self.origin, self.started_wall = time.monotonic(), time.time()
            self.last_sample, self.previous_physical = -1., {}
            self.seen_running=False
            self.info = dict(id=name, schema_version=1, status='recording', started_at=datetime.now(timezone.utc).isoformat(), ended_at=None, duration_s=0., samples=0, rows=0, config=config, actors=actors, cars=list(CARS), coordinate_frame='mocap_rigid_body_center', calibration=display_frame(), sample_interval_s=.1,
                             error_convention='actual_minus_reference_in_reference_heading', physical_error_reference='physical_target (virtual actual when synchronized)', missing_data='empty CSV cells; never zero-filled', virtual_native_units='CARLA map metres; speed map m/s', comparison_units='rigid-body mocap metres; rad; m/s')
            self.file = (folder / 'telemetry.csv').open('w', newline='', encoding='utf-8')
            self.writer = csv.DictWriter(self.file, fieldnames=FIELDS, extrasaction='raise')
            self.writer.writeheader()
            self.file.flush()
            self._manifest()
            return dict(self.info)

    def sample(self, snapshot, fleet, controllers=None, force=False, record_id=None):
        with self.lock:
            if not self.active or (record_id is not None and self.info['id'] != record_id):
                return
            clock, wall = time.monotonic(), time.time()
            elapsed = clock - self.origin
            if not force and elapsed - self.last_sample < .095:
                return
            self.last_sample = elapsed
            virtuals = {'ego': snapshot.get('virtual')}
            virtuals.update({row['id']: row for row in snapshot.get('obstacles', [])})
            physicals = {row['id']: row for row in fleet}
            telemetry = snapshot.get('vehicle_telemetry') or {}
            received = number(snapshot.get('received_at'))
            virtual_age = wall - received if received is not None else None
            self.seen_running=self.seen_running or snapshot.get('status')=='running'
            valid_virtual = self.seen_running and virtual_age is not None and 0 <= virtual_age < 1. and received >= self.started_wall and snapshot.get('status') in ('running', 'completed', 'stopping', 'stopped')
            for car, key in CARS.items():
                row = dict(time_s=round(elapsed, 6), wall_time_s=wall, simulation_time_s=number(snapshot.get('t')), frame=snapshot.get('frame'), car=car, virtual_valid=0, physical_valid=0, virtual_age_s=virtual_age)
                raw, details = virtuals.get(key), telemetry.get(key, {})
                virtual = pose_values(raw, mapped=True) if valid_virtual and self.info['config'].get('mode') != 'physical' else {}
                reference = pose_values(details.get('reference'), mapped=True) if virtual else {}
                row['virtual_valid'] = int(bool(virtual))
                for prefix, values in [('virtual_', virtual), ('reference_', reference), ('virtual_', tracking_error(virtual, reference))]:
                    row.update({prefix + key: value for key, value in values.items()})
                if virtual:
                    row.update(virtual_throttle=number(details.get('throttle')), virtual_brake=number(details.get('brake')), virtual_steer_normalized=number(details.get('steer')), virtual_steering_command_rad=number(details.get('steering_command_rad')) / Y_SIGN if number(details.get('steering_command_rad')) is not None else None)
                    desired = number(details.get('desired_speed_m_s'))
                    row['virtual_desired_speed_m_s'] = desired / abs(X_SCALE) if desired is not None else None
                    row['virtual_linear_command_m_s'] = row['virtual_desired_speed_m_s']
                    for prefix, source in [('virtual_map_', raw), ('reference_map_', details.get('reference') or {})]:
                        row.update({prefix + out: number(source.get(src)) for out, src in [('x_m', 'x'), ('y_m', 'y'), ('yaw_rad', 'yaw'), ('speed_m_s', 'v')]})
                physical = physicals.get(car) or {}
                stamp = number(physical.get('pose_timestamp'))
                age = wall - stamp if stamp is not None else None
                row['physical_age_s'] = age
                valid = physical.get('online') and physical.get('pose_valid') and age is not None and 0 <= age <= 2.
                actual = pose_values(dict(x=physical.get('mocap_x'), y=physical.get('mocap_y'), yaw=physical.get('mocap_yaw'), v=physical.get('v'))) if valid else {}
                if actual:
                    previous = self.previous_physical.get(car)
                    if previous and stamp > previous[0] and stamp - previous[0] <= 2.:
                        actual['yaw_rate_rad_s'] = wrap(actual['yaw_rad'] - previous[1]) / (stamp - previous[0])
                    elif previous and stamp == previous[0]:
                        actual['yaw_rate_rad_s'] = previous[2]
                    if not previous or stamp > previous[0]:
                        self.previous_physical[car] = stamp, actual['yaw_rad'], actual.get('yaw_rate_rad_s')
                controller = (controllers or {}).get(car) or {}
                age_control = wall - controller.get('received_at', 0.)
                status = controller.get('status') if physical.get('online') and 0 <= age_control < 1.5 else None
                row['controller_age_s'] = age_control if controller else None
                output = status.get('output', {}) if status else {}
                if actual and status and status.get('pose_valid') and number(status.get('measured_speed')) is not None:
                    actual['speed_m_s'] = number(status['measured_speed'])
                target = pose_values(status.get('target')) if status else {}
                if not target and virtual and self.info['config'].get('mode') == 'synchronized':
                    body_x, body_y, _ = map_to_body_mocap(raw['x'], raw['y'], raw['yaw'], car=car)
                    target = dict(virtual, x_m=body_x, y_m=body_y)
                row['physical_valid'] = int(bool(actual))
                for prefix, values in [('physical_', actual), ('physical_target_', target), ('physical_', tracking_error(actual, target))]:
                    row.update({prefix + key: value for key, value in values.items()})
                if status:
                    row.update(physical_controller_active=int(bool(status.get('active'))), physical_desired_speed_m_s=number(output.get('desired_linear', output.get('ref_vx'))), physical_linear_command_m_s=number(output.get('linear')), physical_steering_command_rad=number(output.get('steer')), physical_driver_steer_rad=number(output.get('driver_steer')), physical_angular_command_rad_s=number(output.get('angular')))
                    row.update({'physical_cmd_'+key:number(value) for key,value in (status.get('command') or {}).items() if key in ('linear_x','linear_y','angular_z')})
                self.writer.writerow(row)
            self.file.flush()
            self.info.update(samples=self.info['samples'] + 1, rows=self.info['rows'] + 3, duration_s=round(elapsed, 6))
            if self.info['samples'] % 10 == 1:
                self._manifest()

    def stop(self, reason='user_stop', record_id=None, detail=None):
        with self.lock:
            if not self.active or (record_id is not None and self.info['id'] != record_id):
                return None
            self.file.close()
            self.file, self.writer = None, None
            self.info.update(status='failed' if reason in ('start_failed', 'error', 'safety_stop') else 'saved', end_reason=reason, ended_at=datetime.now(timezone.utc).isoformat())
            if detail:
                self.info['end_detail'] = detail
            self._manifest()
            return dict(self.info)

    def listing(self):
        with self.lock:
            active = dict(self.info) if self.active else None
        out = []
        for path in self.root.glob('*/manifest.json'):
            try:
                info = active if active and active['id'] == path.parent.name else json.loads(path.read_text())
                out.append(info)
            except (OSError, ValueError):
                continue
        return sorted(out, key=lambda item: item['started_at'], reverse=True)

    def folder(self, name):
        if not re.fullmatch(r'\d{8}-\d{6}-[0-9a-f]{6}', name):
            raise ValueError('无效记录编号')
        folder = self.root / name
        if not (folder / 'manifest.json').is_file():
            raise FileNotFoundError(name)
        return folder

    def read(self, name, car='Rcar1'):
        if car not in CARS and car!='all':
            raise ValueError('未知车辆')
        with self.lock:
            folder = self.folder(name)
            active = self.active and self.info['id'] == name
            info = dict(self.info) if active else json.loads((folder / 'manifest.json').read_text())
        rows = []
        with (folder / 'telemetry.csv').open(newline='', encoding='utf-8') as handle:
            # Read only the header and rows covered by the manifest snapshot.
            for index, row in enumerate(csv.DictReader(handle)):
                if active and index >= info['rows']:
                    break
                if car != 'all' and row['car'] != car:
                    continue
                values = {key: float(value) if value not in ('', None) else None for key, value in row.items() if key != 'car'}
                if car == 'all':
                    values['car'] = row['car']
                rows.append(values)
        return info, rows
