"""Per-run CSV with reference and measured positions at the vehicle center."""
import csv
import json
import math
import re
import threading
import time
import uuid
from .run_videos import finalize, map_frame
from datetime import datetime, timezone
from pathlib import Path

from .coords import GEOMETRIC_CENTER_FRAME, X_SCALE, Y_SCALE, Y_SIGN, map_to_mocap, rigid_to_center, display_frame
from scripts.vehicle_registry import CAR_ID, car_order

CARS = {'Rcar1': 'ego', 'Rcar2': 'obstacle-1', 'Rcar3': 'obstacle-2'}
FIELDS = ['time_s', 'wall_time_s', 'simulation_time_s', 'frame', 'car', 'virtual_valid', 'physical_valid', 'virtual_age_s', 'physical_age_s', 'controller_age_s']
FIELDS += [prefix + key for prefix in ('reference_', 'virtual_', 'physical_', 'physical_target_') for key in ('x_m', 'y_m', 'yaw_rad', 'speed_m_s', 'yaw_rate_rad_s')]
FIELDS += [prefix + key for prefix in ('virtual_', 'physical_') for key in ('desired_speed_m_s', 'linear_command_m_s', 'steering_command_rad', 'error_longitudinal_m', 'error_lateral_m', 'error_heading_rad')]
FIELDS += ['virtual_throttle', 'virtual_brake', 'virtual_steer_normalized', 'physical_driver_steer_rad', 'physical_angular_command_rad_s', 'physical_controller_active']
FIELDS += ['physical_cmd_linear_x', 'physical_cmd_linear_y', 'physical_cmd_angular_z']
FIELDS += ['physical_cmd_angular_z_normalized']
FIELDS += ['physical_steer_normalized', 'physical_target_age_s', 'physical_input_hold', 'physical_input_grace']
CONTROL_TERMS = ('linear_feedforward', 'yaw_feedforward', 'heading_feedback', 'lateral_feedback')
FIELDS += ['physical_' + term for term in CONTROL_TERMS]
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
        self.video = None
        for manifest in self.root.glob('*/manifest.json'):
            try:
                info = json.loads(manifest.read_text())
                if info.get('status') == 'recording':
                    info.update(status='interrupted', end_reason='service_restart', ended_at=datetime.now(timezone.utc).isoformat())
                    manifest.write_text(json.dumps(info, ensure_ascii=False, indent=2))
                if info.get('video_status') in ('recording', 'processing'):
                    info['video_status'] = 'interrupted'
                    manifest.write_text(json.dumps(info, ensure_ascii=False, indent=2))
            except (OSError, ValueError):
                pass

    @property
    def active(self):
        return self.file is not None

    def _manifest(self):
        self._write_manifest(self.info)

    def _write_manifest(self, info):
        path = self.root / info['id'] / 'manifest.json'
        temporary = path.with_suffix('.tmp')
        temporary.write_text(json.dumps(info, ensure_ascii=False, indent=2), encoding='utf-8')
        temporary.replace(path)

    @staticmethod
    def new_id():
        return datetime.now().strftime('%Y%m%d-%H%M%S') + '-' + uuid.uuid4().hex[:6]

    def start(self, config, actors, fleet=None, *, video=None):
        with self.lock:
            if self.active:
                raise ValueError('已有运行数据记录，请先停止当前运行')
            name = video['id'] if video else self.new_id()
            folder = self.root / name
            folder.mkdir(exist_ok=bool(video))
            self.origin, self.started_wall = time.monotonic(), time.time()
            self.last_sample, self.previous_physical = -1., {}
            self.seen_running=False
            cars = set(CARS) if fleet is None or config.get('mode') != 'physical' else set()
            cars.update(actor['id'] for actor in actors if CAR_ID.fullmatch(actor['id']))
            if fleet is not None and config.get('mode') != 'virtual':
                cars.update(v['id'] for v in fleet if CAR_ID.fullmatch(v['id']))
            self.info = dict(id=name, schema_version=1, status='recording', started_at=datetime.now(timezone.utc).isoformat(), ended_at=None, duration_s=0., samples=0, rows=0, config=config, actors=actors, cars=sorted(cars, key=car_order), coordinate_frame=GEOMETRIC_CENTER_FRAME, calibration=display_frame(), sample_interval_s=.1,
                             error_convention='actual_minus_reference_in_reference_heading', physical_error_reference='physical_target (virtual actual when synchronized)', missing_data='empty CSV cells; never zero-filled', virtual_native_units='CARLA map metres; speed map m/s', comparison_units='geometric-center mocap metres; rad; m/s')
            self.file = (folder / 'telemetry.csv').open('w', newline='', encoding='utf-8')
            self.writer = csv.DictWriter(self.file, fieldnames=FIELDS, extrasaction='raise')
            self.writer.writeheader()
            self.file.flush()
            if video:
                self.info['video_status'] = 'recording'
                self.video = dict(video, stream=(folder / '.map-timeline.jsonl').open('w', encoding='utf-8'), routes={})
                self._video_sample(video['snapshot'], 0.)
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
            for car in self.info['cars']:
                key = CARS.get(car, car)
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
                    actual['x_m'], actual['y_m'] = rigid_to_center(car, actual['x_m'], actual['y_m'], actual['yaw_rad'])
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
                if target and status.get('tracking_pose_frame') != GEOMETRIC_CENTER_FRAME:
                    target['x_m'], target['y_m'] = rigid_to_center(car, target['x_m'], target['y_m'], target['yaw_rad'])
                if not target and virtual and self.info['config'].get('mode') == 'synchronized':
                    target = dict(virtual)
                row['physical_valid'] = int(bool(actual))
                for prefix, values in [('physical_', actual), ('physical_target_', target), ('physical_', tracking_error(actual, target))]:
                    row.update({prefix + key: value for key, value in values.items()})
                if status:
                    row.update(physical_controller_active=int(bool(status.get('active'))), physical_desired_speed_m_s=number(output.get('desired_linear', output.get('ref_vx'))), physical_linear_command_m_s=number(output.get('linear')), physical_steering_command_rad=number(output.get('steer')), physical_driver_steer_rad=number(output.get('driver_steer')), physical_angular_command_rad_s=number(output.get('angular')))
                    row.update(physical_steer_normalized=number(output.get('steering_normalized')), physical_target_age_s=number(status.get('target_age')), physical_input_hold=int(bool(status.get('recovery_required') or status.get('hold_ack'))), physical_input_grace=int(status.get('reason') == 'tracking_stale_input'))
                    row.update({'physical_' + term: number(output.get(term)) for term in CONTROL_TERMS})
                    row.update({'physical_cmd_'+key:number(value) for key,value in (status.get('command') or {}).items() if key in ('linear_x','linear_y','angular_z')})
                    if status.get('angular_z_representation') == 'normalized_steering':
                        row['physical_cmd_angular_z_normalized'] = row.get('physical_cmd_angular_z')
                self.writer.writerow(row)
            self.file.flush()
            if self.video:
                self._video_sample(snapshot, elapsed)
            self.info.update(samples=self.info['samples'] + 1, rows=self.info['rows'] + len(self.info['cars']), duration_s=round(elapsed, 6))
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
            video, self.video = self.video, None
            if video:
                video['stream'].close()
                self.info['video_status'] = 'processing'
            self._manifest()
            if video:
                threading.Thread(target=self._finish_video, args=(dict(self.info), self.origin, video), daemon=True).start()
            return dict(self.info)

    def _video_sample(self, snapshot, elapsed):
        video = self.video
        for key in ('reference_routes', 'planned_starts', 'planned_goals'):
            if snapshot.get(key):
                video['routes'][key] = snapshot[key]
        try:
            video['stream'].write(json.dumps(map_frame(snapshot, elapsed), separators=(',', ':')) + '\n')
        except OSError as exc:
            video['map_error'] = str(exc)

    def _finish_video(self, info, origin, video):
        camera_error = video.get('camera_error')
        try:
            camera_error = video['stop_camera'](info['id']).get('error') or camera_error
        except (ValueError, OSError) as exc:
            camera_error = camera_error or str(exc)
        folder = self.root / info['id']
        try:
            files, errors = finalize(folder, info, origin, video['map'], video['routes'], camera_error)
        except Exception as exc:
            files, errors = {}, {'video': str(exc)[:200]}
        if video.get('map_error'):
            errors['map'] = video['map_error']
        info.update(videos=files, video_errors=errors, video_status='saved' if len(files) == 2 and not errors else 'partial' if files else 'failed')
        with self.lock:
            self._write_manifest(info)
            if self.info['id'] == info['id']:
                self.info = info

    def video_file(self, name, kind):
        if kind not in ('CARLA', 'map'):
            raise ValueError('无效视频类型')
        folder = self.folder(name)
        info = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
        filename = (info.get('videos') or {}).get(kind)
        if not filename or not re.fullmatch(r'\d{8}-\d{6}-' + kind + r'\.mp4', filename) or not (folder / filename).is_file():
            raise FileNotFoundError('视频尚未生成')
        return folder / filename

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
        with self.lock:
            folder = self.folder(name)
            active = self.active and self.info['id'] == name
            info = dict(self.info) if active else json.loads((folder / 'manifest.json').read_text())
        if car != 'all' and car not in info.get('cars', CARS):
            raise ValueError('该运行记录不包含此车辆')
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
