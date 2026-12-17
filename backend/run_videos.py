"""Render the two experiment videos on the CSV recording clock."""
from bisect import bisect_right
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import shutil
import subprocess


WIDTH, HEIGHT, FPS = 1920, 1080, 25
ROOT = Path(__file__).resolve().parents[1]
VIRTUAL, PHYSICAL, REFERENCE = '#6ba5ff', '#f3a25b', '#69cf9b'
ACTOR_NAMES = {'ego': 'Rcar1', 'obstacle-1': 'Rcar2', 'obstacle-2': 'Rcar3'}
PHYSICAL_OUTLINE = ((-.5, .37246), (-.49859, -.5), (.43829, -.5), (.5, -.13726), (.5, .13725), (.43752, .49848), (-.4964, .5), (-.5, .49454))
SVG_RASTERIZER = '''
import sys
import cairo
import gi
gi.require_version('Rsvg', '2.0')
from gi.repository import Rsvg

width, height = map(int, sys.argv[1:])
# Older librsvg versions resolve SVG 1.1 xlink references only.
svg = sys.stdin.buffer.read().replace(b'<svg ', b'<svg xmlns:xlink="http://www.w3.org/1999/xlink" ', 1)
handle = Rsvg.Handle.new_from_data(svg.replace(b' href=', b' xlink:href='))
dimensions = handle.get_dimensions()
surface = cairo.ImageSurface(cairo.FORMAT_ARGB32, width, height)
context = cairo.Context(surface)
scale = min(width / dimensions.width, height / dimensions.height)
context.scale(scale, scale)
if not handle.render_cairo(context):
    raise ValueError('SVG rendering failed')
surface.write_to_png(sys.stdout.buffer)
'''


def video_name(info, kind):
    local = datetime.fromisoformat(info['started_at']).astimezone(timezone(timedelta(hours=8)))
    return local.strftime('%Y%m%d-%H%M%S') + '-' + kind + '.mp4'


def map_frame(snapshot, elapsed):
    virtual = {'ego': snapshot['virtual']} if snapshot.get('virtual') else {}
    virtual.update({v['id']: v for v in snapshot.get('obstacles', ())})
    physical = {v['id']: v for v in snapshot.get('physical_fleet', ()) if v.get('pose_valid')}
    fields = ('x', 'y', 'yaw', 'length', 'width')
    return dict(t=elapsed, v={k: [v.get(f) for f in fields] for k, v in virtual.items()},
                p={k: [v.get(f) for f in fields] for k, v in physical.items()})


class MapRenderer:
    def __init__(self, document, info, route_data):
        from PIL import Image, ImageDraw, ImageFont

        self.draw = lambda image: ImageDraw.Draw(image, 'RGBA')
        self.mode = info['config']['mode']
        self.actors = info['actors']
        self.routes = route_data.get('reference_routes') or {}
        self.planned = [route_data.get('planned_starts') or {}, route_data.get('planned_goals') or {}]
        self.trails = {'v': {}, 'p': {}}
        self.background = Image.new('RGB', (WIDTH, HEIGHT), '#111923')
        self.font = ImageFont.truetype(str(ROOT / 'frontend/public/fonts/SourceHanSansSC-Regular.otf'), 22)
        haut = document['name'] == 'HAUT_Map'
        bounds = (-1027 / 14.8, -366.8 / 14.8, 1021 / 14.8, 352.2 / 14.8) if haut else document['bbox']
        x0, y0, x1, y1 = bounds
        self.scale = min((WIDTH - 36) / max(.01, x1 - x0), (HEIGHT - 76) / max(.01, y1 - y0))
        self.x_offset = (WIDTH - (x1 + x0) * self.scale) / 2
        self.y_offset = (HEIGHT - 38 - (y1 + y0) * self.scale) / 2
        if haut:
            import io
            size = (round((x1 - x0) * self.scale), round((y1 - y0) * self.scale))
            svg = ROOT / 'frontend/public/maps/haut-visual.svg'
            try:
                data = subprocess.check_output(['/usr/bin/python3', '-c', SVG_RASTERIZER, *map(str, size)], input=svg.read_bytes(), stderr=subprocess.PIPE, timeout=15)
                base = Image.open(io.BytesIO(data)).convert('RGBA')
                self.background.paste(base, tuple(map(round, self.point((x0, y0)))), base)
                return
            except (OSError, subprocess.SubprocessError):
                pass
        draw = self.draw(self.background)
        for lane in sorted(document.get('lanes') or (), key=lambda l: l['type'] == 'Driving'):
            if len(lane.get('polygon') or ()) >= 3:
                draw.polygon([self.point(p) for p in lane['polygon']], fill='#354150' if lane['type'] == 'Driving' else '#26332f')
        for lane in document.get('lanes') or ():
            if lane['type'] == 'Driving':
                for marking in lane.get('markings') or ():
                    self.line(draw, marking.get('points') or (), '#b8c3ce', 2, 'Broken' in marking.get('type', ''))
        for walk in document.get('crosswalks') or ():
            if len(walk) >= 3:
                draw.polygon([self.point(p) for p in walk], outline='#d7dce1', width=2)

    def point(self, xy):
        return xy[0] * self.scale + self.x_offset, xy[1] * self.scale + self.y_offset

    def line(self, draw, points, color, width, dashed=False):
        screen = [self.point(p) for p in points]
        if len(screen) < 2:
            return
        if not dashed:
            draw.line(screen, fill=color, width=width, joint='curve')
            return
        phase = 0.
        for a, b in zip(screen, screen[1:]):
            distance = math.hypot(b[0] - a[0], b[1] - a[1])
            offset = 0.
            while offset < distance:
                size = min(distance - offset, (7. if phase < 7. else 12.) - phase)
                if phase < 7.:
                    draw.line([tuple(p + (q - p) * s / distance for p, q in zip(a, b)) for s in (offset, offset + size)], fill=color, width=width)
                offset += size
                phase = (phase + size) % 12.

    def arrow(self, draw, point, yaw, goal):
        ax, ay = point
        direction = complex(math.cos(yaw), math.sin(yaw))
        origin = complex(ax, ay)
        tip = origin + 42 * direction
        draw.ellipse((ax - 4, ay - 4, ax + 4, ay + 4), fill=None if goal else REFERENCE, outline=REFERENCE, width=2)
        draw.line([(ax + 4 * direction.real, ay + 4 * direction.imag), (tip.real, tip.imag)], fill=REFERENCE, width=3)
        ends = [tip + direction * complex(-9, sign * 6) for sign in (-1, 1)]
        draw.line([(ends[0].real, ends[0].imag), (tip.real, tip.imag), (ends[1].real, ends[1].imag)], fill=REFERENCE, width=3)

    def vehicle(self, draw, pose, color, name):
        x, y, yaw, length, width = pose
        if any(v is None or not math.isfinite(v) for v in (x, y, yaw)):
            return
        center = complex(*self.point((x, y)))
        axis = complex(math.cos(yaw), math.sin(yaw))
        length = max(16, (length or 4.3) * self.scale)
        width = max(12, (width or 3.1) * self.scale)
        def rotated(points):
            corners = [center + axis * complex(a * length, b * width) for a, b in points]
            return [(p.real, p.imag) for p in corners]

        physical = color == PHYSICAL
        outline = PHYSICAL_OUTLINE if physical else ((-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5))
        fill = color + 'c7' if physical and self.mode == 'synchronized' else color
        draw.polygon(rotated(outline), fill=fill, outline='#263548', width=2)
        draw.polygon(rotated(((-.12, -.35), (.23, -.35), (.23, .35), (-.12, .35))), fill='#17202ecc')
        draw.line(rotated(((.31, -.27), (.40, 0), (.31, .27))), fill='#ffffff', width=2)
        draw.text((center.real + 10, center.imag + (-24 if physical else 12)), name, font=self.font, fill=color, stroke_width=2, stroke_fill='#111923')

    def render(self, frame):
        image = self.background.copy()
        draw = self.draw(image)
        if self.mode != 'physical':
            for points in self.routes.values():
                self.line(draw, points, REFERENCE, 4)
        for source, color in (('v', VIRTUAL), ('p', PHYSICAL)):
            if (source == 'v' and self.mode == 'physical') or (source == 'p' and self.mode == 'virtual'):
                continue
            for key, pose in frame[source].items():
                if None not in pose[:2]:
                    trail = self.trails[source].setdefault(key, [])
                    if not trail or math.dist(trail[-1], pose[:2]) > .025:
                        trail.append(pose[:2])
            for points in self.trails[source].values():
                self.line(draw, points, color, 3, dashed=source == 'p')
        if self.mode != 'physical':
            for actor in self.actors:
                if actor['id'] not in frame['v'] and actor['id'] not in self.routes:
                    continue
                for goal, (fields, resolved) in enumerate(zip((('x', 'y', 'yaw'), ('goal_x', 'goal_y', 'goal_yaw')), self.planned)):
                    x, y, yaw = (resolved.get(actor['id']) or {}).get('actual') or [actor[k] for k in fields]
                    self.arrow(draw, self.point((x, y)), math.radians(yaw), bool(goal))
        for source, color in (('v', VIRTUAL), ('p', PHYSICAL)):
            if (source == 'v' and self.mode == 'physical') or (source == 'p' and self.mode == 'virtual'):
                continue
            for key, pose in frame[source].items():
                self.vehicle(draw, pose, color, ACTOR_NAMES.get(key, key))
        legend = [('CARLA 虚拟车 / 轨迹', VIRTUAL), ('ROS 物理车 / 轨迹', PHYSICAL), ('参考轨迹 / 起终点', REFERENCE)]
        x, y = 22, HEIGHT - 42
        for label, color in legend:
            draw.line([(x, y + 13), (x + 29, y + 13)], fill=color, width=4)
            draw.text((x + 39, y), label, font=self.font, fill='#e2eaf4')
            x += int(draw.textlength(label, font=self.font)) + 72
        return image


def encode(frames, duration, destination):
    """Resample to CFR, holding the last available frame on capture gaps."""
    ticks = max(1, round(duration * FPS))
    times = [t for t, _ in frames]
    timeline = destination.with_suffix('.ffconcat')
    temporary = destination.with_suffix('.part.mp4')
    segments = []
    for index in range(ticks):
        path = frames[max(0, bisect_right(times, index / FPS + 1e-7) - 1)][1]
        if segments and segments[-1][0] == path:
            segments[-1][1] += 1
        else:
            segments.append([path, 1])
    # Paths are internally generated numeric filenames within the recording.
    with timeline.open('w', encoding='utf-8') as handle:
        handle.write('ffconcat version 1.0\n')
        for path, count in segments:
            handle.write(f"file '{path.relative_to(destination.parent).as_posix()}'\nduration {count / FPS:.8f}\n")
        handle.write(f"file '{segments[-1][0].relative_to(destination.parent).as_posix()}'\n")
    try:
        command = ['ffmpeg', '-nostdin', '-loglevel', 'error', '-y', '-f', 'concat', '-safe', '0', '-i', str(timeline),
                   '-vf', f'fps={FPS},setsar=1', '-frames:v', str(ticks), '-c:v', 'libx264', '-preset', 'veryfast',
                   '-crf', '18', '-pix_fmt', 'yuv420p', '-threads', '2', '-movflags', '+faststart', str(temporary)]
        subprocess.run(command, check=True, capture_output=True, timeout=max(60., duration * 5.))
        temporary.replace(destination)
    finally:
        temporary.unlink(missing_ok=True)
        timeline.unlink(missing_ok=True)


def finalize(folder, info, origin, document, route_data, camera_error):
    duration = info['duration_s']
    videos, errors = {}, {}
    cache, capture = folder / '.map-frames', folder / '.carla-frames'
    try:
        for kind in ('CARLA', 'map'):
            try:
                if kind == 'CARLA':
                    frames = sorted((float(p.stem) - origin, p) for p in capture.glob('*.jpg') if float(p.stem) - origin <= duration)
                    if not frames:
                        raise ValueError(camera_error or 'CARLA 相机未收到画面')
                    # Keep only the nearest frame before the recording began.
                    before = [f for f in frames if f[0] < 0.]
                    frames = before[-1:] + [f for f in frames if f[0] >= 0.]
                    if camera_error:
                        errors[kind] = camera_error[:200]
                else:
                    cache.mkdir(exist_ok=True)
                    renderer = MapRenderer(document, info, route_data)
                    frames = []
                    with (folder / '.map-timeline.jsonl').open(encoding='utf-8') as stream:
                        for index, line in enumerate(stream):
                            frame = json.loads(line)
                            path = cache / f'{index}.jpg'
                            renderer.render(frame).save(path, quality=92, subsampling=0)
                            frames.append((frame['t'], path))
                    if not frames:
                        raise ValueError('未收到地图帧')
                name = video_name(info, kind)
                encode(frames, duration, folder / name)
                videos[kind] = name
            except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as exc:
                errors[kind] = str(exc)[:200]
    finally:
        for directory in (cache, capture):
            if directory.is_dir():
                shutil.rmtree(directory)
        (folder / '.map-timeline.jsonl').unlink(missing_ok=True)
    return videos, errors
