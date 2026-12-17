"""Native CARLA overhead camera for a single experiment recording."""
import math
import re
import threading
import time


class RunCamera:
    def __init__(self, world, carla, bounds, folder):
        import cv2
        import numpy as np

        self.folder = folder
        self.lock = threading.Lock()
        self.closed = False
        self.error = None
        self.last = 0.
        self.sensor = None
        x0, y0, x1, y1 = map(float, bounds)
        span = max(x1 - x0, (y1 - y0) * 1920 / 1080)
        # Lane geometry bounds exclude the board and the outer sidewalk.
        height = span * 1.12 / (2. * math.tan(math.radians(45.)))
        transform = carla.Transform(carla.Location(x=(x0 + x1) / 2, y=(y0 + y1) / 2, z=height),
                                    carla.Rotation(pitch=-90., yaw=-90.))
        blueprint = world.get_blueprint_library().find('sensor.camera.rgb')
        for key, value in {'image_size_x': '1920', 'image_size_y': '1080', 'fov': '90', 'sensor_tick': '0.05'}.items():
            blueprint.set_attribute(key, value)
        folder.mkdir(parents=True, exist_ok=True)
        self.sensor = world.spawn_actor(blueprint, transform)

        def capture(image):
            now = time.monotonic()
            with self.lock:
                if self.closed or self.error or now - self.last < .037:
                    return
                self.last = now
                try:
                    pixels = np.frombuffer(image.raw_data, dtype=np.uint8).reshape(image.height, image.width, 4)
                    ok, data = cv2.imencode('.jpg', pixels, [cv2.IMWRITE_JPEG_QUALITY, 87])
                    if not ok:
                        raise ValueError('CARLA 帧编码失败')
                    target = folder / ('%.6f.jpg' % now)
                    temporary = target.with_suffix('.tmp')
                    temporary.write_bytes(data.tobytes())
                    temporary.replace(target)
                except (OSError, ValueError, cv2.error) as exc:
                    self.error = str(exc)

        try:
            self.sensor.listen(capture)
        except RuntimeError:
            self.close()
            raise

    def close(self):
        with self.lock:
            self.closed = True
        if self.sensor and self.sensor.is_alive:
            self.sensor.stop()
            self.sensor.destroy()
        self.sensor = None
        return self.error


def frame_folder(runtime, record_id):
    if not re.fullmatch(r'\d{8}-\d{6}-[0-9a-f]{6}', record_id or ''):
        raise ValueError('无效视频记录编号')
    return runtime / 'run-records' / record_id / '.carla-frames'
