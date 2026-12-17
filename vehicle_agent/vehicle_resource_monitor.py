"""Serve cached, read-only resource metrics for a physical Rcar."""
import argparse
import json
import re
import shutil
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path


def read_text(path):
    try:
        return Path(path).read_text()
    except (OSError, UnicodeError):
        return ''


def memory_values(text):
    return {key: int(value) * 1024 for key, value in
            re.findall(r'^(\w+):\s+(\d+)\s+kB', text, re.MULTILINE)}


def gpu_utilization(text):
    loads = [float(value) for value in re.findall(r'load\s*:\s*([\d.]+)%', text)]
    return sum(loads) / len(loads) if loads else None


class Sampler:
    def __init__(self, car, interval, gpu_path):
        self.car = car
        self.interval = interval
        self.gpu_path = gpu_path
        self.latest = (0., b'{}')
        self.previous_cpu = None

    def sample(self):
        with open('/proc/stat') as stat:
            counters = [int(value) for value in stat.readline().split()[1:9]]
        current = sum(counters), counters[3] + counters[4]
        cpu = None
        if self.previous_cpu and current[0] > self.previous_cpu[0]:
            elapsed = current[0] - self.previous_cpu[0]
            idle = current[1] - self.previous_cpu[1]
            cpu = round(max(0., min(100., 100. * (elapsed - idle) / elapsed)), 1)
        self.previous_cpu = current

        memory = memory_values(read_text('/proc/meminfo'))
        total = memory.get('MemTotal', 0)
        available = memory.get('MemAvailable', memory.get('MemFree', 0) +
                               memory.get('Buffers', 0) + memory.get('Cached', 0))
        used = max(0, total - available)
        disk = shutil.disk_usage('/')
        gpu = gpu_utilization(read_text(self.gpu_path))
        row = dict(car=self.car, t=round(time.time(), 3), source='vehicle',
                   cpu=cpu, gpu=round(gpu, 1) if gpu is not None else None,
                   memory_used=used, memory_total=total,
                   memory_percent=round(100. * used / total, 1) if total else None,
                   disk_used=disk.used, disk_total=disk.total,
                   disk_percent=round(100. * disk.used / disk.total, 1) if disk.total else None)
        body = json.dumps(row, separators=(',', ':'), allow_nan=False).encode('ascii')
        self.latest = (time.monotonic(), body)

    def loop(self):
        while True:
            next_sample = time.monotonic() + self.interval
            try:
                self.sample()
            except (OSError, ValueError, IndexError):
                pass
            time.sleep(max(0., next_sample - time.monotonic()))

    def snapshot(self):
        stamp, body = self.latest
        fresh = stamp > 0 and time.monotonic() - stamp <= max(6., self.interval * 3.)
        return (200, body) if fresh else (503, b'{}')


def serve(car, host, port, interval, gpu_path, collector):
    sampler = Sampler(car, interval, gpu_path)

    class Handler(BaseHTTPRequestHandler):
        timeout = 1.0

        def do_GET(self):
            if self.path.split('?', 1)[0] not in ('/resources', '/health'):
                self.send_error(404)
                return
            status, body = sampler.snapshot()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_):
            pass

    class ResourceServer(HTTPServer):
        def verify_request(self, request, client_address):
            return client_address[0] == collector

    with ResourceServer((host, port), Handler) as server:
        threading.Thread(target=sampler.loop, daemon=True).start()
        server.serve_forever()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--car', required=True)
    parser.add_argument('--host', required=True)
    parser.add_argument('--collector', required=True)
    parser.add_argument('--port', type=int, default=8792)
    parser.add_argument('--interval', type=float, default=2.)
    parser.add_argument('--gpu-load-path', default='/sys/kernel/debug/gc/load')
    options = parser.parse_args()
    if not re.fullmatch(r'Rcar[1-9][0-9]{0,3}', options.car):
        parser.error('--car must be an Rcar number')
    if not 1 <= options.interval <= 60:
        parser.error('--interval must be 1–60 seconds')
    serve(options.car, options.host, options.port, options.interval,
          options.gpu_load_path, options.collector)
