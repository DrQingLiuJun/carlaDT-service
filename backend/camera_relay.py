"""Proxy local signaling to the vehicle. WebRTC media goes directly to the viewer."""
import asyncio
import json
from urllib.request import Request, urlopen

async def request(host, path, method="GET", payload=None):
    def send():
        data = json.dumps(payload).encode() if payload is not None else None
        req = Request(f"http://{host}:8080{path}", method=method, data=data, headers={"Content-Type": "application/json"})
        with urlopen(req, timeout=4) as response:
            return json.load(response) if response.status != 204 else None
    return await asyncio.to_thread(send)


async def status(vehicles):
    async def probe(car, host):
        try:
            return dict(await request(host, "/status"), car=car)
        except (ValueError, OSError):
            return dict(car=car, device=False, encoding=False, error="车端相机服务不可达")
    return {"cars": await asyncio.gather(*(probe(v['id'], v['host']) for v in vehicles if v.get('host')))}
