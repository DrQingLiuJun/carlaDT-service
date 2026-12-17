import asyncio
import ipaddress
import logging
import time
from pathlib import Path


class FleetRecovery:
    def __init__(self, session):
        self.session = session
        self.lock = asyncio.Lock()
        self.since = {}
        self.retry = {}
        self.bridge_after = 0
        self.manual_until = 0

    def busy(self):
        s = self.session
        return time.monotonic() < self.manual_until or s.start_request or s.tracking() or s.snapshot().get('status') in ('running','resetting','preparing','stopping','manual')

    async def command(self, *args):
        proc = await asyncio.create_subprocess_exec(*args, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
        try:
            out, err = await asyncio.wait_for(proc.communicate(), 12)
        except (TimeoutError, asyncio.CancelledError):
            if proc.returncode is None:
                proc.kill()
                await proc.wait()
            raise
        if proc.returncode:
            logging.warning('fleet recovery %s: %s %s', args[-1], out[:120], err[:160])
            return 'failed'
        return out.decode().strip()

    async def connect(self, manual=False):
        if self.lock.locked():
            return '正在连接，请稍候'
        async with self.lock:
            rows = [r for r in self.session.fleet.snapshot()['vehicles'] if r['ping']]
            if not rows:
                self.since.clear()
                return '没有可连接的在线车辆'
            now = time.monotonic()
            missing = {(r['host'], kind) for r in rows for kind, bad in [('battery', r['battery'] is None), ('pose', not r['pose_valid'])] if bad}
            self.since = {k:self.since.get(k, now) for k in missing}
            due = [k for k in missing if manual or (now-self.since[k] >= 10 and now >= self.retry.get(k, 0))]
            if not due:
                return '在线车辆数据正常' if not missing else '等待数据更新'
            if self.busy():
                return '车辆控制中，暂缓重连'
            for key in due:
                self.retry[key] = now + 60
            notes = []
            if any(kind == 'pose' for _,kind in due):
                try:
                    _, writer = await asyncio.wait_for(asyncio.open_connection('192.168.31.31', 3883), 2)
                    writer.close()
                except OSError:
                    notes.append('星影 VRPN 3883 未连通，请开启动捕输出')
            ssh = Path.home()/'.ssh'
            async def ensure(host, kind):
                if self.busy():
                    return 'busy'
                return await self.command('ssh','-o','BatchMode=yes','-o','ConnectTimeout=4','-o','StrictHostKeyChecking=yes','-o',f'UserKnownHostsFile={ssh}/fleet_hosts17','-i',str(ssh/'fleet_recover17'),'sunrise@'+str(ipaddress.IPv4Address(host)),kind)
            results = await asyncio.gather(*(ensure(*k) for k in due), return_exceptions=True)
            for (host,kind), result in zip(due,results):
                if isinstance(result, Exception) or result == 'failed':
                    notes.append(host+' 服务检查失败')
            if all(r['battery'] is None for r in rows) and any(k == 'battery' for _,k in due) and now >= self.bridge_after and not self.busy():
                if all(r['battery'] is None for r in self.session.fleet.snapshot()['vehicles'] if r['ping']):
                    self.bridge_after = now + 180
                    if await self.command('docker','restart','-t','3','carladt-fleet') == 'failed':
                        notes.append('ROS 桥恢复失败')
            if manual:
                await asyncio.sleep(4)
                pending = [r['id']+(' 电量' if r['battery'] is None else '')+(' 位姿' if not r['pose_valid'] else '') for r in self.session.fleet.snapshot()['vehicles'] if r['ping'] and (r['battery'] is None or not r['pose_valid'])]
                if pending:
                    notes.append('仍缺少：'+'、'.join(pending))
            return '；'.join(notes) or '在线车辆数据正常'

    async def watch(self):
        while True:
            await asyncio.sleep(4)
            try:
                await self.connect()
            except Exception:
                logging.exception('fleet recovery failed')
