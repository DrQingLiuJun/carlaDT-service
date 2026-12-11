# coding=utf-8
"""车端摄像头 → 浏览器 的 WebRTC 网关。

数据流：
    车端 OpenCV 采集 → HTTP MJPEG (:8080/video)
    → 本模块的单连接拉流线程（每台车只拉一路，多个浏览器共享）
    → aiortc VideoStreamTrack（VP8/H264）
    → 浏览器「场景画面」面板的 <video>

优先保证流畅：只拉一路、只解码一次、固定 20fps 输出，
浏览器侧无需任何插件。
"""
import asyncio
import logging
import threading
import time
from typing import Dict, Optional

import av
from aiortc import RTCPeerConnection, RTCSessionDescription, VideoStreamTrack

LOG = logging.getLogger('camera_relay')

CAR_URLS = {
    'Rcar1': 'http://192.168.31.222:8080/video',
    'Rcar2': 'http://192.168.31.223:8080/video',
    'Rcar3': 'http://192.168.31.206:8080/video',
}
FPS = 20


class MjpegFeed:
    """后台线程拉取车端 MJPEG，只保留最新一帧。"""

    def __init__(self, name: str, url: str):
        self.name = name
        self.url = url
        self.latest: Optional[bytes] = None
        self.stamp = 0.0
        self.error: Optional[str] = None
        self.reconnects = 0
        self.last_use = 0.0      # 最后一次有浏览器在看
        self._stop = False
        threading.Thread(target=self._loop, daemon=True).start()

    def touch(self):
        self.last_use = time.time()

    def _loop(self):
        import urllib.request
        while not self._stop:
            try:
                request = urllib.request.Request(self.url, headers={'User-Agent': 'carladt-relay'})
                with urllib.request.urlopen(request, timeout=20) as response:
                    self.error = None
                    buffer = b''
                    while not self._stop:
                        # 15 秒无人观看就断开，让车端摄像头停下来省电
                        if self.last_use and time.time() - self.last_use > 15:
                            raise TimeoutError('idle')
                        chunk = response.read(8192)
                        if not chunk:
                            break
                        buffer += chunk
                        while True:
                            start = buffer.find(b'\xff\xd8')
                            end = buffer.find(b'\xff\xd9', start + 2) if start >= 0 else -1
                            if start < 0 or end < 0:
                                break
                            jpeg = buffer[start:end + 2]
                            buffer = buffer[end + 2:]
                            self.latest = jpeg
                            self.stamp = time.time()
                        if len(buffer) > 4_000_000:
                            buffer = b''
            except Exception as exc:                      # 断线重连
                self.error = str(exc)[:120]
                self.reconnects += 1
                time.sleep(0.8)

    def stop(self):
        self._stop = True


class MjpegTrack(VideoStreamTrack):
    """把最新 MJPEG 帧按固定帧率喂给 WebRTC。"""

    kind = 'video'

    def __init__(self, feed: MjpegFeed):
        super().__init__()
        self.feed = feed
        self.interval = 1.0 / FPS
        self._codec = av.CodecContext.create('mjpeg', 'r')
        self._sent = 0
        self._last_frame = None

    async def recv(self):
        self.feed.touch()
        await asyncio.sleep(self.interval)
        jpeg = self.feed.latest
        frame = None
        if jpeg is not None:
            try:
                for decoded in self._codec.decode(av.Packet(jpeg)):
                    frame = decoded
            except Exception:
                # 解码器状态异常时重建，避免一路卡死
                try:
                    self._codec = av.CodecContext.create('mjpeg', 'r')
                    for decoded in self._codec.decode(av.Packet(jpeg)):
                        frame = decoded
                except Exception:
                    frame = None
        if frame is None:
            frame = self._last_frame
        if frame is None:
            raise asyncio.CancelledError('车端暂无画面')
        self._last_frame = frame
        frame = frame.reformat(format='yuv420p')
        self._sent += 1
        STATS['frames_sent'] += 1
        frame.pts = int(self._sent * 1_000_000 / FPS)
        return frame


STATS = {'offers': 0, 'frames_sent': 0, 'last_offer': 0.0}

FEEDS: Dict[str, MjpegFeed] = {}
FEEDS_LOCK = threading.Lock()


def get_feed(name: str) -> Optional[MjpegFeed]:
    url = CAR_URLS.get(name)
    if not url:
        return None
    with FEEDS_LOCK:
        feed = FEEDS.get(name)
        if feed is None:
            feed = MjpegFeed(name, url)
            FEEDS[name] = feed
        return feed


async def create_answer(offer_sdp: str, offer_type: str, name: str):
    """浏览器发来 offer，返回 answer（含单条视频轨）。"""
    feed = get_feed(name)
    if feed is None:
        raise ValueError('未知车辆：' + str(name))
    STATS['offers'] += 1
    STATS['last_offer'] = time.time()
    pc = RTCPeerConnection()
    pc.addTrack(MjpegTrack(feed))

    @pc.on('connectionstatechange')
    def _state():
        if pc.connectionState in ('failed', 'closed'):
            asyncio.ensure_future(pc.close())

    await pc.setRemoteDescription(RTCSessionDescription(sdp=offer_sdp, type=offer_type))
    answer = await pc.createAnswer()
    await pc.setLocalDescription(answer)
    return pc, pc.localDescription.sdp, pc.localDescription.type


def status():
    with FEEDS_LOCK:
        items = list(FEEDS.items())
    out = []
    for name, feed in items:
        age = time.time() - feed.stamp if feed.stamp else None
        out.append(dict(car=name, url=feed.url, online=bool(feed.latest) and (age or 99) < 3.0,
                        age=round(age, 2) if age is not None else None,
                        reconnects=feed.reconnects, error=feed.error))
    return dict(cars=out, stats=dict(STATS, last_offer_age=round(time.time()-STATS['last_offer'],1) if STATS['last_offer'] else None))
