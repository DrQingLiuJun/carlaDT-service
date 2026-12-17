"""Serve the RDK X5 camera as a shared hardware H.264 WebRTC stream."""
import argparse
import asyncio
from fractions import Fraction
import logging
import os
from pathlib import Path
import re
import struct
import sys
import time
import uuid

from aiohttp import web
import av
from aiortc import RTCConfiguration, RTCPeerConnection, RTCRtpSender, RTCSessionDescription, VideoStreamTrack
from aiortc.mediastreams import MediaStreamError

LOG = logging.getLogger("carladt-camera")
WIDTH, HEIGHT, FPS, KBPS = 1280, 720, 25, 2000
NAL_START = re.compile(rb"\x00\x00(?:\x00)?\x01")


class Camera:
    def __init__(self, device, encoder):
        self.device, self.encoder = device, encoder
        self.condition = asyncio.Condition()
        self.frame = None
        self.sequence = 0
        self.users = 0
        self.task = None
        self.reset_lock = asyncio.Lock()
        self.encoding = False
        self.error = None

    def capture_device(self):
        if self.device:
            return Path(self.device) if Path(self.device).exists() else None
        devices = sorted(Path("/dev/v4l/by-id").glob("usb-*-video-index0"))
        return next((device for device in devices if device.exists()), None)

    async def subscribe(self):
        async with self.reset_lock:
            self.users += 1
            if self.task is None:
                self.task = asyncio.create_task(self.produce())

    async def unsubscribe(self):
        async with self.reset_lock:
            self.users -= 1
            if not self.users and self.task:
                self.task.cancel()
                await asyncio.gather(self.task, return_exceptions=True)
                self.task = self.frame = None

    async def produce(self):
        while self.users:
            capture = encoder = None
            read_fd, write_fd = os.pipe()
            try:
                device = self.capture_device()
                if device is None:
                    raise OSError("Camera device is unavailable")
                capture = await asyncio.create_subprocess_exec(
                    sys.executable, str(Path(__file__).with_name("capture_nv12.py")), str(device),
                    str(WIDTH), str(HEIGHT), str(FPS), stdout=write_fd)
                encoder = await asyncio.create_subprocess_exec(
                    self.encoder, str(WIDTH), str(HEIGHT), str(FPS), str(KBPS), stdin=read_fd, stdout=asyncio.subprocess.PIPE)
                self.encoding = True
                self.error = None
                while self.users:
                    size = struct.unpack("!I", await asyncio.wait_for(encoder.stdout.readexactly(4), 3))[0]
                    if not 0 < size <= WIDTH * HEIGHT * 2:
                        raise ValueError("Invalid H.264 frame size")
                    data = await asyncio.wait_for(encoder.stdout.readexactly(size), 2)
                    key = any(data[m.end()] & 31 == 5 for m in NAL_START.finditer(data) if m.end() < len(data))
                    async with self.condition:
                        if not self.users:
                            break
                        self.sequence += 1
                        self.frame = (self.sequence, data, key, int(time.monotonic() * 90000))
                        self.condition.notify_all()
            except (OSError, ValueError, TimeoutError, asyncio.IncompleteReadError) as exc:
                self.error = str(exc) or type(exc).__name__
                LOG.warning("Camera pipeline interrupted: %s", self.error)
            finally:
                self.encoding = False
                self.frame = None
                os.close(read_fd)
                os.close(write_fd)
                for child in (capture, encoder):
                    if child is not None and child.returncode is None:
                        try:
                            child.kill()
                        except ProcessLookupError:
                            pass
                await asyncio.gather(*(child.communicate() for child in (capture, encoder) if child is not None))
            if self.users:
                await asyncio.sleep(1)


class CameraTrack(VideoStreamTrack):
    def __init__(self, camera):
        super().__init__()
        self.camera = camera
        self.subscribed = False
        self.sequence = 0

    async def recv(self):
        if self.readyState != "live":
            raise MediaStreamError
        if not self.subscribed:
            await self.camera.subscribe()
            if self.readyState != "live":
                await self.camera.unsubscribe()
                raise MediaStreamError
            self.subscribed = True
        number = self.sequence
        while True:
            async with self.camera.condition:
                await self.camera.condition.wait_for(lambda: self.camera.frame and self.camera.frame[0] > number)
                number, data, key, pts = self.camera.frame
            if key or self.sequence and number == self.sequence + 1:
                self.sequence = number
                packet = av.Packet(data)
                packet.pts, packet.time_base = pts, Fraction(1, 90000)
                return packet

    def stop(self):
        super().stop()
        if self.subscribed:
            self.subscribed = False
            asyncio.create_task(self.camera.unsubscribe())


def make_app(camera, allowed_server):
    peers = {}
    app = web.Application(client_max_size=64 * 1024)

    async def close(peer_id):
        entry = peers.pop(peer_id, None)
        if entry:
            pc, track, _ = entry
            track.stop()
            await pc.close()

    @web.middleware
    async def local_only(request, handler):
        if request.remote not in {allowed_server, "127.0.0.1", "::1"}:
            raise web.HTTPForbidden()
        return await handler(request)

    async def offer(request):
        if camera.capture_device() is None:
            raise web.HTTPServiceUnavailable(text="Camera device is unavailable")
        if len(peers) >= 4:
            raise web.HTTPServiceUnavailable(text="Maximum camera viewers reached")
        data = await request.json()
        if data.get("type") != "offer" or not isinstance(data.get("sdp"), str):
            raise web.HTTPBadRequest(text="Invalid WebRTC offer")
        pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
        peer_id = uuid.uuid4().hex
        track = CameraTrack(camera)
        peers[peer_id] = (pc, track, time.monotonic() + 15)

        @pc.on("connectionstatechange")
        async def on_state():
            if pc.connectionState in ("failed", "closed"):
                await close(peer_id)

        try:
            transceiver = pc.addTransceiver(track, direction="sendonly")
            transceiver.setCodecPreferences([c for c in RTCRtpSender.getCapabilities("video").codecs if c.mimeType == "video/H264"])
            await pc.setRemoteDescription(RTCSessionDescription(sdp=data["sdp"], type="offer"))
            answer = await pc.createAnswer()
            if "H264/90000" not in answer.sdp:
                raise ValueError("The browser did not negotiate H.264")
            await pc.setLocalDescription(answer)
        except (ValueError, RuntimeError) as exc:
            await close(peer_id)
            raise web.HTTPBadRequest(text=str(exc)) from exc
        except BaseException:
            await close(peer_id)
            raise
        return web.json_response(dict(type=pc.localDescription.type, sdp=pc.localDescription.sdp, session=peer_id))

    async def lease(request):
        peer_id = request.match_info["session"]
        if request.method == "DELETE":
            await close(peer_id)
        elif peer_id in peers:
            pc, track, _ = peers[peer_id]
            peers[peer_id] = (pc, track, time.monotonic() + 15)
        else:
            raise web.HTTPNotFound()
        return web.Response(status=204)

    async def status(_request):
        return web.json_response(dict(device=camera.capture_device() is not None, encoding=camera.encoding, viewers=camera.users,
                                      frames=camera.sequence, width=WIDTH, height=HEIGHT, fps=FPS, kbps=KBPS,
                                      encoder="RDK X5 VPU", max_b_frames=0, error=camera.error if camera.users else None))

    async def reap_sessions(_app):
        async def reap():
            while True:
                now = time.monotonic()
                for peer_id, (pc, _, deadline) in list(peers.items()):
                    if now > deadline or pc.connectionState == "failed":
                        await close(peer_id)
                await asyncio.sleep(1)
        task = asyncio.create_task(reap())
        yield
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        await asyncio.gather(*(close(peer_id) for peer_id in list(peers)))

    app.middlewares.append(local_only)
    app.cleanup_ctx.append(reap_sessions)
    app.router.add_post("/offer", offer)
    app.router.add_get("/status", status)
    app.router.add_post("/session/{session}", lease)
    app.router.add_delete("/session/{session}", lease)
    return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--device")
    parser.add_argument("--server", default="192.168.31.138")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO)
    web.run_app(make_app(Camera(args.device, str(Path(__file__).with_name("rdk_h264"))), args.server), port=args.port, access_log=None)
