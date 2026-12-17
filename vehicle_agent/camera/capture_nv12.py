"""Sample UVC MJPEG packets before decoding to avoid processing unused frames."""
import sys

import av


def capture(device, width, height, fps):
    options = {"input_format": "mjpeg", "video_size": f"{width}x{height}", "framerate": "60"}
    with av.open(device, format="v4l2", options=options) as source:
        stream = source.streams.video[0]
        stream.codec_context.thread_count = 1
        next_frame = None
        for packet in source.demux(stream):
            if packet.pts is None or not packet.size:
                continue
            stamp = float(packet.pts * packet.time_base)
            if next_frame is None:
                next_frame = stamp
            if stamp + .004 < next_frame:
                continue
            next_frame = max(next_frame + 1 / fps, stamp)
            for frame in packet.decode():
                nv12 = frame.reformat(width=width, height=height, format="nv12")
                for plane, rows in zip(nv12.planes, (height, height // 2)):
                    data = memoryview(plane)
                    if plane.line_size == width:
                        sys.stdout.buffer.write(data[:width * rows])
                    else:
                        for y in range(rows):
                            offset = y * plane.line_size
                            sys.stdout.buffer.write(data[offset:offset + width])
                sys.stdout.buffer.flush()


if __name__ == "__main__":
    try:
        capture(sys.argv[1], *map(int, sys.argv[2:5]))
    except BrokenPipeError:
        pass
