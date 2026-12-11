#!/usr/bin/python3
"""RTSP server for mav-agent's annotated video (follow box, state, commands).

Runs on the SYSTEM python (needs python3-gi + GstRtspServer, which the mav-agent venv lacks).
mav-agent starts it (mav_agent/overlay.py) and writes raw RGB frames to its stdin:
each frame is exactly WIDTH*HEIGHT*3 bytes. Lowest delay first (2026-12-11): every frame is pushed
to the encoder the moment it arrives (no pull loop, no queue: the appsrc keeps one buffer and drops
older ones). When no frame comes for REPEAT_S, the last one is re-sent so the stream stays up
(and Herelink keeps decoding). Before, the encoder pulled the latest frame as fast as it could
(~180 duplicate frames/s), wasting radio bandwidth.

stdout protocol (one line per event, read by mav-agent): "clients <n>" whenever a viewer
connects or disconnects; mav-agent renders and sends frames only while n > 0.

    rtsp://<orin-ip>:<port>/follow   (default rtsp://192.168.144.30:8555/follow)

Encoder: Jetson hardware H.264 (nvv4l2h264enc) if present, else x264enc, both set for low delay
(no B-frames, no reordering, small rate-control buffer, ultrafast preset) at a low bitrate.
"""

import argparse
import sys
import threading
import time

import gi

gi.require_version("Gst", "1.0")
gi.require_version("GstRtspServer", "1.0")
from gi.repository import GLib, Gst, GstRtspServer  # noqa: E402

HW_ENC = (
    "nvvidconv ! video/x-raw(memory:NVMM),format=NV12 ! "
    "nvv4l2h264enc bitrate={bps} iframeinterval={gop} idrinterval={gop} insert-sps-pps=true "
    "insert-vui=true control-rate=1 preset-level=1 num-B-Frames=0 poc-type=2 "
    "maxperf-enable=true vbv-size={vbv}"
)
SW_ENC = (
    "x264enc tune=zerolatency speed-preset=ultrafast bitrate={kbps} key-int-max={gop} "
    "bframes=0 sliced-threads=true"
)
REPEAT_S = 0.2  # re-send the last frame after this long without a new one


class FrameFeed:
    """Frames from stdin, pushed at once to every playing appsrc; repeats the last one in pauses."""

    def __init__(self, width, height):
        self.size = width * height * 3
        self.lock = threading.Lock()
        self.frame = bytes(self.size)  # black until the first frame
        self.sent_at = 0.0
        self.srcs = set()  # appsrc elements of prepared media
        threading.Thread(target=self._read, daemon=True).start()
        threading.Thread(target=self._repeat, daemon=True).start()

    def _push(self, frame):
        with self.lock:
            srcs = list(self.srcs)
            self.sent_at = time.monotonic()
        for src in srcs:
            src.emit("push-buffer", Gst.Buffer.new_wrapped(frame))

    def _read(self):
        stdin = sys.stdin.buffer
        while True:
            buf = stdin.read(self.size)
            if not buf or len(buf) < self.size:
                GLib.idle_add(lambda: sys.exit(0))  # parent closed the pipe
                return
            with self.lock:
                self.frame = buf
            self._push(buf)

    def _repeat(self):
        while True:
            time.sleep(REPEAT_S / 2)
            with self.lock:
                stale = time.monotonic() - self.sent_at >= REPEAT_S
                frame = self.frame
            if stale:
                self._push(frame)

    def add(self, src):
        with self.lock:
            self.srcs.add(src)
        self._push(self.frame)  # a new viewer gets a picture at once

    def remove(self, src):
        with self.lock:
            self.srcs.discard(src)


class Factory(GstRtspServer.RTSPMediaFactory):
    def __init__(self, feed, width, height, fps, encoder):
        super().__init__()
        self.feed, self.fps = feed, fps
        self.launch = (
            f"( appsrc name=src is-live=true do-timestamp=true format=time block=false "
            f"max-buffers=1 leaky-type=downstream "
            f"caps=video/x-raw,format=RGB,width={width},height={height},framerate={fps}/1 ! "
            f"videoconvert n-threads=2 ! video/x-raw,format=I420 ! {encoder} ! "
            f"h264parse config-interval=-1 ! rtph264pay name=pay0 pt=96 config-interval=-1 )"
        )
        self.set_shared(True)  # one encoder for all viewers

    def do_create_element(self, url):
        return Gst.parse_launch(self.launch)

    def do_configure(self, media):
        src = media.get_element().get_child_by_name("src")
        # Push from the start: the media only becomes "prepared" once data has flowed
        # (the payloader needs the first SPS/PPS for the SDP).
        self.feed.add(src)
        media.connect("unprepared", lambda _m: self.feed.remove(src))


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--port", type=int, default=8555)
    p.add_argument("--path", default="/follow")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=360)
    p.add_argument("--fps", type=int, default=30, help="expected max frame rate (sets the GOP)")
    p.add_argument("--kbps", type=int, default=1000)
    a = p.parse_args()

    Gst.init(None)
    gop = a.fps  # keyframe every second: quick start for a new viewer, recovers from loss
    if Gst.ElementFactory.find("nvv4l2h264enc") and Gst.ElementFactory.find("nvvidconv"):
        encoder = HW_ENC.format(bps=a.kbps * 1000, gop=gop, vbv=a.kbps * 1000 // a.fps)
    else:
        encoder = SW_ENC.format(kbps=a.kbps, gop=gop)

    feed = FrameFeed(a.width, a.height)
    server = GstRtspServer.RTSPServer()
    server.set_service(str(a.port))
    server.get_mount_points().add_factory(a.path, Factory(feed, a.width, a.height, a.fps, encoder))

    clients = {"n": 0}

    def report():
        print(f"clients {clients['n']}", flush=True)

    def on_client(_server, client):
        clients["n"] += 1
        report()

        def on_closed(_c):
            clients["n"] = max(0, clients["n"] - 1)
            report()

        client.connect("closed", on_closed)

    server.connect("client-connected", on_client)
    if server.attach(None) == 0:
        print(f"error: cannot listen on port {a.port}", file=sys.stderr, flush=True)
        sys.exit(1)
    print(f"ready rtsp://0.0.0.0:{a.port}{a.path} encoder={encoder.split()[0]}", flush=True)
    report()
    GLib.MainLoop().run()


if __name__ == "__main__":
    main()
