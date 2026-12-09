#!/usr/bin/python3
"""RTSP server for mav-agent's annotated video (follow box, state, commands).

Runs on the SYSTEM python (needs python3-gi + GstRtspServer, which the mav-agent venv lacks).
mav-agent starts it (mav_agent/overlay.py) and writes raw RGB frames to its stdin:
each frame is exactly WIDTH*HEIGHT*3 bytes. The latest frame is re-sent at FPS, so the stream
stays up (and Herelink keeps decoding) even when frames arrive slowly.

stdout protocol (one line per event, read by mav-agent): "clients <n>" whenever a viewer
connects or disconnects; mav-agent renders and sends frames only while n > 0.

    rtsp://<orin-ip>:<port>/follow   (default rtsp://192.168.144.30:8555/follow)

Encoder: Jetson hardware H.264 (nvv4l2h264enc) if present, else x264enc.
"""

import argparse
import sys
import threading

import gi

gi.require_version("Gst", "1.0")
gi.require_version("GstRtspServer", "1.0")
from gi.repository import GLib, Gst, GstRtspServer  # noqa: E402

HW_ENC = (
    "nvvidconv ! video/x-raw(memory:NVMM),format=NV12 ! "
    "nvv4l2h264enc bitrate={bps} iframeinterval={gop} idrinterval={gop} insert-sps-pps=true "
    "control-rate=1 preset-level=1"
)
SW_ENC = "x264enc tune=zerolatency speed-preset=ultrafast bitrate={kbps} key-int-max={gop}"


class FrameFeed:
    """Latest frame from stdin, shared by all clients."""

    def __init__(self, width, height):
        self.size = width * height * 3
        self.lock = threading.Lock()
        self.frame = bytes(self.size)  # black until the first frame
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        stdin = sys.stdin.buffer
        while True:
            buf = stdin.read(self.size)
            if not buf or len(buf) < self.size:
                GLib.idle_add(lambda: sys.exit(0))  # parent closed the pipe
                return
            with self.lock:
                self.frame = buf

    def latest(self):
        with self.lock:
            return self.frame


class Factory(GstRtspServer.RTSPMediaFactory):
    def __init__(self, feed, width, height, fps, encoder):
        super().__init__()
        self.feed, self.fps = feed, fps
        self.launch = (
            f"( appsrc name=src is-live=true do-timestamp=true format=time "
            f"caps=video/x-raw,format=RGB,width={width},height={height},framerate={fps}/1 ! "
            f"videoconvert ! video/x-raw,format=I420 ! {encoder} ! h264parse ! "
            f"rtph264pay name=pay0 pt=96 config-interval=1 )"
        )
        self.set_shared(True)  # one encoder for all viewers

    def do_create_element(self, url):
        return Gst.parse_launch(self.launch)

    def do_configure(self, media):
        src = media.get_element().get_child_by_name("src")
        dur = Gst.SECOND // self.fps

        def need_data(appsrc, _length):
            buf = Gst.Buffer.new_wrapped(self.feed.latest())
            buf.duration = dur
            appsrc.emit("push-buffer", buf)

        src.connect("need-data", need_data)


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--port", type=int, default=8555)
    p.add_argument("--path", default="/follow")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=360)
    p.add_argument("--fps", type=int, default=15)
    p.add_argument("--kbps", type=int, default=2000)
    a = p.parse_args()

    Gst.init(None)
    gop = a.fps  # keyframe every second: quick start for a new viewer, recovers from loss
    if Gst.ElementFactory.find("nvv4l2h264enc") and Gst.ElementFactory.find("nvvidconv"):
        encoder = HW_ENC.format(bps=a.kbps * 1000, gop=gop)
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
