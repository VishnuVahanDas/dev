import threading
import time

import cv2


class RTSPStream:
    def __init__(self, url: str, size: tuple[int, int] | None = None) -> None:
        self.url = url
        # (width, height) to scale to. The follow controller's gains are in pixels and were
        # tuned at the UDP path's 640x360, so RTSP cameras (e.g. SIYI A8 at 1080p) must match.
        self.size = size
        self.cap = None
        self._lock = threading.Lock()
        self._latest = None
        self._stop = threading.Event()
        self._thread = None

    def start(self) -> bool:
        if self._thread is not None and self._thread.is_alive() and self.cap is not None:
            return True
        self.stop()
        self.cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
        if not self.cap.isOpened():
            return False
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return True

    def _loop(self) -> None:
        while not self._stop.is_set():
            ok, bgr = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            if self.size is not None and (bgr.shape[1], bgr.shape[0]) != self.size:
                bgr = cv2.resize(bgr, self.size, interpolation=cv2.INTER_AREA)
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            with self._lock:
                self._latest = rgb

    def get_frame(self):
        with self._lock:
            if self._latest is None:
                return None
            return self._latest.copy()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self.cap:
            self.cap.release()
            self.cap = None
        with self._lock:
            self._latest = None
