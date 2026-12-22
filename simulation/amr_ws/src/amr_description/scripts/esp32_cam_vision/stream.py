"""Nonblocking latest-frame buffer for ESP32-CAM HTTP MJPEG."""
import threading,time,urllib.request,io
from PIL import Image

class Camera:
    def __init__(self,url):
        self.url=url
        self.lock=threading.Lock()
        self.latest=None
        self.stop=threading.Event()
        self.worker=threading.Thread(target=self._run,daemon=True)
        self.worker.start()

    def _run(self):
        while not self.stop.is_set():
            try:
                with urllib.request.urlopen(self.url,timeout=2) as connection:
                    buf=bytearray()
                    while not self.stop.is_set():
                        chunk=connection.read(4096)
                        if not chunk: break
                        buf.extend(chunk)
                        while True:
                            start=buf.find(b'\xff\xd8')
                            if start<0:
                                del buf[:-1]; break
                            end=buf.find(b'\xff\xd9',start+2)
                            if end<0:
                                del buf[:start]; break
                            raw=bytes(buf[start:end+2]); del buf[:end+2]
                            try:
                                with Image.open(io.BytesIO(raw)) as img:
                                    frame=img.convert("RGB")
                            except (OSError,ValueError):
                                continue
                            with self.lock:
                                self.latest=(time.monotonic(),frame)
                        if len(buf)>2_000_000: buf.clear()
            except (OSError,ValueError):
                pass
            self.stop.wait(.3)

    def get(self,max_age=.35):
        with self.lock:
            if self.latest and time.monotonic()-self.latest[0]<=max_age:
                return self.latest
        return None

    def close(self):
        self.stop.set()
