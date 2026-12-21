#!/usr/bin/env python3
"""Lightweight zero-YOLO MJPEG relay pusher for Orange Pi.

Forwards JPEG frames directly from ESP32-S3-CAM to the cloud server
POST /api/push endpoint using only Python stdlib (no NPU / no OpenCV).

Reads optional `.env` from the same directory plus environment variables:
  CLOUD_HOST, CLOUD_PORT, CLOUD_PATH, PUSH_TOKEN,
  CAM_STREAM_URL, CAM_CAPTURE_URL
"""
import http.client
import os
from pathlib import Path
import time
import urllib.request

BASE_DIR = Path(__file__).resolve().parent


def _load_dotenv(env_path: Path) -> None:
    if not env_path.is_file():
        return
    try:
        for raw in env_path.read_text(encoding="utf-8").splitlines():
            line = raw.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            k, v = line.split("=", 1)
            k = k.strip()
            v = v.strip().strip('"').strip("'")
            if k and k not in os.environ:
                os.environ[k] = v
    except OSError:
        pass


_load_dotenv(BASE_DIR / ".env")

CLOUD_HOST = os.environ.get("CLOUD_HOST", "YOUR_SERVER_IP").strip()
CLOUD_PORT = int(os.environ.get("CLOUD_PORT", "8084"))
CLOUD_PATH = os.environ.get("CLOUD_PATH", "/api/push").strip()
PUSH_TOKEN = os.environ.get("PUSH_TOKEN", "CHANGE_ME_PUSH_TOKEN").strip()

CAM_STREAM_URL = os.environ.get("CAM_STREAM_URL", "http://YOUR_CAM_IP:81/stream").strip()
CAM_CAPTURE_URL = os.environ.get("CAM_CAPTURE_URL", "http://YOUR_CAM_IP/capture").strip()
STREAM_TIMEOUT = float(os.environ.get("STREAM_TIMEOUT", "6.0"))
CAPTURE_INTERVAL = float(os.environ.get("CAPTURE_INTERVAL", "0.08"))
STREAM_RETRY_SEC = float(os.environ.get("STREAM_RETRY_SEC", "15.0"))


class CloudPusher:
    """Persistent HTTP Keep-Alive JPEG pusher to cloud POST /api/push."""

    def __init__(self, host: str, port: int, path: str, token: str) -> None:
        self.host = host
        self.port = port
        self.path = path
        self.token = token
        self._conn = None
        self._last_log = 0.0
        self._frame_times = []

    def _close(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None

    def _fps(self, now: float) -> float:
        self._frame_times.append(now)
        cutoff = now - 3.0
        while self._frame_times and self._frame_times[0] < cutoff:
            self._frame_times.pop(0)
        if len(self._frame_times) < 2:
            return 0.0
        dt = self._frame_times[-1] - self._frame_times[0]
        return round((len(self._frame_times) - 1) / dt, 1) if dt > 0 else 0.0

    def push(self, jpeg_bytes: bytes, src: str) -> bool:
        now = time.time()
        fps = self._fps(now)
        headers = {
            "Content-Type": "image/jpeg",
            "Content-Length": str(len(jpeg_bytes)),
            "X-Push-Token": self.token,
            "X-Cam-Online": "1",
            "X-Cam-Src": src,
            "X-Fps": str(fps),
            "X-Npu-Ms": "0.0",
            "Connection": "keep-alive",
        }
        for attempt in range(2):
            try:
                if self._conn is None:
                    self._conn = http.client.HTTPConnection(self.host, self.port, timeout=6.0)
                self._conn.request("POST", self.path, body=jpeg_bytes, headers=headers)
                resp = self._conn.getresponse()
                resp.read()
                if resp.status == 200:
                    if now - self._last_log >= 5.0:
                        self._last_log = now
                        print(
                            f"[RELAY] src={src} fps={fps} kb={len(jpeg_bytes)/1024:.1f}",
                            flush=True,
                        )
                    return True
                print(f"[PUSH-ERR] HTTP {resp.status} from {self.host}:{self.port}{self.path}", flush=True)
                self._close()
                return False
            except Exception as exc:
                self._close()
                if attempt == 1:
                    print(f"[PUSH-ERR] {type(exc).__name__}: {exc}", flush=True)
        return False


def relay_mjpeg_stream(pusher: CloudPusher, url: str) -> None:
    print(f"[CAM] connecting MJPEG stream: {url}", flush=True)
    req = urllib.request.Request(url, headers={"Connection": "close"})
    with urllib.request.urlopen(req, timeout=STREAM_TIMEOUT) as resp:
        buf = bytearray()
        while True:
            chunk = resp.read(16384)
            if not chunk:
                raise RuntimeError("MJPEG stream closed by camera")
            buf.extend(chunk)
            # Extract all complete JPEG frames (\xff\xd8 ... \xff\xd9)
            while True:
                start = buf.find(b"\xff\xd8")
                if start == -1:
                    if len(buf) > 2:
                        del buf[:-2]
                    break
                end = buf.find(b"\xff\xd9", start + 2)
                if end == -1:
                    if start > 0:
                        del buf[:start]
                    if len(buf) > 2 * 1024 * 1024:
                        buf.clear()
                    break
                frame = bytes(buf[start : end + 2])
                del buf[: end + 2]
                if len(frame) >= 64:
                    pusher.push(frame, url)


def relay_capture_loop(pusher: CloudPusher, url: str, duration_sec: float) -> None:
    print(f"[CAM] fallback to capture polling: {url} (for {duration_sec:.0f}s)", flush=True)
    deadline = time.time() + duration_sec
    while time.time() < deadline:
        t0 = time.time()
        try:
            with urllib.request.urlopen(url, timeout=3.0) as resp:
                data = resp.read()
            if data and len(data) >= 64 and data[:2] == b"\xff\xd8":
                pusher.push(data, url)
        except Exception as exc:
            print(f"[CAP-ERR] {type(exc).__name__}: {exc}", flush=True)
            time.sleep(1.0)
        elapsed = time.time() - t0
        if elapsed < CAPTURE_INTERVAL:
            time.sleep(CAPTURE_INTERVAL - elapsed)


def main() -> None:
    if not CLOUD_HOST or CLOUD_HOST.startswith("YOUR_"):
        raise SystemExit("ERROR: Please set CLOUD_HOST in .env or environment")
    print(
        f"[START] cloud=http://{CLOUD_HOST}:{CLOUD_PORT}{CLOUD_PATH} "
        f"stream={CAM_STREAM_URL} capture={CAM_CAPTURE_URL}",
        flush=True,
    )
    pusher = CloudPusher(CLOUD_HOST, CLOUD_PORT, CLOUD_PATH, PUSH_TOKEN)
    while True:
        try:
            relay_mjpeg_stream(pusher, CAM_STREAM_URL)
        except Exception as exc:
            print(f"[STREAM-ERR] {type(exc).__name__}: {exc}", flush=True)
            relay_capture_loop(pusher, CAM_CAPTURE_URL, STREAM_RETRY_SEC)


if __name__ == "__main__":
    main()
