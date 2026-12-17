#!/usr/bin/env python3
"""Orange Pi Ascend NPU YOLOv8 Hand-Digit Inference -> Cloud MJPEG Pusher.

Runs on Orange Pi AIpro using mindx.sdk (mxVision) in base Python 3.9:
  source /usr/local/Ascend/ascend-toolkit/set_env.sh
  source /usr/local/Ascend/mxVision-6.0.0.SPC2/set_env.sh
  /usr/local/miniconda3/bin/python /root/cloud_hand_pusher.py

Features:
  - Uses mindx.sdk base.model(/root/best_om.om) with (1,10,3549)->reshape(10,-1).T
  - Performs NPU self-test inference on startup
  - Auto-probes ESP32-S3-CAM (.199:81/stream, .199/capture) & ESP32-CAM (.243/capture)
  - Supports CAM_URL env override and hot-reconnect when camera powers on/off
  - Pushes JPEG frames + telemetry via persistent HTTP Keep-Alive (stdlib http.client)
  - When camera is offline, pushes 640x480 standby status frames every 0.5s while
    probing cameras in background every 3s
"""
import http.client
import os
import socket
import threading
import time
import urllib.request

import cv2
import numpy as np
from mindx.sdk import Tensor, base

CLOUD_HOST = os.environ.get("CLOUD_HOST", "YOUR_CLOUD_SERVER_IP")
CLOUD_PORT = int(os.environ.get("CLOUD_PORT", "8084"))
CLOUD_PATH = os.environ.get("CLOUD_PATH", "/api/push")
PUSH_TOKEN = os.environ.get("PUSH_TOKEN", "CHANGE_ME_PUSH_TOKEN")

OM_PATH = os.environ.get("OM", "/root/best_om.om")
CONF_THRES = float(os.environ.get("CONF", "0.35"))
NMS_THRES = 0.45
IMG_SIZE = 416
JPEG_QUALITY = int(os.environ.get("JPEG_QUALITY", "75"))
MAX_WIDTH = int(os.environ.get("MAX_WIDTH", "640"))
STANDBY_INTERVAL = float(os.environ.get("STANDBY_INTERVAL", "0.5"))
PROBE_INTERVAL = float(os.environ.get("PROBE_INTERVAL", "3.0"))

NAMES = {0: "0", 1: "1", 2: "2", 3: "3", 4: "4", 5: "5"}


def build_candidates():
    cands = []
    override = (os.environ.get("CAM_URL") or "").strip()
    if override:
        mode = "stream" if (":81" in override or "stream" in override.lower()) else "capture"
        cands.append((mode, override))
    defaults = [
        ("stream", "http://192.168.10.198:81/stream"),
        ("capture", "http://192.168.10.198/capture"),
        ("stream", "http://192.168.10.199:81/stream"),
        ("capture", "http://192.168.10.199/capture"),
        ("capture", "http://192.168.10.243/capture"),
        ("stream", "http://192.168.10.243:81/stream"),
    ]
    for item in defaults:
        if item[1] not in [c[1] for c in cands]:
            cands.append(item)
    return cands


CANDIDATES = build_candidates()


class NpuHandModel:
    """Ascend NPU YOLOv8n hand-digit detector (reusing verified npu_web.py logic)."""

    def __init__(self, om_path: str):
        base.mx_init()
        self.model = base.model(modelPath=om_path, deviceId=0)
        self.om_path = om_path
        print(f"[NPU] Model loaded: {om_path}", flush=True)

    def infer(self, img: np.ndarray):
        h, w = img.shape[:2]
        s = IMG_SIZE / max(h, w)
        nw, nh = int(round(w * s)), int(round(h * s))
        canvas = np.full((IMG_SIZE, IMG_SIZE, 3), 114, np.uint8)
        canvas[:nh, :nw] = cv2.resize(img, (nw, nh))
        blob = canvas[:, :, ::-1].astype(np.float32) / 255.0
        blob = np.ascontiguousarray(blob.transpose(2, 0, 1)[None, ...])
        out = self.model.infer([Tensor(blob)])[0]
        out.to_host()
        # mxVision returns (1, 10, 3549) -> MUST reshape(10, -1).T
        arr = np.asarray(out).reshape(-1)
        return arr.reshape(10, -1).T, s

    def decode(self, pred: np.ndarray, s: float):
        cls_scores = pred[:, 4:]
        ids = cls_scores.argmax(1)
        conf = cls_scores.max(1)
        keep = conf > CONF_THRES
        if not keep.any():
            return []
        p = pred[keep]
        c = ids[keep]
        f = conf[keep]
        cx, cy, bw, bh = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
        rects = np.stack(
            [(cx - bw / 2) / s, (cy - bh / 2) / s, bw / s, bh / s], 1
        )
        idxs = cv2.dnn.NMSBoxes(rects.tolist(), f.tolist(), CONF_THRES, NMS_THRES)
        if len(idxs) == 0:
            return []
        return [
            (int(c[i]), float(f[i]), [int(v) for v in rects[i]])
            for i in np.array(idxs).flatten()
        ]

    def self_test(self) -> float:
        dummy = np.full((480, 640, 3), 32, np.uint8)
        # Warmup + measured run
        self.infer(dummy)
        t0 = time.perf_counter()
        pred, s = self.infer(dummy)
        _ = self.decode(pred, s)
        ms = (time.perf_counter() - t0) * 1000.0
        print(
            f"[NPU] Self-test OK: output_shape={pred.shape}, infer_ms={ms:.2f}ms",
            flush=True,
        )
        return ms


class CloudPusher:
    """Persistent HTTP Keep-Alive pusher using stdlib http.client."""

    def __init__(self, host: str, port: int, path: str, token: str):
        self.host = host
        self.port = port
        self.path = path
        self.token = token
        self.conn = None
        self.ok_count = 0
        self.err_count = 0

    def _close(self):
        if self.conn is not None:
            try:
                self.conn.close()
            except Exception:
                pass
            self.conn = None

    def _ensure_conn(self):
        if self.conn is None:
            self.conn = http.client.HTTPConnection(self.host, self.port, timeout=5.0)

    def push(self, jpeg_bytes: bytes, meta: dict) -> bool:
        scores = meta.get("scores") or [0.0] * 6
        scores_str = ",".join(f"{float(v):.4f}" for v in scores[:6])
        headers = {
            "Content-Type": "image/jpeg",
            "Content-Length": str(len(jpeg_bytes)),
            "Connection": "keep-alive",
            "X-Push-Token": self.token,
            "X-Digit": "" if meta.get("digit") is None else str(meta["digit"]),
            "X-Conf": f"{meta.get('conf', 0.0):.3f}",
            "X-Boxes": str(int(meta.get("boxes", 0))),
            "X-Npu-Ms": f"{meta.get('npu_ms', 0.0):.1f}",
            "X-Fps": f"{meta.get('fps', 0.0):.1f}",
            "X-Cam-Online": "1" if meta.get("cam_online") else "0",
            "X-Cam-Src": str(meta.get("cam_src") or ""),
            "X-Scores": scores_str,
        }
        for attempt in range(2):
            try:
                self._ensure_conn()
                self.conn.request("POST", self.path, body=jpeg_bytes, headers=headers)
                resp = self.conn.getresponse()
                resp.read()
                if resp.status == 200:
                    self.ok_count += 1
                    return True
                print(
                    f"[PUSH] HTTP {resp.status} (attempt {attempt + 1})",
                    flush=True,
                )
                self._close()
            except Exception as e:
                self._close()
                if attempt == 1:
                    self.err_count += 1
                    if self.err_count <= 5 or self.err_count % 20 == 0:
                        print(f"[PUSH] Error #{self.err_count}: {e!r}", flush=True)
        return False


class MjpegStreamGrabber:
    """Background MJPEG stream reader keeping only the freshest JPEG frame."""

    def __init__(self, url: str):
        self.url = url
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._latest_jpg = None
        self._latest_ts = 0.0
        self.alive = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        buf = bytearray()
        resp = None
        try:
            req = urllib.request.Request(self.url, headers={"User-Agent": "SmartSort/1.0"})
            resp = urllib.request.urlopen(req, timeout=4.0)
            while not self._stop.is_set():
                chunk = resp.read(4096)
                if not chunk:
                    break
                buf.extend(chunk)
                # Extract all complete frames and keep only the newest one
                while True:
                    s = buf.find(b"\xff\xd8")
                    if s == -1:
                        if len(buf) > 65536:
                            buf.clear()
                        break
                    e = buf.find(b"\xff\xd9", s + 2)
                    if e == -1:
                        if s > 0:
                            del buf[:s]
                        if len(buf) > 524288:
                            buf.clear()
                        break
                    jpg = bytes(buf[s : e + 2])
                    del buf[: e + 2]
                    with self._lock:
                        self._latest_jpg = jpg
                        self._latest_ts = time.time()
        except Exception as e:
            print(f"[CAM-STREAM] Disconnected from {self.url}: {e!r}", flush=True)
        finally:
            self.alive = False
            if resp is not None:
                try:
                    resp.close()
                except Exception:
                    pass

    def get_frame(self, max_age: float = 4.0):
        with self._lock:
            if self._latest_jpg is None:
                return None, self.alive
            if time.time() - self._latest_ts > max_age:
                return None, False
            jpg = self._latest_jpg
            self._latest_jpg = None
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        return img, self.alive

    def close(self):
        self._stop.set()


class CameraManager:
    """Auto-probes candidate ESP32 cameras in background and provides frames."""

    def __init__(self, candidates):
        self.candidates = candidates
        self._lock = threading.Lock()
        self.active_mode = None
        self.active_url = None
        self.stream_grabber = None
        self.fail_streak = 0
        self.probe_count = 0
        self._probe_thread = threading.Thread(target=self._probe_loop, daemon=True)
        self._probe_thread.start()

    def _probe_one(self, mode: str, url: str) -> bool:
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "SmartSortProbe/1.0"})
            with urllib.request.urlopen(req, timeout=1.5) as resp:
                if resp.status != 200:
                    return False
                ct = (resp.headers.get("Content-Type") or "").lower()
                if mode == "stream":
                    if "multipart" in ct:
                        return True
                    data = resp.read(2048)
                    return b"\xff\xd8" in data
                else:
                    data = resp.read(65536)
                    return len(data) > 512 and data[:2] == b"\xff\xd8"
        except Exception:
            return False

    def _probe_loop(self):
        while True:
            with self._lock:
                connected = self.active_url is not None
            if connected:
                time.sleep(1.0)
                continue

            self.probe_count += 1
            found = None
            for mode, url in self.candidates:
                if self._probe_one(mode, url):
                    found = (mode, url)
                    break

            if found:
                mode, url = found
                print(f"[CAM] Online detected: mode={mode} url={url}", flush=True)
                grabber = MjpegStreamGrabber(url) if mode == "stream" else None
                with self._lock:
                    self.active_mode = mode
                    self.active_url = url
                    self.stream_grabber = grabber
                    self.fail_streak = 0
            else:
                if self.probe_count == 1 or self.probe_count % 20 == 0:
                    print(
                        f"[CAM] Probe #{self.probe_count}: no camera online, staying in standby",
                        flush=True,
                    )
                time.sleep(PROBE_INTERVAL)

    def _drop_camera(self, reason: str):
        with self._lock:
            old_url = self.active_url
            grabber = self.stream_grabber
            self.active_mode = None
            self.active_url = None
            self.stream_grabber = None
            self.fail_streak = 0
        if grabber is not None:
            grabber.close()
        if old_url:
            print(f"[CAM] Dropped {old_url}: {reason}", flush=True)

    def read_frame(self):
        """Returns (img_or_None, cam_online_bool, cam_src_str)."""
        with self._lock:
            mode = self.active_mode
            url = self.active_url
            grabber = self.stream_grabber

        if not url:
            return None, False, "standby (auto-probing .199 / .243)"

        if mode == "stream":
            # Wait briefly up to 0.5s for next stream frame
            deadline = time.time() + 0.5
            while time.time() < deadline:
                img, alive = grabber.get_frame(max_age=4.0)
                if img is not None:
                    self.fail_streak = 0
                    return img, True, url
                if not alive:
                    self._drop_camera("stream closed")
                    return None, False, "standby (auto-probing .199 / .243)"
                time.sleep(0.015)
            self.fail_streak += 1
            if self.fail_streak >= 8:
                self._drop_camera("stream timeout")
                return None, False, "standby (auto-probing .199 / .243)"
            return None, True, url

        # capture mode
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "SmartSort/1.0"})
            with urllib.request.urlopen(req, timeout=2.5) as resp:
                data = resp.read()
            img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                raise ValueError("imdecode returned None")
            self.fail_streak = 0
            return img, True, url
        except Exception as e:
            self.fail_streak += 1
            if self.fail_streak >= 3:
                self._drop_camera(f"capture failed: {e!r}")
                return None, False, "standby (auto-probing .199 / .243)"
            return None, True, url


def render_standby_frame(selftest_ms: float, probe_count: int, tick: int) -> np.ndarray:
    """Render a crisp 640x480 dark-themed standby status frame."""
    img = np.full((480, 640, 3), (20, 16, 12), np.uint8)

    # Subtle grid
    for x in range(32, 640, 32):
        cv2.line(img, (x, 0), (x, 480), (30, 24, 19), 1)
    for y in range(32, 480, 32):
        cv2.line(img, (0, y), (640, y), (30, 24, 19), 1)

    # Outer frame
    cv2.rectangle(img, (16, 16), (623, 463), (66, 52, 42), 2)

    # Top banner
    cv2.rectangle(img, (18, 18), (621, 72), (34, 26, 20), -1)
    cv2.putText(
        img,
        "SmartSort | Ascend NPU YOLOv8 Hand-Digit",
        (32, 52),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.72,
        (240, 232, 224),
        2,
        cv2.LINE_AA,
    )

    # NPU Ready badge
    cv2.circle(img, (44, 124), 8, (128, 220, 52), -1, cv2.LINE_AA)
    cv2.putText(
        img,
        "Orange Pi Ascend NPU: READY",
        (64, 131),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.78,
        (140, 235, 90),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        img,
        f"Model: {OM_PATH}  |  Self-test: {selftest_ms:.1f} ms",
        (64, 162),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (180, 170, 160),
        1,
        cv2.LINE_AA,
    )

    # Camera standby badge
    cv2.circle(img, (44, 224), 8, (36, 191, 251), -1, cv2.LINE_AA)
    cv2.putText(
        img,
        "Waiting for ESP32-CAM Online...",
        (64, 231),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.76,
        (80, 210, 255),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        img,
        "Auto-probing every 3s:",
        (64, 266),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (175, 168, 160),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        img,
        "  1) 192.168.10.199 (:81/stream, /capture)",
        (64, 294),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (210, 200, 190),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        img,
        "  2) 192.168.10.243 (/capture)",
        (64, 320),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (210, 200, 190),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        img,
        "Power on ESP32-CAM to hot-switch into live NPU inference",
        (64, 360),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.50,
        (145, 195, 165),
        1,
        cv2.LINE_AA,
    )

    # Animated scanner bar
    bar_x = 40 + ((tick * 24) % 500)
    cv2.rectangle(img, (40, 392), (600, 400), (45, 38, 32), -1)
    cv2.rectangle(img, (bar_x, 392), (min(600, bar_x + 70), 400), (140, 210, 80), -1)

    # Live timestamp footer
    now_str = time.strftime("%Y-%m-%d %H:%M:%S")
    cv2.putText(
        img,
        f"LIVE HEARTBEAT  {now_str}  |  Probes: {probe_count}",
        (40, 438),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (190, 185, 175),
        1,
        cv2.LINE_AA,
    )
    return img


def main():
    socket.setdefaulttimeout(5.0)
    print(
        f"[INIT] Starting cloud_hand_pusher -> http://{CLOUD_HOST}:{CLOUD_PORT}{CLOUD_PATH}",
        flush=True,
    )
    print(f"[INIT] Camera candidates: {CANDIDATES}", flush=True)

    npu = NpuHandModel(OM_PATH)
    selftest_ms = npu.self_test()

    pusher = CloudPusher(CLOUD_HOST, CLOUD_PORT, CLOUD_PATH, PUSH_TOKEN)
    cam = CameraManager(CANDIDATES)

    fps_ema = 0.0
    last_push_t = time.perf_counter()
    standby_tick = 0
    last_log_t = 0.0

    while True:
        img, cam_online, cam_src = cam.read_frame()

        if img is not None:
            # Resize width to MAX_WIDTH if larger
            h, w = img.shape[:2]
            if w > MAX_WIDTH:
                scale = MAX_WIDTH / float(w)
                img = cv2.resize(
                    img, (MAX_WIDTH, int(round(h * scale))), interpolation=cv2.INTER_AREA
                )

            t0 = time.perf_counter()
            pred, s = npu.infer(img)
            dets = npu.decode(pred, s)
            class_scores = np.clip(pred[:, 4:].max(axis=0), 0.0, 1.0).tolist()
            npu_ms = (time.perf_counter() - t0) * 1000.0

            best = None
            for cid, conf, (x, y, bw, bh) in dets:
                cv2.rectangle(img, (x, y), (x + bw, y + bh), (64, 224, 128), 2)
                label = f"{NAMES[cid]} {conf:.2f}"
                cv2.putText(
                    img,
                    label,
                    (x, max(y - 8, 18)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (64, 224, 128),
                    2,
                    cv2.LINE_AA,
                )
                if best is None or conf > best[0]:
                    best = (conf, NAMES[cid])

            now_t = time.perf_counter()
            dt = max(now_t - last_push_t, 1e-3)
            inst_fps = 1.0 / dt
            fps_ema = inst_fps if fps_ema == 0.0 else (0.75 * fps_ema + 0.25 * inst_fps)
            last_push_t = now_t

            digit_str = best[1] if best else "-"
            cv2.rectangle(img, (0, 0), (img.shape[1], 30), (16, 18, 22), -1)
            cv2.putText(
                img,
                f"NPU {npu_ms:.1f}ms | {fps_ema:.1f} FPS | Digit: {digit_str}",
                (10, 21),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (160, 240, 180),
                1,
                cv2.LINE_AA,
            )

            ok, buf = cv2.imencode(
                ".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
            )
            if ok:
                jpg = buf.tobytes()
                pushed = pusher.push(
                    jpg,
                    {
                        "digit": best[1] if best else None,
                        "conf": best[0] if best else 0.0,
                        "boxes": len(dets),
                        "npu_ms": npu_ms,
                        "fps": fps_ema,
                        "cam_online": True,
                        "cam_src": cam_src,
                        "scores": class_scores,
                    },
                )
                if time.time() - last_log_t >= 5.0:
                    last_log_t = time.time()
                    print(
                        f"[LIVE] pushed={pushed} cam={cam_src} digit={digit_str} "
                        f"npu={npu_ms:.1f}ms fps={fps_ema:.1f} kb={len(jpg)/1024:.1f}",
                        flush=True,
                    )
        else:
            # Standby heartbeat frame every STANDBY_INTERVAL
            t_loop = time.perf_counter()
            standby_tick += 1
            frame = render_standby_frame(selftest_ms, cam.probe_count, standby_tick)
            ok, buf = cv2.imencode(
                ".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
            )
            now_t = time.perf_counter()
            dt = max(now_t - last_push_t, 1e-3)
            inst_fps = 1.0 / dt
            fps_ema = inst_fps if fps_ema == 0.0 else (0.7 * fps_ema + 0.3 * inst_fps)
            last_push_t = now_t

            if ok:
                jpg = buf.tobytes()
                pushed = pusher.push(
                    jpg,
                    {
                        "digit": None,
                        "conf": 0.0,
                        "boxes": 0,
                        "npu_ms": selftest_ms,
                        "fps": fps_ema,
                        "cam_online": False,
                        "cam_src": cam_src,
                        "scores": [0.0] * 6,
                    },
                )
                if time.time() - last_log_t >= 10.0:
                    last_log_t = time.time()
                    print(
                        f"[STANDBY] pushed={pushed} probes={cam.probe_count} "
                        f"selftest={selftest_ms:.1f}ms fps={fps_ema:.1f} kb={len(jpg)/1024:.1f}",
                        flush=True,
                    )
            elapsed = time.perf_counter() - t_loop
            sleep_s = max(0.05, STANDBY_INTERVAL - elapsed)
            time.sleep(sleep_s)


if __name__ == "__main__":
    main()
