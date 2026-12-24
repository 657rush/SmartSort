#!/usr/bin/env python3
"""SmartSort OneNET Web Control Demo + Cloud MJPEG Relay.

Routes:
  - GET  /                Responsive PC & Mobile H5 arm control dashboard
  - GET  /api/arm/status  Device online status, Thing Model properties & logs
  - POST /api/arm/cmd     Send arm command via OneNET set-device-property API
  - POST /api/push        Receive MJPEG push frames (compatible with video_demo)
  - GET  /stream          Native MJPEG stream (multipart/x-mixed-replace)
  - GET  /state           Video relay telemetry JSON
"""
from collections import deque
import io
import re
import threading
import time
from typing import Any, Deque, Dict

from flask import Flask, Response, jsonify, render_template, request

import config
from onenet_client import MockOneNetClient, RealOneNetClient

app = Flask(__name__)


def _build_offline_jpeg() -> bytes:
    """Create a clean 640x360 dark-theme offline placeholder JPEG."""
    try:
        from PIL import Image, ImageDraw, ImageFont

        img = Image.new("RGB", (640, 360), (15, 19, 26))
        draw = ImageDraw.Draw(img)
        draw.rectangle([12, 12, 627, 347], outline=(42, 52, 68), width=2)
        for x in range(40, 620, 40):
            draw.line([(x, 14), (x, 345)], fill=(22, 28, 38), width=1)
        for y in range(40, 340, 40):
            draw.line([(14, y), (625, y)], fill=(22, 28, 38), width=1)

        draw.ellipse([215, 128, 231, 144], fill=(239, 68, 68))
        font = ImageFont.load_default()
        draw.text((242, 130), "STREAM OFFLINE", fill=(248, 113, 113), font=font)
        draw.text(
            (175, 170),
            "Waiting for Orange Pi MJPEG push...",
            fill=(156, 163, 175),
            font=font,
        )
        draw.text(
            (196, 200),
            "Endpoint: POST /api/push",
            fill=(107, 114, 128),
            font=font,
        )
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=82)
        return buf.getvalue()
    except Exception:
        return (
            b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00"
            b"\xff\xdb\x00C\x00\x08\x06\x06\x07\x06\x05\x08\x07\x07\x07\t\t\x08\n"
            b"\x0c\x14\r\x0c\x0b\x0b\x0c\x19\x12\x13\x0f\x14\x1d\x1a\x1f\x1e\x1d"
            b"\x1a\x1c\x1c $.' \",#\x1c\x1c(7),01444\x1f'9=82<.342\xff\xc0\x00\x0b"
            b"\x08\x00\x01\x00\x01\x01\x01\x11\x00\xff\xc4\x00\x14\x00\x01\x00\x00"
            b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x09\xff\xc4\x00"
            b"\x14\x10\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"
            b"\x00\x00\xff\xda\x00\x08\x01\x01\x00\x00?\x00\xd2\xcf \xff\xd9"
        )


OFFLINE_JPEG = _build_offline_jpeg()


class FrameHub:
    """Thread-safe latest-frame memory buffer with Condition broadcast."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self.frame: bytes = b""
        self.seq: int = 0
        self.last_ts: float = 0.0
        self.viewers: int = 0
        self.meta: Dict[str, Any] = {
            "cam_online": False,
            "cam_src": "",
            "npu_ms": 0.0,
            "fps": 0.0,
        }

    def publish(self, jpeg_bytes: bytes, meta: Dict[str, Any]) -> int:
        now = time.time()
        with self._cond:
            self.frame = jpeg_bytes
            self.seq += 1
            self.last_ts = now
            self.meta.update(meta)
            self._cond.notify_all()
            return self.seq

    def add_viewer(self, delta: int) -> None:
        with self._lock:
            self.viewers = max(0, self.viewers + delta)

    def wait_next(self, last_seq: int, timeout: float = 5.0):
        with self._cond:
            if self.seq == last_seq:
                self._cond.wait(timeout=timeout)
            now = time.time()
            fresh = self.last_ts > 0 and (now - self.last_ts) <= config.OFFLINE_SEC
            if self.seq != last_seq and self.frame and fresh:
                return self.seq, self.frame, True
            return self.seq, OFFLINE_JPEG, False

    def snapshot_state(self) -> Dict[str, Any]:
        now = time.time()
        with self._lock:
            has_frame = self.last_ts > 0
            age_ms = int((now - self.last_ts) * 1000) if has_frame else -1
            online = has_frame and (now - self.last_ts) <= config.OFFLINE_SEC
            return {
                "online": online,
                "cam_online": bool(self.meta["cam_online"]) if online else False,
                "cam_src": self.meta["cam_src"] if online else "",
                "npu_ms": self.meta["npu_ms"] if online else 0.0,
                "fps": self.meta["fps"] if online else 0.0,
                "age_ms": age_ms,
                "frame_kb": round(len(self.frame) / 1024.0, 1) if self.frame else 0.0,
                "viewers": self.viewers,
            }


hub = FrameHub()

if config.ONENET_MODE == "real":
    onenet = RealOneNetClient(
        api_domain=config.ONENET_API_DOMAIN,
        product_id=config.ONENET_PRODUCT_ID,
        device_name=config.ONENET_DEVICE_NAME,
        access_key=config.ONENET_ACCESS_KEY,
        user_id=config.ONENET_USER_ID,
        auth_type=config.ONENET_AUTH_TYPE,
        token_ttl=config.ONENET_TOKEN_TTL,
        sign_method=config.ONENET_SIGN_METHOD,
        timeout=config.ONENET_HTTP_TIMEOUT,
    )
else:
    onenet = MockOneNetClient(
        product_id=config.ONENET_PRODUCT_ID,
        device_name=config.ONENET_DEVICE_NAME,
    )

_log_lock = threading.Lock()
_cmd_logs: Deque[Dict[str, Any]] = deque(maxlen=30)


def _append_log(action: str, params: Dict[str, Any], result: Dict[str, Any]) -> Dict[str, Any]:
    resp = result.get("response") or {}
    resp_data = resp.get("data")
    device_msg = resp_data.get("msg") if isinstance(resp_data, dict) else ""
    if not device_msg:
        props = result.get("properties") or {}
        device_msg = props.get("last_reply") or ""
    message = (
        str(device_msg or resp.get("msg") or "ok")
        if result.get("ok")
        else str(result.get("error") or "failed")
    )
    entry = {
        "time": time.strftime("%H:%M:%S"),
        "action": action,
        "params": params,
        "ok": bool(result.get("ok")),
        "mode": result.get("mode", onenet.mode),
        "message": message,
    }
    with _log_lock:
        _cmd_logs.appendleft(entry)
    return entry


def _parse_float(val: Any, default: float = 0.0) -> float:
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def _parse_bool(val: Any) -> bool:
    return str(val or "").strip().lower() in ("1", "true", "yes", "on")


@app.route("/", methods=["GET"])
def index():
    return render_template(
        "index.html",
        video_stream_url=config.VIDEO_STREAM_URL,
        onenet_mode=onenet.mode,
        product_id=config.ONENET_PRODUCT_ID,
        device_name=config.ONENET_DEVICE_NAME,
        gripper_min_deg=config.GRIPPER_MIN_DEG,
        gripper_max_deg=config.GRIPPER_MAX_DEG,
        gripper_default_current=config.GRIPPER_DEFAULT_CURRENT_A,
    )


@app.route("/api/arm/status", methods=["GET"])
def api_arm_status():
    state = onenet.query_properties()
    with _log_lock:
        logs = list(_cmd_logs)
    resp = jsonify(
        {
            "ok": state.get("ok", False),
            "mode": state.get("mode", onenet.mode),
            "online": state.get("online", False),
            "product_id": config.ONENET_PRODUCT_ID,
            "device_name": config.ONENET_DEVICE_NAME,
            "properties": state.get("properties", {}),
            "error": state.get("error", ""),
            "logs": logs,
        }
    )
    resp.headers["Cache-Control"] = "no-store"
    return resp


@app.route("/api/arm/cmd", methods=["POST"])
def api_arm_cmd():
    data = request.get_json(silent=True) or {}
    action = str(data.get("action") or "").strip().lower()
    params: Dict[str, Any]

    if action == "start":
        params = {"arm_enable": True, "arm_cmd": "!START"}
    elif action == "stop":
        params = {"arm_enable": False, "arm_cmd": "!STOP"}
    elif action == "home":
        params = {"arm_cmd": "!HOME"}
    elif action == "reset":
        params = {"arm_cmd": "!RESET"}
    elif action == "status":
        params = {"arm_cmd": "#STATUS"}
    elif action == "apply_home":
        params = {"arm_cmd": "#APPLY_HOME 0"}
    elif action == "reboot":
        params = {"arm_cmd": "#REBOOT"}
    elif action == "move_joint":
        try:
            node = int(data.get("node", 0))
            angle = float(data.get("angle", 0.0))
        except (TypeError, ValueError):
            return jsonify({"ok": False, "error": "node and angle must be numbers"}), 400
        if node < 1 or node > 6:
            return jsonify({"ok": False, "error": "node must be between 1 and 6"}), 400
        if node == 6:
            angle = max(config.GRIPPER_MIN_DEG, min(config.GRIPPER_MAX_DEG, round(angle, 1)))
        else:
            angle = max(-180.0, min(180.0, round(angle, 1)))
        params = {
            "arm_cmd": f"#SET_ANGLE {node} {angle:.1f}",
            "joint_target": f"{node}:{angle:.1f}",
        }
    elif action == "grip":
        try:
            angle = float(data.get("angle", 0.0))
            current = float(data.get("current", config.GRIPPER_DEFAULT_CURRENT_A))
        except (TypeError, ValueError):
            return jsonify({"ok": False, "error": "angle and current must be numbers"}), 400
        angle = max(0.0, min(config.GRIPPER_MAX_DEG, round(angle, 1)))
        current = max(0.15, min(1.5, round(current, 2)))
        params = {"arm_cmd": f"#GRIP {angle:.1f} {current:.2f}"}
    elif action == "release":
        try:
            angle = float(data.get("angle", config.GRIPPER_MAX_DEG))
        except (TypeError, ValueError):
            return jsonify({"ok": False, "error": "angle must be a number"}), 400
        angle = max(0.0, min(config.GRIPPER_MAX_DEG, round(angle, 1)))
        params = {"arm_cmd": f"#RELEASE {angle:.1f}"}
    elif action == "get_pose":
        params = {"arm_cmd": "#GETLPOS"}
    elif action == "move_pose":
        try:
            x = float(data.get("x", 222.0))
            y = float(data.get("y", 0.0))
            z = float(data.get("z", 307.0))
            a = float(data.get("a", 0.0))
            b = float(data.get("b", 0.0))
            c = float(data.get("c", 0.0))
            speed = int(float(data.get("speed", 20)))
        except (TypeError, ValueError):
            return jsonify({"ok": False, "error": "x, y, z, a, b, c, speed must be numbers"}), 400
        if not (-500.0 <= x <= 500.0 and -500.0 <= y <= 500.0 and -500.0 <= z <= 500.0):
            return jsonify({"ok": False, "error": "x, y, z must be within -500..500 mm"}), 400
        if not (-180.0 <= a <= 180.0 and -180.0 <= b <= 180.0 and -180.0 <= c <= 180.0):
            return jsonify({"ok": False, "error": "a, b, c must be within -180..180 deg"}), 400
        speed = max(1, min(100, speed))

        def _fmt(v: float) -> str:
            s = f"{v:.1f}".rstrip("0").rstrip(".")
            return "0" if s in ("", "-0") else s

        cmd = f"@{_fmt(x)},{_fmt(y)},{_fmt(z)},{_fmt(a)},{_fmt(b)},{_fmt(c)},{speed}"
        params = {"arm_cmd": cmd}
    elif action == "work_mode":
        mode = str(data.get("mode") or "").strip().lower()
        if mode not in ("idle", "classify", "bom"):
            return jsonify({"ok": False, "error": "mode must be idle, classify or bom"}), 400
        params = {"work_mode": mode}
    elif action == "raw":
        cmd = str(data.get("cmd") or "").strip()
        if not cmd or len(cmd) > 64 or not re.match(r"^[!#@>&A-Za-z0-9_.\-\s,:]+$", cmd):
            return jsonify({"ok": False, "error": "invalid raw command"}), 400
        params = {"arm_cmd": cmd}
    else:
        return jsonify({"ok": False, "error": f"unsupported action: {action}"}), 400

    result = onenet.set_properties(params)
    log_entry = _append_log(action, params, result)
    state = onenet.query_properties()
    status_code = 200 if result.get("ok") else 502
    return (
        jsonify(
            {
                "ok": bool(result.get("ok")),
                "mode": result.get("mode", onenet.mode),
                "payload": result.get("payload", {}),
                "response": result.get("response"),
                "error": result.get("error", ""),
                "properties": state.get("properties", {}),
                "log": log_entry,
            }
        ),
        status_code,
    )


@app.route("/api/push", methods=["POST"])
def api_push():
    token = request.headers.get("X-Push-Token", "")
    if config.PUSH_TOKEN and token != config.PUSH_TOKEN:
        return jsonify({"ok": False, "error": "unauthorized"}), 401

    data = request.get_data(cache=False)
    if not data or len(data) < 64 or data[:2] != b"\xff\xd8":
        return jsonify({"ok": False, "error": "invalid jpeg payload"}), 400

    meta = {
        "npu_ms": round(_parse_float(request.headers.get("X-Npu-Ms"), 0.0), 1),
        "fps": round(_parse_float(request.headers.get("X-Fps"), 0.0), 1),
        "cam_online": _parse_bool(request.headers.get("X-Cam-Online")),
        "cam_src": (request.headers.get("X-Cam-Src") or "")[:120],
    }
    seq = hub.publish(data, meta)
    return jsonify({"ok": True, "seq": seq})


@app.route("/state", methods=["GET"])
def get_state():
    resp = jsonify(hub.snapshot_state())
    resp.headers["Cache-Control"] = "no-store"
    return resp


def _mjpeg_generator():
    hub.add_viewer(1)
    last_seq = 0
    try:
        while True:
            seq, frame, is_live = hub.wait_next(last_seq, timeout=config.OFFLINE_SEC)
            if is_live:
                last_seq = seq
            yield (
                b"--frame\r\n"
                b"Content-Type: image/jpeg\r\n"
                + f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii")
                + frame
                + b"\r\n"
            )
            if not is_live:
                time.sleep(2.0)
    finally:
        hub.add_viewer(-1)


@app.route("/stream", methods=["GET"])
def get_stream():
    return Response(
        _mjpeg_generator(),
        mimetype="multipart/x-mixed-replace; boundary=frame",
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
            "Pragma": "no-cache",
            "X-Accel-Buffering": "no",
        },
    )


if __name__ == "__main__":
    from waitress import serve

    print(
        f"[smartsort-onenet-demo] mode={onenet.mode} "
        f"url=http://{config.HOST}:{config.PORT} "
        f"video={config.VIDEO_STREAM_URL}",
        flush=True,
    )
    serve(app, host=config.HOST, port=config.PORT, threads=12, channel_timeout=60)
