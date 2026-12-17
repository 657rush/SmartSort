#!/usr/bin/env python3
"""SmartSort Cloud MJPEG Relay & Live Hand-Digit Dashboard.

Receives annotated JPEG frames + Ascend NPU YOLOv8 metadata from Orange Pi
via HTTP POST /api/push, and broadcasts to PC / Mobile browsers via:
  - GET /         Responsive dark-theme H5 dashboard
  - GET /stream   Native MJPEG stream (multipart/x-mixed-replace)
  - GET /state    JSON telemetry & recognition state
"""
import io
import os
import threading
import time
from flask import Flask, Response, jsonify, request

HOST = os.environ.get("HOST", "0.0.0.0")
PORT = int(os.environ.get("PORT", "8084"))
PUSH_TOKEN = os.environ.get("PUSH_TOKEN", "CHANGE_ME_PUSH_TOKEN")
OFFLINE_SEC = float(os.environ.get("OFFLINE_SEC", "5.0"))

app = Flask(__name__)


def _build_offline_jpeg() -> bytes:
    """Create a clean 640x360 dark-theme offline placeholder JPEG."""
    try:
        from PIL import Image, ImageDraw, ImageFont

        img = Image.new("RGB", (640, 360), (15, 19, 26))
        draw = ImageDraw.Draw(img)
        # Border & subtle grid
        draw.rectangle([12, 12, 627, 347], outline=(42, 52, 68), width=2)
        for x in range(40, 620, 40):
            draw.line([(x, 14), (x, 345)], fill=(22, 28, 38), width=1)
        for y in range(40, 340, 40):
            draw.line([(14, y), (625, y)], fill=(22, 28, 38), width=1)

        # Status dot + text
        draw.ellipse([215, 128, 231, 144], fill=(239, 68, 68))
        font_lg = ImageFont.load_default()
        draw.text((242, 130), "STREAM OFFLINE", fill=(248, 113, 113), font=font_lg)
        draw.text(
            (178, 170),
            "Waiting for Orange Pi Ascend NPU push...",
            fill=(156, 163, 175),
            font=font_lg,
        )
        draw.text(
            (215, 200),
            "Endpoint: POST /api/push",
            fill=(107, 114, 128),
            font=font_lg,
        )
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=82)
        return buf.getvalue()
    except Exception:
        # Minimal valid 1x1 dark JPEG fallback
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

    def __init__(self):
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self.frame: bytes = b""
        self.seq: int = 0
        self.last_ts: float = 0.0
        self.viewers: int = 0
        self.meta = {
            "cam_online": False,
            "cam_src": "",
            "digit": None,
            "conf": 0.0,
            "boxes": 0,
            "npu_ms": 0.0,
            "fps": 0.0,
            "scores": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        }

    def publish(self, jpeg_bytes: bytes, meta: dict) -> int:
        now = time.time()
        with self._cond:
            self.frame = jpeg_bytes
            self.seq += 1
            self.last_ts = now
            self.meta.update(meta)
            self._cond.notify_all()
            return self.seq

    def add_viewer(self, delta: int):
        with self._lock:
            self.viewers = max(0, self.viewers + delta)

    def wait_next(self, last_seq: int, timeout: float = 5.0):
        with self._cond:
            if self.seq == last_seq:
                self._cond.wait(timeout=timeout)
            now = time.time()
            fresh = self.last_ts > 0 and (now - self.last_ts) <= OFFLINE_SEC
            if self.seq != last_seq and self.frame and fresh:
                return self.seq, self.frame, True
            return self.seq, OFFLINE_JPEG, False

    def snapshot_state(self) -> dict:
        now = time.time()
        with self._lock:
            has_frame = self.last_ts > 0
            age_ms = int((now - self.last_ts) * 1000) if has_frame else -1
            online = has_frame and (now - self.last_ts) <= OFFLINE_SEC
            frame_kb = round(len(self.frame) / 1024.0, 1) if self.frame else 0.0
            return {
                "online": online,
                "cam_online": bool(self.meta["cam_online"]) if online else False,
                "cam_src": self.meta["cam_src"] if online else "",
                "digit": self.meta["digit"] if online else None,
                "conf": self.meta["conf"] if online else 0.0,
                "boxes": self.meta["boxes"] if online else 0,
                "npu_ms": self.meta["npu_ms"] if online else 0.0,
                "fps": self.meta["fps"] if online else 0.0,
                "scores": list(self.meta["scores"]) if online else [0.0] * 6,
                "age_ms": age_ms,
                "frame_kb": frame_kb,
                "viewers": self.viewers,
            }


hub = FrameHub()


def _parse_float(val, default=0.0):
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def _parse_int(val, default=0):
    try:
        return int(float(val))
    except (TypeError, ValueError):
        return default


def _parse_bool(val) -> bool:
    return str(val or "").strip().lower() in ("1", "true", "yes", "on")


def _parse_scores(val) -> list:
    parts = [p.strip() for p in str(val or "").split(",") if p.strip() != ""]
    out = []
    for p in parts[:6]:
        v = _parse_float(p, 0.0)
        v = min(1.0, max(0.0, v))
        out.append(round(v, 4))
    while len(out) < 6:
        out.append(0.0)
    return out


@app.route("/api/push", methods=["POST"])
def api_push():
    token = request.headers.get("X-Push-Token", "")
    if PUSH_TOKEN and token != PUSH_TOKEN:
        return jsonify({"ok": False, "error": "unauthorized"}), 401

    data = request.get_data(cache=False)
    if not data or len(data) < 64 or data[:2] != b"\xff\xd8":
        return jsonify({"ok": False, "error": "invalid jpeg payload"}), 400

    raw_digit = (request.headers.get("X-Digit") or "").strip()
    digit = None if raw_digit in ("", "-", "none", "None", "null") else raw_digit

    meta = {
        "digit": digit,
        "conf": round(_parse_float(request.headers.get("X-Conf"), 0.0), 3),
        "boxes": _parse_int(request.headers.get("X-Boxes"), 0),
        "npu_ms": round(_parse_float(request.headers.get("X-Npu-Ms"), 0.0), 1),
        "fps": round(_parse_float(request.headers.get("X-Fps"), 0.0), 1),
        "cam_online": _parse_bool(request.headers.get("X-Cam-Online")),
        "cam_src": (request.headers.get("X-Cam-Src") or "")[:120],
        "scores": _parse_scores(request.headers.get("X-Scores")),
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
        # Push latest frame immediately on connect if fresh, else wait briefly
        while True:
            seq, frame, is_live = hub.wait_next(last_seq, timeout=OFFLINE_SEC)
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
                # Throttle offline placeholder to 1 frame / 2s while waiting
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


PAGE_HTML = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>SmartSort · Ascend NPU 实时手势识别</title>
<style>
  :root{
    --bg:#0b0e14; --card:#131822; --card2:#181f2c; --border:#252f42;
    --text:#e6edf7; --muted:#8896ad; --green:#34d399; --amber:#fbbf24;
    --red:#f87171; --cyan:#38bdf8;
  }
  *{box-sizing:border-box;margin:0;padding:0}
  body{
    background:radial-gradient(circle at top,#141c2b 0%,var(--bg) 60%);
    color:var(--text);
    font-family:-apple-system,BlinkMacSystemFont,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif;
    min-height:100vh;padding:14px;
  }
  .container{max-width:1180px;margin:0 auto}
  header{
    display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:10px;
    padding:12px 16px;margin-bottom:14px;
    background:var(--card);border:1px solid var(--border);border-radius:12px;
  }
  .title{display:flex;align-items:center;gap:10px}
  .title h1{font-size:17px;font-weight:600;letter-spacing:.3px}
  .sub{font-size:12px;color:var(--muted);margin-top:2px}
  .badges{display:flex;gap:8px;flex-wrap:wrap}
  .badge{
    display:inline-flex;align-items:center;gap:6px;
    padding:5px 10px;border-radius:999px;font-size:12px;font-weight:500;
    background:var(--card2);border:1px solid var(--border);color:var(--muted);
  }
  .dot{width:8px;height:8px;border-radius:50%;background:var(--red)}
  .badge.ok{color:#bbf7d0;border-color:#1f513c;background:#10251c}
  .badge.ok .dot{background:var(--green);box-shadow:0 0 8px var(--green)}
  .badge.warn{color:#fde68a;border-color:#5b4514;background:#261d0a}
  .badge.warn .dot{background:var(--amber)}
  .badge.err{color:#fecaca;border-color:#5c2222;background:#271111}
  .badge.err .dot{background:var(--red)}

  .layout{display:grid;grid-template-columns:1fr 310px;gap:14px;align-items:start}
  .video-card{
    background:var(--card);border:1px solid var(--border);border-radius:12px;overflow:hidden;
  }
  .video-head{
    display:flex;justify-content:space-between;align-items:center;
    padding:10px 14px;border-bottom:1px solid var(--border);font-size:12px;color:var(--muted);
  }
  .video-box{
    position:relative;background:#07090d;aspect-ratio:4/3;width:100%;
    display:flex;align-items:center;justify-content:center;overflow:hidden;
  }
  .video-box img{width:100%;height:100%;object-fit:contain;display:block}
  .video-foot{
    display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px;
    padding:9px 14px;border-top:1px solid var(--border);font-size:12px;color:var(--muted);
  }
  .mono{font-family:ui-monospace,SFMono-Regular,Consolas,monospace}

  .side{display:flex;flex-direction:column;gap:14px}
  .card{
    background:var(--card);border:1px solid var(--border);border-radius:12px;padding:16px;
  }
  .card-title{
    font-size:12px;text-transform:uppercase;letter-spacing:1px;color:var(--muted);
    margin-bottom:12px;display:flex;justify-content:space-between;align-items:center;
  }
  .digit-wrap{text-align:center;padding:8px 0 6px}
  .digit{
    font-size:104px;font-weight:800;line-height:1;color:var(--green);
    text-shadow:0 0 28px rgba(52,211,153,.28);
    font-variant-numeric:tabular-nums;
  }
  .digit.none{font-size:64px;color:#475569;text-shadow:none}
  .digit-sub{margin-top:8px;font-size:13px;color:var(--muted)}
  .bar-bg{
    height:8px;background:#1e2636;border-radius:999px;overflow:hidden;margin-top:12px;
  }
  .bar-fill{
    height:100%;width:0%;background:linear-gradient(90deg,#10b981,#34d399);
    transition:width .2s ease;
  }

  .metrics{display:grid;grid-template-columns:1fr 1fr;gap:10px}
  .m-item{
    background:var(--card2);border:1px solid var(--border);border-radius:10px;padding:10px 12px;
  }
  .m-lbl{font-size:11px;color:var(--muted);margin-bottom:4px}
  .m-val{font-size:18px;font-weight:700;color:var(--text);font-variant-numeric:tabular-nums}
  .m-val small{font-size:11px;font-weight:400;color:var(--muted);margin-left:2px}

  .score-list{display:flex;flex-direction:column;gap:8px}
  .s-row{display:grid;grid-template-columns:22px 1fr 48px;align-items:center;gap:8px;font-size:12px}
  .s-lbl{
    font-weight:700;text-align:center;color:var(--muted);
    background:var(--card2);border:1px solid var(--border);border-radius:6px;padding:2px 0;
  }
  .s-row.top .s-lbl{color:#bbf7d0;border-color:#1f513c;background:#10251c}
  .s-row.warn .s-lbl{color:#fde68a;border-color:#5b4514;background:#261d0a}
  .s-track{
    position:relative;height:10px;background:#1a2232;border-radius:999px;overflow:hidden;
    border:1px solid #232d40;
  }
  .s-thres{
    position:absolute;left:35%;top:0;bottom:0;width:1px;background:rgba(255,255,255,.22);z-index:2;
  }
  .s-fill{
    height:100%;width:0%;border-radius:999px;background:#475569;
    transition:width .15s ease,background .15s ease;
  }
  .s-row.top .s-fill{background:linear-gradient(90deg,#10b981,#34d399)}
  .s-row.warn .s-fill{background:linear-gradient(90deg,#d97706,#fbbf24)}
  .s-row.low .s-fill{background:#38bdf8;opacity:.55}
  .s-pct{text-align:right;font-variant-numeric:tabular-nums;color:var(--muted)}
  .s-row.top .s-pct{color:var(--green);font-weight:700}
  .s-row.warn .s-pct{color:var(--amber);font-weight:600}

  .btn{
    background:#1e293b;color:var(--text);border:1px solid #334155;
    padding:4px 10px;border-radius:6px;font-size:12px;cursor:pointer;
  }
  .btn:hover{background:#283548}

  @media (max-width: 860px){
    body{padding:10px}
    .layout{grid-template-columns:1fr}
    .digit{font-size:84px}
    header{padding:10px 12px}
    .title h1{font-size:15px}
  }
</style>
</head>
<body>
<div class="container">
  <header>
    <div class="title">
      <div>
        <h1>SmartSort · 猜我手是数字几 (Ascend NPU)</h1>
        <div class="sub">ESP32-CAM → 香橙派 AIpro YOLOv8 NPU → 阿里云公网直播</div>
      </div>
    </div>
    <div class="badges">
      <span id="b-link" class="badge err"><span class="dot"></span><span id="b-link-txt">推流离线</span></span>
      <span id="b-cam" class="badge warn"><span class="dot"></span><span id="b-cam-txt">摄像头待机</span></span>
    </div>
  </header>

  <div class="layout">
    <section class="video-card">
      <div class="video-head">
        <span>LIVE MJPEG 实时画面</span>
        <button class="btn" onclick="reloadStream()">重连画面</button>
      </div>
      <div class="video-box">
        <img id="stream-img" src="/stream" alt="Live Stream">
      </div>
      <div class="video-foot">
        <span class="mono" id="cam-src">源: --</span>
        <span class="mono" id="viewer-info">在线观看: 1</span>
      </div>
    </section>

    <aside class="side">
      <div class="card">
        <div class="card-title">
          <span>手势数字识别 (0~5)</span>
          <span class="mono" id="boxes-txt">0 框</span>
        </div>
        <div class="digit-wrap">
          <div id="digit" class="digit none">-</div>
          <div id="digit-sub" class="digit-sub">等待推流数据...</div>
          <div class="bar-bg"><div id="conf-bar" class="bar-fill"></div></div>
        </div>
      </div>

      <div class="card">
        <div class="card-title">
          <span>各数字实时置信度 (0 ~ 5)</span>
          <span class="mono" style="font-size:10px">阈值 35%</span>
        </div>
        <div class="score-list" id="score-list">
          <div class="s-row" id="sr-0"><span class="s-lbl">0</span><div class="s-track"><div class="s-thres"></div><div class="s-fill" id="sf-0"></div></div><span class="s-pct mono" id="sp-0">0.0%</span></div>
          <div class="s-row" id="sr-1"><span class="s-lbl">1</span><div class="s-track"><div class="s-thres"></div><div class="s-fill" id="sf-1"></div></div><span class="s-pct mono" id="sp-1">0.0%</span></div>
          <div class="s-row" id="sr-2"><span class="s-lbl">2</span><div class="s-track"><div class="s-thres"></div><div class="s-fill" id="sf-2"></div></div><span class="s-pct mono" id="sp-2">0.0%</span></div>
          <div class="s-row" id="sr-3"><span class="s-lbl">3</span><div class="s-track"><div class="s-thres"></div><div class="s-fill" id="sf-3"></div></div><span class="s-pct mono" id="sp-3">0.0%</span></div>
          <div class="s-row" id="sr-4"><span class="s-lbl">4</span><div class="s-track"><div class="s-thres"></div><div class="s-fill" id="sf-4"></div></div><span class="s-pct mono" id="sp-4">0.0%</span></div>
          <div class="s-row" id="sr-5"><span class="s-lbl">5</span><div class="s-track"><div class="s-thres"></div><div class="s-fill" id="sf-5"></div></div><span class="s-pct mono" id="sp-5">0.0%</span></div>
        </div>
      </div>

      <div class="card">
        <div class="card-title"><span>实时性能遥测</span></div>
        <div class="metrics">
          <div class="m-item">
            <div class="m-lbl">置信度</div>
            <div class="m-val" id="m-conf">--<small>%</small></div>
          </div>
          <div class="m-item">
            <div class="m-lbl">NPU 耗时</div>
            <div class="m-val" id="m-npu">--<small>ms</small></div>
          </div>
          <div class="m-item">
            <div class="m-lbl">推流帧率</div>
            <div class="m-val" id="m-fps">--<small>FPS</small></div>
          </div>
          <div class="m-item">
            <div class="m-lbl">帧延迟</div>
            <div class="m-val" id="m-age">--<small>ms</small></div>
          </div>
          <div class="m-item" style="grid-column:1 / -1">
            <div class="m-lbl">单帧码流体积</div>
            <div class="m-val" id="m-kb">--<small>KB</small></div>
          </div>
        </div>
      </div>
    </aside>
  </div>
</div>

<script>
const imgEl = document.getElementById('stream-img');
function reloadStream(){
  imgEl.src = '/stream?t=' + Date.now();
}
imgEl.addEventListener('error', () => {
  setTimeout(reloadStream, 2000);
});

async function pollState(){
  try{
    const r = await fetch('/state', {cache:'no-store'});
    const d = await r.json();

    const bLink = document.getElementById('b-link');
    const bLinkTxt = document.getElementById('b-link-txt');
    const bCam = document.getElementById('b-cam');
    const bCamTxt = document.getElementById('b-cam-txt');

    if(d.online){
      bLink.className = 'badge ok';
      bLinkTxt.textContent = '香橙派已连接';
    }else{
      bLink.className = 'badge err';
      bLinkTxt.textContent = '推流离线';
    }

    if(!d.online){
      bCam.className = 'badge err';
      bCamTxt.textContent = '摄像头未知';
    }else if(d.cam_online){
      bCam.className = 'badge ok';
      bCamTxt.textContent = '摄像头在线';
    }else{
      bCam.className = 'badge warn';
      bCamTxt.textContent = '等待摄像头上电';
    }

    const digitEl = document.getElementById('digit');
    const subEl = document.getElementById('digit-sub');
    const barEl = document.getElementById('conf-bar');
    if(!d.online){
      digitEl.textContent = '-';
      digitEl.className = 'digit none';
      subEl.textContent = '推流已断开，等待重连';
      barEl.style.width = '0%';
    }else if(!d.cam_online){
      digitEl.textContent = '-';
      digitEl.className = 'digit none';
      subEl.textContent = 'NPU 已就绪，等待 ESP32-CAM 通电';
      barEl.style.width = '0%';
    }else if(d.digit === null){
      digitEl.textContent = '-';
      digitEl.className = 'digit none';
      subEl.textContent = '画面中未检测到手势';
      barEl.style.width = '0%';
    }else{
      digitEl.textContent = d.digit;
      digitEl.className = 'digit';
      subEl.textContent = `识别为数字 ${d.digit}（置信度 ${(d.conf*100).toFixed(1)}%）`;
      barEl.style.width = Math.min(100, Math.max(0, d.conf*100)).toFixed(1) + '%';
    }

    document.getElementById('boxes-txt').textContent = `${d.boxes} 框`;
    document.getElementById('m-conf').innerHTML = d.digit !== null ? `${(d.conf*100).toFixed(1)}<small>%</small>` : `--<small>%</small>`;
    document.getElementById('m-npu').innerHTML = d.online ? `${Number(d.npu_ms).toFixed(1)}<small>ms</small>` : `--<small>ms</small>`;
    document.getElementById('m-fps').innerHTML = d.online ? `${Number(d.fps).toFixed(1)}<small>FPS</small>` : `--<small>FPS</small>`;
    document.getElementById('m-age').innerHTML = d.age_ms >= 0 ? `${d.age_ms}<small>ms</small>` : `--<small>ms</small>`;
    document.getElementById('m-kb').innerHTML = d.frame_kb > 0 ? `${Number(d.frame_kb).toFixed(1)}<small>KB</small>` : `--<small>KB</small>`;
    document.getElementById('cam-src').textContent = '源: ' + (d.cam_src || '--');
    document.getElementById('viewer-info').textContent = `在线观看: ${d.viewers}`;

    const scores = Array.isArray(d.scores) && d.scores.length === 6 ? d.scores : [0,0,0,0,0,0];
    const active = d.online && d.cam_online;
    for(let i = 0; i < 6; i++){
      const v = active ? Math.min(1, Math.max(0, Number(scores[i]) || 0)) : 0;
      const pct = (v * 100).toFixed(1) + '%';
      const row = document.getElementById('sr-' + i);
      const fill = document.getElementById('sf-' + i);
      const txt = document.getElementById('sp-' + i);
      fill.style.width = pct;
      txt.textContent = pct;
      if(!active || v <= 0.005){
        row.className = 's-row';
      }else if(d.digit !== null && String(d.digit) === String(i)){
        row.className = 's-row top';
      }else if(v >= 0.35){
        row.className = 's-row warn';
      }else{
        row.className = 's-row low';
      }
    }
  }catch(e){
    // ignore transient fetch errors
  }
}
pollState();
setInterval(pollState, 350);
</script>
</body>
</html>
"""


@app.route("/", methods=["GET"])
def index():
    return Response(PAGE_HTML, mimetype="text/html; charset=utf-8")


if __name__ == "__main__":
    from waitress import serve

    print(
        f"[smartsort-video] starting waitress on http://{HOST}:{PORT} (threads=16)",
        flush=True,
    )
    serve(app, host=HOST, port=PORT, threads=16, channel_timeout=60)
