#!/usr/bin/env python3
"""ESP32-CAM 实时手势数字识别 (YOLOv8) + Flask 网页 MPJEG 流"""
import io
import os
import time
import urllib.request

import cv2
import numpy as np
from flask import Flask, Response, jsonify, render_template_string
from ultralytics import YOLO

ESP_URL = os.environ.get("ESP_URL", "http://192.168.10.243/capture")
MODEL = os.environ.get("MODEL", "ref-repo/Outputs/best.pt")
PORT = int(os.environ.get("PORT", 8000))
CONF = float(os.environ.get("CONF", 0.35))

app = Flask(__name__)
model = YOLO(MODEL)
STATE = {"digit": None, "conf": 0.0, "boxes": 0}

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>ESP32-CAM 手势数字</title>
<style>
 body{margin:0;background:#0f1115;color:#e8e8e8;font-family:system-ui,sans-serif;text-align:center}
 h1{font-size:18px;padding:10px;font-weight:500;color:#9aa}
 .wrap{display:flex;justify-content:center;gap:16px;align-items:flex-start;padding:6px}
 img{max-width:68vw;max-height:78vh;border-radius:8px;border:1px solid #2a2f3a}
 .panel{min-width:180px;background:#171b22;border:1px solid #2a2f3a;border-radius:8px;padding:16px}
 .num{font-size:96px;font-weight:700;line-height:1;color:#4ade80;font-variant-numeric:tabular-nums}
 .num.none{color:#5b6270;font-size:64px}
 .lbl{font-size:12px;color:#7a8290;margin-top:8px;letter-spacing:1px}
 .meta{font-size:12px;color:#5b6270;margin-top:14px}
</style></head>
<body>
 <h1>ESP32-CAM · YOLOv8 手势数字</h1>
 <div class="wrap">
   <img id="v" src="/stream">
   <div class="panel">
     <div class="lbl">识别结果</div>
     <div id="num" class="num none">-</div>
     <div class="meta" id="meta">等待数据</div>
   </div>
 </div>
<script>
setInterval(async () => {
  try {
    const r = await fetch('/state');
    const d = await r.json();
    const n = document.getElementById('num');
    if (d.digit === null) { n.textContent = '-'; n.className = 'num none'; }
    else { n.textContent = d.digit; n.className = 'num'; }
    document.getElementById('meta').textContent =
      d.digit === null ? '未检测到手' : `${(d.conf*100).toFixed(0)}% · ${d.boxes} 个框`;
  } catch(e) {}
}, 300);
</script>
</body></html>"""


def grab(url=ESP_URL, timeout=3.0):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        data = r.read()
    return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)


def draw(img, results):
    best = None  # (conf, cls)
    for b in results.boxes:
        x1, y1, x2, y2 = [int(v) for v in b.xyxy[0].tolist()]
        cls = int(b.cls[0])
        conf = float(b.conf[0])
        if conf < CONF:
            continue
        label = str(model.names[cls])
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 220, 120), 2)
        cv2.putText(img, f"{label} {conf:.2f}", (x1, max(y1 - 8, 16)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 220, 120), 2)
        if best is None or conf > best[0]:
            best = (conf, label)
    n = len(results.boxes)
    if best:
        STATE.update(digit=best[1], conf=round(best[0], 3), boxes=n)
    else:
        STATE.update(digit=None, conf=0.0, boxes=n)
    return img


def gen():
    while True:
        t0 = time.time()
        try:
            img = grab()
            if img is None:
                time.sleep(0.2)
                continue
            res = model(img, imgsz=416, conf=CONF, verbose=False)[0]
            img = draw(img, res)
            fps = 1.0 / max(time.time() - t0, 1e-3)
            cv2.putText(img, f"{fps:.1f} fps", (10, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
            ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                       + buf.tobytes() + b"\r\n")
        except Exception as e:
            print("loop error:", e)
            time.sleep(0.3)


@app.route("/")
def index():
    return render_template_string(PAGE)


@app.route("/stream")
def stream():
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/state")
def state():
    return jsonify(STATE)


if __name__ == "__main__":
    print(f"model={MODEL}")
    print(f"source={ESP_URL}")
    print(f"→ http://0.0.0.0:{PORT}")
    app.run(host="0.0.0.0", port=PORT, threaded=True)
