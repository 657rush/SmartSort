#!/usr/bin/env python3
"""ESP32-CAM + YOLOv8 on Ascend NPU, Flask MJPEG preview.

Runs on the Orange Pi via mindx.sdk (mxVision), which is the only
working NPU inference path on this board (raw acl.mdl.execute fails).

  source /usr/local/Ascend/ascend-toolkit/set_env.sh
  source /usr/local/Ascend/mxVision-6.0.0.SPC2/set_env.sh
  /usr/local/miniconda3/bin/python npu_web.py
"""
import os
import time
import urllib.request

import cv2
import numpy as np
from flask import Flask, Response, jsonify, render_template_string
from mindx.sdk import base, Tensor

ESP_URL = os.environ.get("ESP_URL", "http://192.168.10.243/capture")
OM = os.environ.get("OM", "/root/best_om.om")
PORT = int(os.environ.get("PORT", 8000))
CONF = float(os.environ.get("CONF", 0.35))
NMS = 0.45
IMG = 416
NAMES = {0: "0", 1: "1", 2: "2", 3: "3", 4: "4", 5: "5"}

base.mx_init()
model = base.model(modelPath=OM, deviceId=0)
print(f"NPU model loaded: {OM}", flush=True)

STATE = {"digit": None, "conf": 0.0, "boxes": 0, "ms": 0, "fps": 0.0}


def grab(url=ESP_URL, timeout=3.0):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        data = r.read()
    return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)


def infer(img):
    h, w = img.shape[:2]
    s = IMG / max(h, w)
    nw, nh = int(round(w * s)), int(round(h * s))
    canvas = np.full((IMG, IMG, 3), 114, np.uint8)
    canvas[:nh, :nw] = cv2.resize(img, (nw, nh))
    blob = canvas[:, :, ::-1].astype(np.float32) / 255.0
    blob = np.ascontiguousarray(blob.transpose(2, 0, 1)[None, ...])
    out = model.infer([Tensor(blob)])[0]
    out.to_host()
    # mxVision returns (1, 4+nc, N) - flatten to (N, 4+nc)
    arr = np.asarray(out).reshape(-1)
    return arr.reshape(10, -1).T, s


def decode(pred, s):
    cls_scores = pred[:, 4:]
    ids = cls_scores.argmax(1)
    conf = cls_scores.max(1)
    keep = conf > CONF
    if not keep.any():
        return []
    p = pred[keep]
    c = ids[keep]
    f = conf[keep]
    cx, cy, bw, bh = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
    rects = np.stack([(cx - bw / 2) / s, (cy - bh / 2) / s,
                      bw / s, bh / s], 1)
    idxs = cv2.dnn.NMSBoxes(rects.tolist(), f.tolist(), CONF, NMS)
    return [(int(c[i]), float(f[i]), [int(v) for v in rects[i]])
            for i in np.array(idxs).flatten()]


PAGE = """<!doctype html><html><head><meta charset="utf-8">
<title>ESP32-CAM · NPU 手势</title>
<style>
 body{margin:0;background:#0f1115;color:#e8e8e8;
      font-family:system-ui,-apple-system,sans-serif;text-align:center}
 h1{font-size:17px;padding:10px;font-weight:500;color:#9aa}
 .wrap{display:flex;justify-content:center;gap:16px;align-items:flex-start;padding:6px}
 img{max-width:66vw;max-height:78vh;border-radius:8px;border:1px solid #2a2f3a}
 .panel{min-width:180px;background:#171b22;border:1px solid #2a2f3a;
        border-radius:8px;padding:16px}
 .num{font-size:92px;font-weight:700;line-height:1;color:#4ade80;
      font-variant-numeric:tabular-nums}
 .num.none{color:#5b6270;font-size:56px}
 .lbl{font-size:12px;color:#7a8290;letter-spacing:1px}
 .meta{font-size:12px;color:#5b6270;margin-top:12px;line-height:1.7}
</style></head><body>
<h1>ESP32-CAM · YOLOv8 on Ascend NPU</h1>
<div class="wrap">
 <img src="/stream">
 <div class="panel">
  <div class="lbl">识别结果</div>
  <div id="num" class="num none">-</div>
  <div class="meta" id="meta">等待</div>
 </div>
</div>
<script>
setInterval(async()=>{try{
 const d=await (await fetch('/state')).json();
 const n=document.getElementById('num');
 n.textContent = d.digit===null ? '-' : d.digit;
 n.className = d.digit===null ? 'num none' : 'num';
 document.getElementById('meta').innerHTML = d.digit===null
   ? '未检测到手'
   : `${(d.conf*100).toFixed(0)}% 置信度<br>${d.boxes} 个框<br>NPU ${d.ms}ms`;
}catch(e){}},300);
</script></body></html>"""


app = Flask(__name__)


def gen():
    while True:
        t0 = time.time()
        try:
            img = grab()
            if img is None:
                time.sleep(0.2)
                continue
            pred, s = infer(img)
            dets = decode(pred, s)

            best = None
            for cid, conf, (x, y, bw, bh) in dets:
                cv2.rectangle(img, (x, y), (x + bw, y + bh), (0, 220, 120), 2)
                cv2.putText(img, f"{NAMES[cid]} {conf:.2f}",
                            (x, max(y - 8, 16)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0, 220, 120), 2)
                if best is None or conf > best[0]:
                    best = (conf, NAMES[cid])

            ms = int((time.time() - t0) * 1000)
            STATE.update(digit=best[1] if best else None,
                         conf=round(best[0], 3) if best else 0.0,
                         boxes=len(dets), ms=ms)
            cv2.putText(img, f"{ms} ms", (10, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
            ok, buf = cv2.imencode(".jpg", img,
                                   [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                       + buf.tobytes() + b"\r\n")
        except Exception as e:
            print("loop error:", repr(e), flush=True)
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
    print(f"src={ESP_URL} om={OM} -> http://0.0.0.0:{PORT}", flush=True)
    app.run(host="0.0.0.0", port=PORT, threaded=True)
