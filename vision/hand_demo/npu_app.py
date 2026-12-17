#!/usr/bin/env python3
"""ESP32-CAM + YOLOv8 .om on Ascend NPU, Flask MJPEG preview."""
import os
import sys
import time
import urllib.request

import cv2
import numpy as np
from flask import Flask, Response, jsonify, render_template_string

sys.path.insert(0, "/usr/local/Ascend/ascend-toolkit/latest/python/site-packages")
import acl  # noqa: E402

ESP_URL = os.environ.get("ESP_URL", "http://192.168.10.243/capture")
OM = os.environ.get("OM", "/root/best_om.om")
PORT = int(os.environ.get("PORT", 8000))
CONF = float(os.environ.get("CONF", 0.35))
NMS = 0.45
IMG = 416
NCLASS = 6
NAMES = {0: "0", 1: "1", 2: "2", 3: "3", 4: "4", 5: "5"}

# ---------------- ACL init ----------------
acl.init()
dev = acl.rt.set_device(0)
ctx, _ = acl.rt.create_context(dev)
stream, _ = acl.rt.create_stream()

mdl_id, _ = acl.mdl.load_from_file(OM)
desc = acl.mdl.get_desc(mdl_id)
in_size = acl.mdl.get_input_size_by_index(desc, 0)
out_size = acl.mdl.get_output_size_by_index(desc, 0)

dev_in, _ = acl.rt.malloc(in_size, 0)
dev_out, _ = acl.rt.malloc(out_size, 0)
host_in, _ = acl.rt.malloc_host(in_size)
host_out, _ = acl.rt.malloc_host(out_size)


def infer(img_bgr):
    """img -> padded 416x416 -> numpy output (1,10,3549) or similar."""
    h, w = img_bgr.shape[:2]
    s = IMG / max(h, w)
    nw, nh = int(round(w * s)), int(round(h * s))
    resized = cv2.resize(img_bgr, (nw, nh))
    canvas = np.full((IMG, IMG, 3), 114, np.uint8)
    canvas[:nh, :nw] = resized

    inp = canvas[:, :, ::-1].astype(np.float32) / 255.0   # BGR->RGB, normalize
    inp = np.ascontiguousarray(inp.transpose(2, 0, 1)[None, ...])

    acl.rt.memcpy(host_in, in_size, inp.ctypes.data, in_size, 3)  # H2D
    acl.rt.memcpy(dev_in, in_size, host_in, in_size, 1)
    acl.mdl.execute(mdl_id, [dev_in], [dev_out])
    acl.rt.memcpy(host_out, out_size, dev_out, out_size, 2)       # D2H

    out = np.frombuffer(host_out, dtype=np.float32).copy()
    return out.reshape(4 + NCLASS, -1), s, nw, nh


def postprocess(raw, s, nw, nh, shape):
    boxes, scores, cls_ids = [], [], []
    pred = raw.T                      # (3549, 10)
    cls_scores = pred[:, 4:]
    cls_ids_ = cls_scores.argmax(1)
    conf = cls_scores.max(1)
    keep = conf > CONF
    if not keep.any():
        return []

    b = pred[keep]
    c = cls_ids_[keep]
    f = conf[keep]
    cx, cy, bw, bh = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    x1 = (cx - bw / 2) / s
    y1 = (cy - bh / 2) / s
    x2 = (cx + bw / 2) / s
    y2 = (cy + bh / 2) / s
    rects = np.stack([x1, y1, x2 - x1, y2 - y1], 1)
    idxs = cv2.dnn.NMSBoxes(rects.tolist(), f.tolist(), CONF, NMS)
    out = []
    for i in np.array(idxs).flatten():
        out.append((int(c[i]), float(f[i]), [int(v) for v in rects[i]]))
    return out


def grab(url=ESP_URL, timeout=3.0):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        data = r.read()
    return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)


STATE = {"digit": None, "conf": 0.0, "boxes": 0, "ms": 0}

PAGE = """<!doctype html><html><head><meta charset="utf-8">
<title>ESP32-CAM · NPU 手势</title>
<style>
 body{margin:0;background:#0f1115;color:#e8e8e8;font-family:system-ui,sans-serif;text-align:center}
 h1{font-size:17px;padding:10px;font-weight:500;color:#9aa}
 .wrap{display:flex;justify-content:center;gap:16px;align-items:flex-start;padding:6px}
 img{max-width:66vw;max-height:78vh;border-radius:8px;border:1px solid #2a2f3a}
 .panel{min-width:170px;background:#171b22;border:1px solid #2a2f3a;border-radius:8px;padding:16px}
 .num{font-size:92px;font-weight:700;line-height:1;color:#4ade80}
 .num.none{color:#5b6270;font-size:56px}
 .lbl{font-size:12px;color:#7a8290;letter-spacing:1px}
 .meta{font-size:12px;color:#5b6270;margin-top:12px}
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
 n.textContent = d.digit===null?'-':d.digit;
 n.className = d.digit===null?'num none':'num';
 document.getElementById('meta').textContent =
   d.digit===null?'未检测到手':`${(d.conf*100).toFixed(0)}% · ${d.ms}ms`;
}catch(e){}},300);
</script></body></html>"""


def gen():
    while True:
        t0 = time.time()
        try:
            img = grab()
            if img is None:
                time.sleep(0.2); continue
            raw, s, nw, nh = infer(img)
            dets = postprocess(raw, s, nw, nh, img.shape)
            best = None
            for cid, conf, (x, y, bw, bh) in dets:
                cv2.rectangle(img, (x, y), (x + bw, y + bh), (0, 220, 120), 2)
                cv2.putText(img, f"{NAMES[cid]} {conf:.2f}", (x, max(y - 8, 16)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 220, 120), 2)
                if best is None or conf > best[0]:
                    best = (conf, NAMES[cid])
            ms = int((time.time() - t0) * 1000)
            STATE.update(digit=best[1] if best else None,
                         conf=round(best[0], 3) if best else 0.0,
                         boxes=len(dets), ms=ms)
            cv2.putText(img, f"{ms} ms", (10, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
            ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                       + buf.tobytes() + b"\r\n")
        except Exception as e:
            print("loop error:", repr(e))
            time.sleep(0.3)


app = Flask(__name__)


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
    print(f"om={OM} src={ESP_URL}")
    app.run(host="0.0.0.0", port=PORT, threaded=True)
