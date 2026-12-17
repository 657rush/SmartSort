#!/usr/bin/env python3
"""Run the hand-gesture YOLOv8 .om through mxVision mindx.sdk on the NPU."""
import sys, time, ctypes, urllib.request
import numpy as np
import cv2

from mindx.sdk import base, Tensor

OM = "/root/best_om.om"
IMG = 416
NCLASS = 6
NAMES = {0: "0", 1: "1", 2: "2", 3: "3", 4: "4", 5: "5"}

base.mx_init()
model = base.model(modelPath=OM, deviceId=0)
print("model loaded:", OM)

data = urllib.request.urlopen("http://192.168.10.243/capture", timeout=5).read()
img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
h, w = img.shape[:2]
print("frame", img.shape)

s = IMG / max(h, w)
nw, nh = int(round(w * s)), int(round(h * s))
canvas = np.full((IMG, IMG, 3), 114, np.uint8)
canvas[:nh, :nw] = cv2.resize(img, (nw, nh))

blob = canvas[:, :, ::-1].astype(np.float32) / 255.0
blob = np.ascontiguousarray(blob.transpose(2, 0, 1)[None, ...])
print("blob", blob.shape, blob.dtype)

t0 = time.time()
out = model.infer([Tensor(blob)])[0]
out.to_host()
ms = (time.time() - t0) * 1000
print(f"infer {ms:.1f} ms")

arr = np.array(out) if not isinstance(out, np.ndarray) else out
print("out shape", arr.shape, "max", float(arr.max()))

# YOLOv8: (1, 4+nc, N) -> (N, 4+nc)
if arr.ndim == 3:
    p = arr[0].T
else:
    p = arr
cls = p[:, 4:]
ids = cls.argmax(1)
conf = cls.max(1)
keep = conf > 0.35
print("detections >0.35:", int(keep.sum()))
for i in np.where(keep)[0][:8]:
    cx, cy, bw, bh = p[i, :4]
    print(f"  cls={NAMES[int(ids[i])]} conf={conf[i]:.3f} "
          f"box=({cx-bw/2:.0f},{cy-bh/2:.0f},{cx+bw/2:.0f},{cy+bh/2:.0f})")
