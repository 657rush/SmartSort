#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
木子晓汶一代仿真 — 运行配置辅助模块

负责:
  - 开发目录 / PyInstaller 冻结目录的路径解析（配置文件、打包资源）
  - 虚拟俯拍摄像头的位姿配置（读取/保存/限位/预设/几何换算）
  - 首次运行的渲染显卡选择（写入 HKCU 图形首选项并按需重启自身）
"""

import hashlib
import json
import math
import os
import shutil
import subprocess
import sys

APP_NAME = "MuziSim"


# ======================== 路径 ========================

def is_frozen():
    return bool(getattr(sys, "frozen", False))


def app_dir():
    """可写的程序目录: 冻结后是 exe 所在目录, 开发时是 sim 目录。"""
    if is_frozen():
        return os.path.dirname(os.path.abspath(sys.executable))
    return os.path.dirname(os.path.abspath(__file__))


_RESOURCE_TREES = ("model_a_dummy", "assets")
_STAGED_ROOT = None


def _is_ascii_path(path):
    try:
        path.encode("ascii")
        return True
    except UnicodeEncodeError:
        return False


def _source_resource_root():
    base = getattr(sys, "_MEIPASS", None)
    if not base:
        base = os.path.dirname(os.path.abspath(__file__))
    return base


def _pick_ascii_cache_root():
    """选一个纯 ASCII、可写的缓存目录（避免中文 Windows 用户名/桌面路径）。"""
    candidates = []
    local_app = os.environ.get("LOCALAPPDATA")
    if local_app:
        candidates.append(os.path.join(local_app, APP_NAME, "runtime"))
    public_dir = os.environ.get("PUBLIC") or r"C:\Users\Public"
    candidates.append(os.path.join(public_dir, APP_NAME, "runtime"))
    candidates.append(os.path.join(r"C:\ProgramData", APP_NAME, "runtime"))
    for cand in candidates:
        if not _is_ascii_path(cand):
            continue
        try:
            os.makedirs(cand, exist_ok=True)
            probe = os.path.join(cand, ".write_test")
            with open(probe, "w", encoding="utf-8") as f:
                f.write("ok")
            os.remove(probe)
            return cand
        except Exception:
            continue
    return None


def _tree_signature(base):
    entries = []
    for name in _RESOURCE_TREES:
        src = os.path.join(base, name)
        if not os.path.isdir(src):
            continue
        for dirpath, _, files in os.walk(src):
            for fn in sorted(files):
                fp = os.path.join(dirpath, fn)
                try:
                    st = os.stat(fp)
                    entries.append(f"{os.path.relpath(fp, base)}|{st.st_size}|{int(st.st_mtime)}")
                except OSError:
                    pass
    return hashlib.md5("\n".join(entries).encode("utf-8")).hexdigest()


def _stage_resources_to_ascii(base):
    """PyBullet 的 C++ 加载器不支持 Windows 中文路径：把模型/地面缓存到纯 ASCII 目录。"""
    dst_root = _pick_ascii_cache_root()
    if not dst_root:
        return base
    sig = _tree_signature(base)
    marker = os.path.join(dst_root, "stage.sig")
    try:
        with open(marker, "r", encoding="utf-8") as f:
            old_sig = f.read().strip()
    except Exception:
        old_sig = ""
    need_copy = old_sig != sig
    if not need_copy:
        for name in _RESOURCE_TREES:
            if os.path.isdir(os.path.join(base, name)) and not os.path.isdir(os.path.join(dst_root, name)):
                need_copy = True
                break
    if need_copy:
        try:
            for name in _RESOURCE_TREES:
                src = os.path.join(base, name)
                dst = os.path.join(dst_root, name)
                if os.path.isdir(src):
                    if os.path.isdir(dst):
                        shutil.rmtree(dst, ignore_errors=True)
                    shutil.copytree(src, dst)
            with open(marker, "w", encoding="utf-8") as f:
                f.write(sig)
        except Exception:
            return base
    return dst_root


def _resource_root():
    global _STAGED_ROOT
    base = _source_resource_root()
    # 非 ASCII 路径或过长路径（Windows MAX_PATH 限制）统一走 ASCII 缓存
    if os.name == "nt" and (not _is_ascii_path(base) or len(base) > 180):
        if _STAGED_ROOT is None:
            _STAGED_ROOT = _stage_resources_to_ascii(base)
        return _STAGED_ROOT
    return base


def resource_path(*parts):
    """只读资源目录: 冻结后是 PyInstaller 解包目录, 开发时是 sim 目录。

    若资源位于中文路径下（PyBullet 无法直接加载），会自动转用 ASCII 缓存目录。
    """
    return os.path.join(_resource_root(), *parts)


def config_dir():
    d = os.path.join(app_dir(), "config")
    os.makedirs(d, exist_ok=True)
    return d


def load_json(name, default):
    path = os.path.join(config_dir(), name)
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        out = dict(default)
        if isinstance(data, dict):
            for k in default:
                if k in data:
                    out[k] = data[k]
        return out
    except Exception:
        return dict(default)


def save_json(name, data):
    path = os.path.join(config_dir(), name)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    os.replace(tmp, path)


# ======================== 虚拟俯拍摄像头 ========================
# 位置单位 mm; tilt=偏离竖直向下的倾角(0°=正俯视); yaw=绕竖直轴旋转; fov=竖直视场角。
# 默认值与旧版硬编码保持完全一致: (155, 0, 500) mm, 竖直向下, 图像上方朝 +X, fov 56°。

CAMERA_DEFAULT = {
    "x_mm": 155.0,
    "y_mm": 0.0,
    "z_mm": 500.0,
    "tilt_deg": 0.0,
    "yaw_deg": 0.0,
    "fov_deg": 56.0,
}

CAMERA_LIMITS = {
    "x_mm": (-400.0, 800.0),
    "y_mm": (-500.0, 500.0),
    "z_mm": (150.0, 1500.0),
    "tilt_deg": (0.0, 85.0),
    "yaw_deg": (-180.0, 180.0),
    "fov_deg": (20.0, 100.0),
}

# 预览预设: 默认 500mm 俯拍 / 全景（抬高一点并缩小视场角，把四格料格与底座一起框住）
CAMERA_PRESETS = {
    "default": dict(CAMERA_DEFAULT),
    "full": {
        "x_mm": 165.0,
        "y_mm": 0.0,
        "z_mm": 560.0,
        "tilt_deg": 0.0,
        "yaw_deg": 0.0,
        "fov_deg": 52.0,
    },
}

CAMERA_LABELS = {
    "x_mm": "X (mm)",
    "y_mm": "Y (mm)",
    "z_mm": "Z (mm)",
    "tilt_deg": "倾角 (°)",
    "yaw_deg": "偏航 (°)",
    "fov_deg": "FOV (°)",
}


def normalize_camera(cfg):
    out = {}
    for k, default in CAMERA_DEFAULT.items():
        try:
            v = float(cfg.get(k, default))
        except Exception:
            v = default
        if not math.isfinite(v):
            v = default
        if k == "yaw_deg":
            # 偏航角按圆周循环，360° 旋转后自动归一化
            v = ((v + 180.0) % 360.0) - 180.0
            if abs(v + 180.0) < 1e-9:
                v = 180.0
        else:
            lo, hi = CAMERA_LIMITS[k]
            v = min(max(v, lo), hi)
        out[k] = round(v, 3)
    return out


def load_camera_config():
    return normalize_camera(load_json("camera.json", CAMERA_DEFAULT))


def save_camera_config(cfg):
    save_json("camera.json", normalize_camera(cfg))


def camera_frame(cfg):
    """由 UI 配置换算相机几何量（全部使用标准列表, 避免额外依赖 numpy）。

    返回 dict: pos, target, up, fwd, right (单位 m) 以及 fov (度)。
    相机始终"看向"z=0 桌面: target 为视线与桌面 z=0 的交点。
    """
    c = normalize_camera(cfg)
    pos = [c["x_mm"] / 1000.0, c["y_mm"] / 1000.0, c["z_mm"] / 1000.0]
    th = math.radians(c["tilt_deg"])
    ya = math.radians(c["yaw_deg"])
    st, ct = math.sin(th), math.cos(th)
    sy, cy = math.sin(ya), math.cos(ya)

    fwd = [st * cy, st * sy, -ct]
    up = [ct * cy, ct * sy, st]
    # right = fwd x up （右手系，对应屏幕向右方向）
    right = [
        fwd[1] * up[2] - fwd[2] * up[1],
        fwd[2] * up[0] - fwd[0] * up[2],
        fwd[0] * up[1] - fwd[1] * up[0],
    ]

    if th < 1e-6:
        dist = pos[2]
    else:
        dist = pos[2] / ct
    target = [pos[0] + fwd[0] * dist, pos[1] + fwd[1] * dist, 0.0]

    return {
        "pos": pos,
        "target": target,
        "up": up,
        "fwd": fwd,
        "right": right,
        "fov": c["fov_deg"],
        "cfg": c,
    }


# ======================== 渲染显卡首选项（仅 Windows） ========================

_GPU_REG_PATH = r"Software\Microsoft\DirectX\UserGpuPreferences"
_GPU_CFG_DEFAULT = {"configured": False, "mode": "auto", "adapter": ""}


def load_gpu_config():
    return load_json("gpu.json", _GPU_CFG_DEFAULT)


def list_gpu_adapters():
    """通过 WMI 枚举本机物理显卡（过滤虚拟显示器/远程显示适配器）。"""
    adapters = []
    try:
        ps = (
            "Get-CimInstance Win32_VideoController | "
            "Select-Object Name,AdapterCompatibility | ConvertTo-Json -Compress"
        )
        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        out = subprocess.check_output(
            ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", ps],
            creationflags=creationflags,
            timeout=10,
            text=True,
            encoding="utf-8",
            errors="ignore",
            stdin=subprocess.DEVNULL,
        ).strip()
        if out:
            data = json.loads(out)
            if isinstance(data, dict):
                data = [data]
            skip_words = (
                "virtual", "remote", "oray", "gameviewer", "parsec",
                "basic display", "idd", "todesk", "sunlogin",
            )
            seen = set()
            for d in data:
                name = str(d.get("Name") or "").strip()
                if not name or name in seen:
                    continue
                low = name.lower()
                if any(w in low for w in skip_words):
                    continue
                seen.add(name)
                vendor = str(d.get("AdapterCompatibility") or "").strip()
                up = name.upper()
                if any(k in up for k in ("NVIDIA", "GEFORCE", "RTX", "GTX", "QUADRO", "RADEON RX", "RADEON PRO")):
                    kind = "high"
                else:
                    kind = "low"
                adapters.append({"name": name, "vendor": vendor, "kind": kind})
    except Exception:
        pass
    # 独显排前面
    adapters.sort(key=lambda a: 0 if a["kind"] == "high" else 1)
    return adapters


def _reg_exe_add(name, value):
    """回退方案：调用系统自带 reg.exe 写入（部分环境会拦截 Python winreg API）。"""
    creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    res = subprocess.run(
        ["reg.exe", "add", "HKCU\\" + _GPU_REG_PATH, "/v", name, "/t", "REG_SZ", "/d", value, "/f"],
        creationflags=creationflags, stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=10,
    )
    if res.returncode != 0:
        print(
            f"[GPU] reg.exe add 失败 rc={res.returncode} out={res.stdout!r} err={res.stderr!r}",
            flush=True,
        )
    return res.returncode == 0


def _reg_exe_delete(name):
    creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    res = subprocess.run(
        ["reg.exe", "delete", "HKCU\\" + _GPU_REG_PATH, "/v", name, "/f"],
        creationflags=creationflags, stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=10,
    )
    return res.returncode == 0


def apply_gpu_preference(exe_path, mode):
    """把选择写入 Windows 按程序图形首选项。返回是否改动了注册表。

    mode: "high" -> GpuPreference=2 (高性能); "low" -> 1 (节能); "auto" -> 删除条目。
    条目只针对传入的 exe 路径，不影响其他程序。
    """
    if os.name != "nt":
        return False
    import winreg

    name = os.path.abspath(exe_path)
    want = None if mode == "auto" else ("GpuPreference=2;" if mode == "high" else "GpuPreference=1;")
    cur = None
    try:
        try:
            key = winreg.OpenKey(winreg.HKEY_CURRENT_USER, _GPU_REG_PATH, 0, winreg.KEY_READ | winreg.KEY_SET_VALUE)
        except FileNotFoundError:
            key = winreg.CreateKeyEx(winreg.HKEY_CURRENT_USER, _GPU_REG_PATH, 0, winreg.KEY_WRITE)
        try:
            try:
                cur, _ = winreg.QueryValueEx(key, name)
            except FileNotFoundError:
                cur = None
            if want is not None:
                if cur == want:
                    return False
                winreg.SetValueEx(key, name, 0, winreg.REG_SZ, want)
                return True
            if cur is not None:
                winreg.DeleteValue(key, name)
                return True
            return False
        finally:
            winreg.CloseKey(key)
    except Exception as exc:
        # 极少数安全软件/受限环境会拒绝 winreg API，改用系统 reg.exe 回退
        print(f"[GPU] winreg 写入失败，尝试 reg.exe 回退: {exc}", flush=True)
        if want is not None:
            changed = cur != want
            if not changed:
                return False
            return _reg_exe_add(name, want)
        if cur is not None:
            return _reg_exe_delete(name)
        # 无法确定当前值：尝试读取失败时直接按删除处理但只在真有值时通知调用方
        return False


def show_gpu_dialog(adapters):
    """首次运行弹窗: 选择渲染显卡。返回 {"mode": ..., "adapter": ...}。"""
    import tkinter as tk

    options = [("auto", "自动（由 Windows 决定，推荐）", "", "#94a3b8")]
    for a in adapters:
        if a["kind"] == "high":
            label = "高性能 — " + a["name"]
            tag, color = "独显渲染", "#34d399"
        else:
            label = "节能 — " + a["name"]
            tag, color = "核显渲染", "#38bdf8"
        options.append((a["kind"], label, tag, color))

    root = tk.Tk()
    root.title("首次运行 · 选择渲染显卡")
    root.configure(bg="#11161f")
    root.resizable(False, False)
    try:
        root.attributes("-topmost", True)
    except Exception:
        pass

    win_w, win_h = 520, 120 + 62 * len(options) + 86
    sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
    x = max(0, (sw - win_w) // 2)
    y = max(0, (sh - win_h) // 2 - 30)
    root.geometry(f"{win_w}x{win_h}+{x}+{y}")

    font_title = ("Microsoft YaHei UI", 12, "bold")
    font_norm = ("Microsoft YaHei UI", 10)
    font_small = ("Microsoft YaHei UI", 8)
    font_tag = ("Microsoft YaHei UI", 8, "bold")

    tk.Label(
        root, text="选择本仿真的渲染显卡", bg="#11161f", fg="#e6edf7", font=font_title,
    ).pack(anchor="w", padx=20, pady=(16, 2))
    tk.Label(
        root,
        text="仅对 MuziSim 生效，可随时运行「重新选择显卡.bat」修改；后续启动自动沿用。",
        bg="#11161f", fg="#94a3b8", font=font_small,
    ).pack(anchor="w", padx=20, pady=(0, 8))

    sel = tk.IntVar(value=0)

    def make_card(idx, label, tag, color):
        frame = tk.Frame(
            root, bg="#18202c", highlightbackground="#283548", highlightthickness=1, padx=10, pady=7,
        )
        frame.pack(fill="x", padx=20, pady=4)
        rb = tk.Radiobutton(
            frame, text=label, variable=sel, value=idx,
            bg="#18202c", fg="#e6edf7", selectcolor="#0f172a",
            activebackground="#18202c", activeforeground="#34d399",
            font=font_norm, anchor="w", highlightthickness=0, bd=0,
        )
        rb.pack(side="left", fill="x", expand=True)
        if tag:
            tk.Label(frame, text=tag, bg="#18202c", fg=color, font=font_tag).pack(side="right")
        for w in (frame, rb):
            w.bind("<Button-1>", lambda _e, i=idx: sel.set(i))

    for i, (mode, label, tag, color) in enumerate(options):
        make_card(i, label, tag, color)

    result = {"mode": "auto", "adapter": ""}

    def on_ok():
        mode, _, _, _ = options[sel.get()]
        result["mode"] = mode
        if mode != "auto":
            for a in adapters:
                if a["kind"] == mode:
                    result["adapter"] = a["name"]
                    break
        root.destroy()

    btn_row = tk.Frame(root, bg="#11161f")
    btn_row.pack(fill="x", padx=20, pady=(10, 14))
    tk.Button(
        btn_row, text="确定并启动", command=on_ok,
        bg="#10b981", fg="#052e16", activebackground="#34d399",
        font=("Microsoft YaHei UI", 10, "bold"), relief="flat", padx=18, pady=7,
    ).pack(side="right")
    tk.Label(
        btn_row, text="提示：选错也不会损坏任何东西，重新选择即可。",
        bg="#11161f", fg="#64748b", font=font_small,
    ).pack(side="left")

    root.protocol("WM_DELETE_WINDOW", on_ok)
    root.mainloop()
    return result


def _relaunch_self(skip_flag="--gpu-reset"):
    """以相同参数重启自身（用于让新写入的显卡首选项在本进程启动前生效）。"""
    args = [a for a in sys.argv[1:] if a != skip_flag]
    env = dict(os.environ)
    env["MUZISIM_GPU_RELAUNCHED"] = "1"
    subprocess.Popen([sys.executable] + args, env=env, close_fds=True)


def ensure_gpu_preference(force_reset=False):
    """首次运行选显卡；以后自动沿用配置并维护注册表。

    返回 (config, relaunched)。relaunched=True 时调用方应立即退出，
    由新拉起的进程继续启动仿真。
    """
    cfg = load_gpu_config()
    if force_reset:
        cfg["configured"] = False

    env_choice = os.environ.get("MUZISIM_GPU_TEST_CHOICE", "").strip().lower()
    if not cfg.get("configured"):
        adapters = list_gpu_adapters()
        if env_choice in ("auto", "high", "low"):
            cfg = {"configured": True, "mode": env_choice, "adapter": ""}
            if env_choice != "auto":
                for a in adapters:
                    if a["kind"] == env_choice:
                        cfg["adapter"] = a["name"]
                        break
        elif len(adapters) <= 1:
            cfg = {"configured": True, "mode": "auto", "adapter": ""}
        else:
            choice = show_gpu_dialog(adapters)
            cfg = {
                "configured": True,
                "mode": choice.get("mode", "auto"),
                "adapter": choice.get("adapter", ""),
            }
        save_json("gpu.json", cfg)

    if is_frozen() and os.name == "nt" and os.environ.get("MUZISIM_GPU_NO_REGISTRY") != "1":
        changed = apply_gpu_preference(sys.executable, cfg.get("mode", "auto"))
        if changed and os.environ.get("MUZISIM_GPU_RELAUNCHED") != "1":
            _relaunch_self()
            return cfg, True
    return cfg, False