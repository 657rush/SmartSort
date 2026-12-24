"""Configuration loader for SmartSort OneNET Web Control Demo."""
import os
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent


def _load_dotenv(env_path: Path) -> None:
    """Minimal .env parser (no external python-dotenv dependency)."""
    if not env_path.is_file():
        return
    try:
        for raw_line in env_path.read_text(encoding="utf-8").splitlines():
            line = raw_line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, val = line.split("=", 1)
            key = key.strip()
            val = val.strip().strip('"').strip("'")
            if key and key not in os.environ:
                os.environ[key] = val
    except OSError:
        pass


_load_dotenv(BASE_DIR / ".env")

_PLACEHOLDERS = {
    "",
    "YOUR_USER_ID",
    "YOUR_ACCESS_KEY",
    "YOUR_PRODUCT_ID",
    "YOUR_DEVICE_KEY",
    "YOUR_SERVER_IP",
    "CHANGE_ME_PUSH_TOKEN",
}


def _is_configured(val: str) -> bool:
    return bool(val and val.strip() not in _PLACEHOLDERS)


HOST = os.environ.get("HOST", "0.0.0.0")
PORT = int(os.environ.get("PORT", "8085"))

# Video stream URL shown in the Web UI.
# Keep "/stream" when serving MJPEG from this process (or behind same origin).
# When running locally while video pushes to your cloud server, set:
#   VIDEO_STREAM_URL=http://YOUR_SERVER_IP:8084/stream
VIDEO_STREAM_URL = os.environ.get("VIDEO_STREAM_URL", "/stream")
PUSH_TOKEN = os.environ.get("PUSH_TOKEN", "CHANGE_ME_PUSH_TOKEN")
OFFLINE_SEC = float(os.environ.get("OFFLINE_SEC", "5.0"))

# China Mobile OneNET OpenAPI & MQTT credentials (placeholders by default)
ONENET_API_DOMAIN = os.environ.get("ONENET_API_DOMAIN", "https://iot-api.heclouds.com").rstrip("/")
ONENET_MQTT_HOST = os.environ.get("ONENET_MQTT_HOST", "mqtts.heclouds.com")
ONENET_MQTT_PORT = int(os.environ.get("ONENET_MQTT_PORT", "1883"))

# auth_type: "user" (recommended for 2022-05-01 OpenAPI) or "product" (2018-10-31 legacy)
ONENET_AUTH_TYPE = os.environ.get("ONENET_AUTH_TYPE", "user").strip().lower()
ONENET_USER_ID = os.environ.get("ONENET_USER_ID", "YOUR_USER_ID").strip()
ONENET_ACCESS_KEY = os.environ.get("ONENET_ACCESS_KEY", "YOUR_ACCESS_KEY").strip()
ONENET_PRODUCT_ID = os.environ.get("ONENET_PRODUCT_ID", "YOUR_PRODUCT_ID").strip()
ONENET_DEVICE_NAME = os.environ.get("ONENET_DEVICE_NAME", "arm01").strip()
ONENET_DEVICE_KEY = os.environ.get("ONENET_DEVICE_KEY", "YOUR_DEVICE_KEY").strip()

ONENET_TOKEN_TTL = int(os.environ.get("ONENET_TOKEN_TTL", "3600"))
ONENET_SIGN_METHOD = os.environ.get("ONENET_SIGN_METHOD", "sha1").strip().lower()
ONENET_HTTP_TIMEOUT = float(os.environ.get("ONENET_HTTP_TIMEOUT", "6.0"))

# Mode: "auto" | "mock" | "real"
_raw_mode = os.environ.get("ONENET_MODE", "auto").strip().lower()
if _raw_mode in ("mock", "real"):
    ONENET_MODE = _raw_mode
else:
    auth_ready = (
        _is_configured(ONENET_USER_ID)
        if ONENET_AUTH_TYPE == "user"
        else True
    )
    if (
        _is_configured(ONENET_PRODUCT_ID)
        and _is_configured(ONENET_ACCESS_KEY)
        and auth_ready
    ):
        ONENET_MODE = "real"
    else:
        ONENET_MODE = "mock"

# ======================== J6 机械夹爪参数（2026-12-24 实测） ========================
# 与 firmware/arm-ctrl-5dof/User/gripper_config.h 保持一致，也可在 .env 中直接覆盖。
GRIPPER_MIN_DEG = float(os.environ.get("GRIPPER_MIN_DEG", "-30"))
GRIPPER_MAX_DEG = float(os.environ.get("GRIPPER_MAX_DEG", "4160"))
GRIPPER_OPEN_WIDTH_MM = float(os.environ.get("GRIPPER_OPEN_WIDTH_MM", "122"))
GRIPPER_MM_PER_REV = float(os.environ.get("GRIPPER_MM_PER_REV", "10.46"))
GRIPPER_LENGTH_MM = float(os.environ.get("GRIPPER_LENGTH_MM", "110"))
GRIPPER_DEFAULT_CURRENT_A = float(os.environ.get("GRIPPER_DEFAULT_CURRENT_A", "0.45"))
