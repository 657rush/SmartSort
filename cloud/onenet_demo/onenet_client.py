"""China Mobile OneNET OpenAPI client + Mock client for SmartSort Web Demo.

Uses only Python stdlib (urllib, hmac, hashlib, base64) so no extra `requests`
dependency is required.
"""
import base64
import hashlib
import hmac
import json
import re
import threading
import time
from typing import Any, Dict, Optional
from urllib.error import HTTPError, URLError
from urllib.parse import quote, urlencode
from urllib.request import Request, urlopen

import config

# Safe poses matching SmartSort firmware (REST_POSE / L_HOME)
HOME_POSE = {"j1": 0.0, "j2": 0.0, "j3": 90.0, "j4": 0.0, "j5": 0.0, "j6": 0.0}
REST_POSE = {"j1": 0.0, "j2": -73.0, "j3": 180.0, "j4": 0.0, "j5": 0.0, "j6": 0.0}


def generate_token(
    res: str,
    access_key: str,
    version: str = "2022-05-01",
    expiration: int = 3600,
    method: str = "sha1",
) -> str:
    """Generate China Mobile OneNET Authorization token.

    For OpenAPI (user-level):
        version="2022-05-01", res=f"userid/{user_id}"
    For MQTT device login:
        version="2018-10-31", res=f"products/{product_id}/devices/{device_name}"
    """
    method = method.lower()
    if method not in ("sha1", "sha256", "md5"):
        raise ValueError(f"Unsupported sign method: {method}")

    et = str(int(time.time()) + int(expiration))
    string_for_signature = f"{et}\n{method}\n{res}\n{version}"

    try:
        key_bytes = base64.b64decode(access_key)
    except Exception:
        key_bytes = access_key.encode("utf-8")

    digest_map = {
        "sha1": hashlib.sha1,
        "sha256": hashlib.sha256,
        "md5": hashlib.md5,
    }
    sign_digest = hmac.new(
        key_bytes,
        string_for_signature.encode("utf-8"),
        digest_map[method],
    ).digest()
    sign_b64 = base64.b64encode(sign_digest).decode("utf-8")

    return (
        f"version={version}"
        f"&res={quote(res, safe='')}"
        f"&et={et}"
        f"&method={method}"
        f"&sign={quote(sign_b64, safe='')}"
    )


class RealOneNetClient:
    """HTTP OpenAPI client for China Mobile OneNET (iot-api.heclouds.com)."""

    mode = "real"

    def __init__(
        self,
        api_domain: str,
        product_id: str,
        device_name: str,
        access_key: str,
        user_id: str = "",
        auth_type: str = "user",
        token_ttl: int = 3600,
        sign_method: str = "sha1",
        timeout: float = 6.0,
    ) -> None:
        self.api_domain = api_domain.rstrip("/")
        self.product_id = product_id
        self.device_name = device_name
        self.access_key = access_key
        self.user_id = user_id
        self.auth_type = auth_type.lower()
        self.token_ttl = token_ttl
        self.sign_method = sign_method
        self.timeout = timeout

    def _build_auth(self) -> str:
        if self.auth_type == "product":
            res = f"products/{self.product_id}"
            version = "2018-10-31"
        else:
            res = f"userid/{self.user_id}"
            version = "2022-05-01"
        return generate_token(
            res=res,
            access_key=self.access_key,
            version=version,
            expiration=self.token_ttl,
            method=self.sign_method,
        )

    def _request(
        self,
        method: str,
        path: str,
        query: Optional[Dict[str, str]] = None,
        body: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        url = f"{self.api_domain}{path}"
        if query:
            url = f"{url}?{urlencode(query)}"

        headers = {
            "authorization": self._build_auth(),
            "Accept": "application/json",
        }
        data_bytes = None
        if body is not None:
            data_bytes = json.dumps(body, ensure_ascii=False).encode("utf-8")
            headers["Content-Type"] = "application/json"

        req = Request(url, data=data_bytes, headers=headers, method=method.upper())
        try:
            with urlopen(req, timeout=self.timeout) as resp:
                raw = resp.read().decode("utf-8", errors="replace")
                parsed = json.loads(raw) if raw else {}
                ok = parsed.get("code") == 0
                return {
                    "ok": ok,
                    "http_status": resp.status,
                    "response": parsed,
                    "error": "" if ok else f"OneNET code={parsed.get('code')} msg={parsed.get('msg')}",
                }
        except HTTPError as exc:
            err_body = exc.read().decode("utf-8", errors="replace")
            return {
                "ok": False,
                "http_status": exc.code,
                "error": f"HTTP {exc.code}: {err_body[:240]}",
            }
        except (URLError, TimeoutError, OSError, json.JSONDecodeError) as exc:
            return {
                "ok": False,
                "http_status": 0,
                "error": f"{type(exc).__name__}: {exc}",
            }

    def get_device_detail(self) -> Dict[str, Any]:
        return self._request(
            "GET",
            "/device/detail",
            query={"product_id": self.product_id, "device_name": self.device_name},
        )

    def query_properties(self) -> Dict[str, Any]:
        res = self._request(
            "GET",
            "/thingmodel/query-device-property",
            query={"product_id": self.product_id, "device_name": self.device_name},
        )
        props: Dict[str, Any] = {}
        if res.get("ok"):
            items = res.get("response", {}).get("data") or []
            if isinstance(items, list):
                for item in items:
                    ident = item.get("identifier")
                    if ident:
                        props[ident] = item.get("value")
        # Also query device online status (best effort)
        detail = self.get_device_detail()
        online = False
        if detail.get("ok"):
            data = detail.get("response", {}).get("data") or {}
            online = data.get("status") == 1
        return {
            "ok": res.get("ok", False),
            "mode": self.mode,
            "online": online,
            "properties": props,
            "error": res.get("error", ""),
            "detail_error": "" if detail.get("ok") else detail.get("error", ""),
        }

    def set_properties(self, params: Dict[str, Any]) -> Dict[str, Any]:
        payload = {
            "product_id": self.product_id,
            "device_name": self.device_name,
            "params": params,
        }
        res = self._request("POST", "/thingmodel/set-device-property", body=payload)
        res["payload"] = payload
        res["mode"] = self.mode
        return res


class MockOneNetClient:
    """In-memory simulated OneNET Thing Model client for immediate UI testing."""

    mode = "mock"

    def __init__(self, product_id: str = "MOCK_PRODUCT", device_name: str = "arm01") -> None:
        self.product_id = product_id
        self.device_name = device_name
        self._lock = threading.Lock()
        self._state: Dict[str, Any] = {
            "arm_enable": False,
            "arm_cmd": "",
            "work_mode": "idle",
            "joint_target": "",
            "fsm_state": "IDLE",
            "j1": 0.0,
            "j2": -73.0,
            "j3": 180.0,
            "j4": 0.0,
            "j5": 0.0,
            "j6": 0.0,
            "nodes_online": "1,2,3,4,5,6",
            "last_reply": "MOCK ready (waiting for command)",
        }

    def query_properties(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "ok": True,
                "mode": self.mode,
                "online": True,
                "properties": dict(self._state),
                "error": "",
            }

    def set_properties(self, params: Dict[str, Any]) -> Dict[str, Any]:
        payload = {
            "product_id": self.product_id,
            "device_name": self.device_name,
            "params": params,
        }
        with self._lock:
            if "arm_enable" in params:
                self._state["arm_enable"] = bool(params["arm_enable"])

            if "work_mode" in params:
                self._state["work_mode"] = str(params["work_mode"])
                self._state["last_reply"] = f"ok work_mode={self._state['work_mode']}"

            if "joint_target" in params:
                self._state["joint_target"] = str(params["joint_target"])

            if "arm_cmd" in params:
                cmd = str(params["arm_cmd"]).strip()
                self._state["arm_cmd"] = cmd
                self._apply_mock_cmd(cmd)

            snapshot = dict(self._state)

        return {
            "ok": True,
            "mode": self.mode,
            "http_status": 200,
            "payload": payload,
            "response": {"code": 0, "msg": "succ (mock)", "data": None},
            "properties": snapshot,
            "error": "",
        }

    def _apply_mock_cmd(self, cmd: str) -> None:
        upper = cmd.upper()
        if upper == "!START":
            self._state["arm_enable"] = True
            self._state["fsm_state"] = "ENABLED"
            self._state["last_reply"] = "ok !START (enabled, 6/6 online)"
        elif upper == "!STOP":
            self._state["arm_enable"] = False
            self._state["fsm_state"] = "EMERGENCY_STOP"
            self._state["last_reply"] = "ok !STOP (emergency brake active)"
        elif upper == "!HOME":
            self._state.update(HOME_POSE)
            self._state["fsm_state"] = "HOME"
            self._state["last_reply"] = "ok !HOME -> (0, 0, 90, 0, 0, 0)"
        elif upper == "!RESET":
            self._state.update(REST_POSE)
            self._state["fsm_state"] = "REST"
            self._state["last_reply"] = "ok !RESET -> (0, -73, 180, 0, 0, 0)"
        elif upper == "#STATUS":
            self._state["nodes_online"] = "1,2,3,4,5,6"
            self._state["last_reply"] = "ok online=1,2,3,4,5,6 (6/6 ONLINE)"
        elif upper == "#APPLY_HOME 0":
            self._state["last_reply"] = "ok APPLY_HOME ALL (6/6 online) saved (mock)"
        elif upper == "#REBOOT":
            self._state["fsm_state"] = "IDLE"
            self._state["arm_enable"] = False
            self._state["last_reply"] = "ok REBOOTING motors + controller... (mock)"
        elif upper == "#GETLPOS":
            self._state["last_reply"] = "ok 222.00 0.00 307.00 0.00 0.00 0.00"
        elif upper == "#GRIP_CFG":
            w = config.GRIPPER_OPEN_WIDTH_MM
            m = config.GRIPPER_MAX_DEG
            l = config.GRIPPER_LENGTH_MM
            self._state["last_reply"] = f"ok GRIP_CFG ZERO=CLOSED(0deg) W_MAX={w:.1f}mm MAX_OPEN={m:.1f} L_GRIP={l:.1f}mm TOTAL_WRIST={72.0 + l:.1f}mm"
        elif upper.startswith("#GRIP"):
            if not self._state["arm_enable"]:
                self._state["last_reply"] = "err arm disabled (send !START first)"
            else:
                parts = upper.split()
                deg = float(parts[1]) if len(parts) >= 2 else 0.0
                cur = float(parts[2]) if len(parts) >= 3 else config.GRIPPER_DEFAULT_CURRENT_A
                deg = round(max(0.0, min(config.GRIPPER_MAX_DEG, deg)), 1)
                self._state["j6"] = deg
                self._state["last_reply"] = f"ok GRIP_OK deg={deg:.1f} cur={cur:.2f}A (mock)"
        elif upper.startswith("#RELEASE"):
            if not self._state["arm_enable"]:
                self._state["last_reply"] = "err arm disabled (send !START first)"
            else:
                parts = upper.split()
                deg = float(parts[1]) if len(parts) >= 2 else config.GRIPPER_MAX_DEG
                deg = round(max(0.0, min(config.GRIPPER_MAX_DEG, deg)), 1)
                self._state["j6"] = deg
                self._state["last_reply"] = f"ok RELEASE deg={deg:.1f} (mock)"
        elif upper.startswith("@"):
            if not self._state["arm_enable"]:
                self._state["last_reply"] = "err arm disabled (send !START first)"
            else:
                self._state["fsm_state"] = "RUNNING"
                self._state["last_reply"] = f"ok {cmd} (mock)"
        else:
            m = re.match(r"^#SET_ANGLE\s+([1-6])\s+(-?\d+(?:\.\d+)?)$", upper)
            if m:
                node = int(m.group(1))
                lo, hi = (config.GRIPPER_MIN_DEG, config.GRIPPER_MAX_DEG) if node == 6 else (-180.0, 180.0)
                angle = round(max(lo, min(hi, float(m.group(2)))), 1)
                if not self._state["arm_enable"]:
                    self._state["last_reply"] = "err arm disabled (send !START first)"
                else:
                    self._state[f"j{node}"] = angle
                    self._state["fsm_state"] = "RUNNING"
                    self._state["last_reply"] = f"ok #SET_ANGLE {node} {angle:.1f}"
            else:
                self._state["last_reply"] = f"ok (mock echo) {cmd}"
