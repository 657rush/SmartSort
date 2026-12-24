#!/usr/bin/env python3
"""Edge MQTT bridge connecting STM32F405 (or Mock) to China Mobile OneNET.

Subscribes:
  $sys/{pid}/{device_name}/thing/property/set
Publishes:
  $sys/{pid}/{device_name}/thing/property/set_reply
  $sys/{pid}/{device_name}/thing/property/post

Usage:
  # Local simulation (no hardware needed):
  python edge_onenet_bridge.py --mock

  # Real STM32 USART1 on Orange Pi:
  python edge_onenet_bridge.py --serial /dev/ttyUSB0 --baud 115200
"""
import argparse
import glob
import json
import os
import re
import sys
import threading
import time
from typing import Any, Dict

import paho.mqtt.client as mqtt

import config
from onenet_client import HOME_POSE, REST_POSE, generate_token


class ArmExecutor:
    """Executes ASCII commands on either a simulated arm or STM32 USART1."""

    def __init__(self, use_mock: bool, serial_port: str = "", baud: int = 115200) -> None:
        self.use_mock = use_mock
        self.serial_port = serial_port
        self.baud = baud
        self._lock = threading.Lock()
        self._serial_mod = None
        self._ser = None
        self.state: Dict[str, Any] = {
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
            "last_reply": "edge bridge started",
        }
        if not use_mock:
            import serial  # pyserial required only in real serial mode

            self._serial_mod = serial
            try:
                self._open_serial()
            except Exception as exc:
                print(f"[SER] warn: initial open failed ({exc}), will retry on command", flush=True)

    def _close_serial(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _resolve_serial_port(self) -> str:
        if self.serial_port and os.path.exists(self.serial_port):
            return self.serial_port
        candidates = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
        if candidates:
            return candidates[0]
        return self.serial_port

    def _open_serial(self) -> None:
        self._close_serial()
        port = self._resolve_serial_port()
        self._ser = self._serial_mod.Serial(port, baudrate=self.baud, timeout=2.0)
        time.sleep(0.15)
        print(f"[SER] opened {port} @ {self.baud}", flush=True)

    def close(self) -> None:
        with self._lock:
            self._close_serial()

    def execute_cmd(self, cmd: str) -> str:
        cmd = cmd.strip()
        if not cmd:
            return "err empty command"
        with self._lock:
            self.state["arm_cmd"] = cmd
            if self.use_mock:
                reply = self._mock_exec(cmd)
            else:
                reply = self._serial_exec(cmd)
            self.state["last_reply"] = reply[:128]
            return reply

    def _serial_exec(self, cmd: str) -> str:
        assert self._serial_mod is not None
        lines = []
        non_debug = []
        ok_or_err = []
        reply = ""
        for attempt in range(2):
            try:
                if (
                    self._ser is None
                    or not getattr(self._ser, "is_open", False)
                    or not getattr(self._ser, "port", "")
                    or not os.path.exists(self._ser.port)
                ):
                    self._open_serial()
                self._ser.reset_input_buffer()
                self._ser.write((cmd + "\r\n").encode("ascii", errors="ignore"))
                self._ser.flush()
                deadline = time.time() + 4.0
                lines = []
                non_debug = []
                while time.time() < deadline:
                    raw = self._ser.readline()
                    if not raw:
                        if non_debug:
                            break
                        continue
                    line = raw.decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    lines.append(line)
                    if line.startswith("["):
                        continue
                    non_debug.append(line)
                    lower = line.lower()
                    if lower.startswith("ok") or lower.startswith("err"):
                        break
                ok_or_err = [ln for ln in non_debug if ln.lower().startswith(("ok", "err"))]
                if ok_or_err:
                    reply = ok_or_err[-1]
                elif non_debug:
                    reply = non_debug[-1]
                elif lines:
                    reply = lines[-1]
                else:
                    reply = "timeout (no reply)"
                break
            except Exception as exc:
                print(f"[SER] port error ({exc}), reopening...", flush=True)
                self._close_serial()
                if attempt == 0:
                    time.sleep(0.3)
                    continue
                return f"err serial disconnected: {exc}"
        print(f"[SER] {cmd} -> {reply[:128]} (lines={len(lines)})", flush=True)
        if not ok_or_err and lines:
            print(f"[SER-RAW] {lines}", flush=True)

        upper = cmd.upper()
        lower_reply = reply.lower()
        if upper == "!START" and "ok" in lower_reply:
            self.state["arm_enable"] = True
            self.state["fsm_state"] = "ENABLED"
        elif upper == "!STOP":
            self.state["arm_enable"] = False
            self.state["fsm_state"] = "EMERGENCY_STOP"
        elif upper == "#STATUS":
            m_online = re.search(r"online\s*=\s*([0-9,]+)", reply, re.IGNORECASE)
            if m_online:
                self.state["nodes_online"] = m_online.group(1).strip(",")
            elif "online" in lower_reply:
                ids = re.findall(r"(?:M|motor\s*)?([1-6])\s*[:=]\s*(?:1|ok|on|online)", reply, re.IGNORECASE)
                if ids:
                    self.state["nodes_online"] = ",".join(dict.fromkeys(ids))
        elif upper.startswith("#GETJPOS") and lower_reply.startswith("ok"):
            floats = re.findall(r"-?\d+(?:\.\d+)?", reply)
            if upper.startswith("#GETJPOS_LIVE") and len(floats) >= 7:
                vals = floats[1:7]
            elif len(floats) >= 6:
                vals = floats[-6:]
            else:
                vals = []
            if len(vals) == 6:
                for i, v in enumerate(vals, start=1):
                    self.state[f"j{i}"] = round(float(v), 2)
        return reply

    def _mock_exec(self, cmd: str) -> str:
        upper = cmd.upper()
        if upper == "!START":
            self.state["arm_enable"] = True
            self.state["fsm_state"] = "ENABLED"
            return "ok !START (mock)"
        if upper == "!STOP":
            self.state["arm_enable"] = False
            self.state["fsm_state"] = "EMERGENCY_STOP"
            return "ok !STOP (mock)"
        if upper == "!HOME":
            self.state.update(HOME_POSE)
            self.state["fsm_state"] = "HOME"
            return "ok !HOME (mock)"
        if upper == "!RESET":
            self.state.update(REST_POSE)
            self.state["fsm_state"] = "REST"
            return "ok !RESET (mock)"
        if upper == "#STATUS":
            self.state["nodes_online"] = "1,2,3,4,5,6"
            return "ok online=1,2,3,4,5,6 (mock)"
        g_min = float(os.environ.get("GRIPPER_MIN_DEG", "-30"))
        g_max = float(os.environ.get("GRIPPER_MAX_DEG", "4160"))
        g_cur = float(os.environ.get("GRIPPER_DEFAULT_CURRENT_A", "0.45"))
        if upper == "#GRIP_CFG":
            return f"ok GRIP_CFG ZERO=CLOSED(0deg) MAX_OPEN={g_max:.1f} (mock)"
        if upper.startswith("#GRIP"):
            if not self.state["arm_enable"]:
                return "err disabled (!START first)"
            parts = upper.split()
            deg = float(parts[1]) if len(parts) >= 2 else 0.0
            cur = float(parts[2]) if len(parts) >= 3 else g_cur
            deg = round(max(0.0, min(g_max, deg)), 1)
            self.state["j6"] = deg
            return f"ok GRIP_OK deg={deg:.1f} cur={cur:.2f}A (mock)"
        if upper.startswith("#RELEASE"):
            if not self.state["arm_enable"]:
                return "err disabled (!START first)"
            parts = upper.split()
            deg = float(parts[1]) if len(parts) >= 2 else g_max
            deg = round(max(0.0, min(g_max, deg)), 1)
            self.state["j6"] = deg
            return f"ok RELEASE deg={deg:.1f} (mock)"
        m = re.match(r"^#SET_ANGLE\s+([1-6])\s+(-?\d+(?:\.\d+)?)$", upper)
        if m:
            node = int(m.group(1))
            lo, hi = (g_min, g_max) if node == 6 else (-180.0, 180.0)
            angle = round(max(lo, min(hi, float(m.group(2)))), 1)
            if not self.state["arm_enable"]:
                return "err disabled (!START first)"
            self.state[f"j{node}"] = angle
            self.state["fsm_state"] = "RUNNING"
            return f"ok #SET_ANGLE {node} {angle:.1f} (mock)"
        return f"ok echo {cmd}"

    def build_post_params(self) -> Dict[str, Any]:
        with self._lock:
            return {k: {"value": v} for k, v in self.state.items()}


def main() -> None:
    parser = argparse.ArgumentParser(description="SmartSort OneNET MQTT Edge Bridge")
    parser.add_argument("--mock", action="store_true", help="Simulate STM32 responses without serial port")
    parser.add_argument("--serial", default="/dev/ttyUSB0", help="Serial port connected to STM32 USART1")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baudrate")
    parser.add_argument("--interval", type=float, default=10.0, help="Property report interval (seconds)")
    args = parser.parse_args()

    pid = config.ONENET_PRODUCT_ID
    dev = config.ONENET_DEVICE_NAME
    key = config.ONENET_DEVICE_KEY
    if not pid or pid.startswith("YOUR_") or not key or key.startswith("YOUR_"):
        print("ERROR: Please set ONENET_PRODUCT_ID, ONENET_DEVICE_NAME, ONENET_DEVICE_KEY in .env", file=sys.stderr)
        sys.exit(1)

    res = f"products/{pid}/devices/{dev}"
    token_ttl = 365 * 86400

    topic_set = f"$sys/{pid}/{dev}/thing/property/set"
    topic_set_reply = f"$sys/{pid}/{dev}/thing/property/set_reply"
    topic_post = f"$sys/{pid}/{dev}/thing/property/post"

    executor = ArmExecutor(use_mock=args.mock, serial_port=args.serial, baud=args.baud)

    if hasattr(mqtt, "CallbackAPIVersion"):
        client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION1,
            client_id=dev,
            protocol=mqtt.MQTTv311,
        )
    else:
        client = mqtt.Client(client_id=dev, protocol=mqtt.MQTTv311)

    conn_state = {"connected": False}

    def refresh_mqtt_auth() -> None:
        password = generate_token(
            res=res,
            access_key=key,
            version="2018-10-31",
            expiration=token_ttl,
            method=config.ONENET_SIGN_METHOD,
        )
        client.username_pw_set(username=pid, password=password)

    refresh_mqtt_auth()

    def publish_properties(reason: str = "periodic") -> None:
        payload = {
            "id": str(int(time.time() * 1000)),
            "version": "1.0",
            "params": executor.build_post_params(),
        }
        client.publish(topic_post, json.dumps(payload, ensure_ascii=False), qos=0)
        print(f"[POST] ({reason}) published properties to {topic_post}", flush=True)

    def on_connect(cli, userdata, flags, rc):
        print(f"[MQTT] connected rc={rc} broker={config.ONENET_MQTT_HOST}:{config.ONENET_MQTT_PORT}", flush=True)
        if rc == 0:
            conn_state["connected"] = True
            cli.subscribe(topic_set, qos=1)
            print(f"[MQTT] subscribed {topic_set}", flush=True)
            publish_properties("online")
        else:
            conn_state["connected"] = False
            print(f"[MQTT] auth/connect rejected rc={rc}, refreshing token...", flush=True)
            refresh_mqtt_auth()

    def on_disconnect(cli, userdata, rc):
        conn_state["connected"] = False
        print(f"[MQTT] disconnected rc={rc}, refreshing token...", flush=True)
        refresh_mqtt_auth()

    def on_message(cli, userdata, msg):
        raw = msg.payload.decode("utf-8", errors="replace")
        print(f"[SET] {msg.topic}: {raw}", flush=True)
        try:
            data = json.loads(raw)
        except json.JSONDecodeError:
            return
        msg_id = str(data.get("id", "0"))
        params = data.get("params") or {}

        code, reply_msg = 200, "success"
        try:
            if "arm_enable" in params:
                executor.state["arm_enable"] = bool(params["arm_enable"])
            if "work_mode" in params:
                executor.state["work_mode"] = str(params["work_mode"])
            if "joint_target" in params:
                executor.state["joint_target"] = str(params["joint_target"])
            if "arm_cmd" in params:
                reply_msg = executor.execute_cmd(str(params["arm_cmd"]))
        except Exception as exc:
            code, reply_msg = 500, str(exc)

        reply_payload = {"id": msg_id, "code": code, "msg": reply_msg[:128]}
        cli.publish(topic_set_reply, json.dumps(reply_payload, ensure_ascii=False), qos=0)
        publish_properties("cmd_ack")

    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message
    try:
        client.connect(config.ONENET_MQTT_HOST, config.ONENET_MQTT_PORT, keepalive=60)
    except Exception as exc:
        print(f"[MQTT] initial connect failed ({exc}), will retry in loop", flush=True)
    client.loop_start()

    try:
        while True:
            time.sleep(max(2.0, args.interval))
            if conn_state["connected"]:
                publish_properties("periodic")
            else:
                refresh_mqtt_auth()
                try:
                    client.reconnect()
                except Exception as exc:
                    print(f"[MQTT] reconnect failed ({exc}), retrying...", flush=True)
    except KeyboardInterrupt:
        print("\n[EXIT] stopping bridge...", flush=True)
    finally:
        client.loop_stop()
        client.disconnect()
        executor.close()


if __name__ == "__main__":
    main()
