"""Read-only watcher for a Bambu Lab P1S on the local network.

Writes status.json, events.log and snapshot.jpg beside this file. The only message it
ever sends the printer is "send me your full status". It never controls anything.

  pip install paho-mqtt
  python p1s_watch.py          first run creates config.json; fill it in, run again
"""
import json, os, socket, ssl, struct, sys, threading, time
from datetime import datetime
from pathlib import Path
import paho.mqtt.client as mqtt

HERE = Path(__file__).resolve().parent
CFG = HERE / "config.json"
FIELDS = ("gcode_state", "mc_percent", "mc_remaining_time", "layer_num", "total_layer_num",
          "subtask_name", "nozzle_temper", "nozzle_target_temper", "bed_temper",
          "bed_target_temper", "print_error", "hms", "wifi_signal")


def now(): return datetime.now().astimezone().isoformat(timespec="seconds")


def save(name, data):
    tmp = HERE / (name + ".tmp"); tmp.write_bytes(data)
    for _ in range(5):                       # Windows refuses while another program is reading it
        try: os.replace(tmp, HERE / name); return
        except PermissionError: time.sleep(.2)


def tls():
    c = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    c.check_hostname = False; c.verify_mode = ssl.CERT_NONE   # the printer signs its own certificate
    return c


class Watch:
    def __init__(self, cfg):
        self.cfg, self.state, self.lock = cfg, {}, threading.Lock()
        self.connected, self.last = False, None

    def log(self, text):
        line = f"{now()}  {text}"; print(line, flush=True)
        with open(HERE / "events.log", "a", encoding="utf-8") as f: f.write(line + "\n")

    def write(self):
        with self.lock:
            out = {"written": now(), "connected": self.connected, "last_message": self.last,
                   **{k: self.state.get(k) for k in FIELDS}}
        save("status.json", json.dumps(out, indent=1).encode())

    def on_connect(self, c, u, flags, rc, props=None):
        if rc.is_failure: self.log(f"printer refused the connection: {rc}"); return
        self.connected = True; self.log("connected")
        c.subscribe(f"device/{self.cfg['serial']}/report"); self.ask(c)

    def ask(self, c):
        c.publish(f"device/{self.cfg['serial']}/request",
                  json.dumps({"pushing": {"sequence_id": "0", "command": "pushall"}}))

    def on_disconnect(self, c, u, flags, rc, props=None):
        if self.connected: self.log(f"disconnected: {rc}")
        self.connected = False

    def on_message(self, c, u, msg):
        try: p = json.loads(msg.payload).get("print")
        except (ValueError, AttributeError): return
        if not isinstance(p, dict): return
        with self.lock:                      # the P1S sends only what changed, so merge
            old = dict(self.state); self.state.update({k: p[k] for k in FIELDS if k in p})
            new, self.last = dict(self.state), now()
        for k, label in (("gcode_state", "state"), ("print_error", "print error"), ("hms", "health messages")):
            if new.get(k) != old.get(k) and (k in old or new.get(k)):
                self.log(f"{label}: {old.get(k)} -> {new.get(k)}  ({new.get('subtask_name')}, {new.get('mc_percent')}%)")

    def camera(self):
        """P1/A1 chamber camera: JPEG frames on TLS port 6000."""
        def read(s, n):
            b = b""
            while len(b) < n:
                d = s.recv(n - len(b))
                if not d: raise ConnectionError("camera closed the connection")
                b += d
            return b
        auth = struct.pack("<IIII", 0x40, 0x3000, 0, 0) + b"bblp".ljust(32, b"\0") + self.cfg["access_code"].encode().ljust(32, b"\0")
        bad = False
        while True:
            try:
                with socket.create_connection((self.cfg["ip"], self.cfg.get("camera_port", 6000)), 10) as raw, tls().wrap_socket(raw) as s:
                    s.settimeout(20); s.sendall(auth)
                    img, end = None, time.monotonic() + 6      # the first frame can be an old one: keep the newest
                    while time.monotonic() < end:
                        try: size = struct.unpack("<I", read(s, 16)[:4])[0]
                        except TimeoutError:
                            if img: break
                            raise
                        if not 0 < size < 5_000_000: raise ValueError("unexpected camera data")
                        img = read(s, size)
                        if img[:2] != b"\xff\xd8": raise ValueError("camera frame is not a JPEG")
                    save("snapshot.jpg", img)
                if bad: self.log("camera working again")
                bad = False
            except (OSError, ValueError) as e:
                if not bad: self.log(f"camera problem: {e}")
                bad = True
            time.sleep(self.cfg.get("snapshot_seconds", 60))

    def run(self):
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        c.username_pw_set("bblp", self.cfg["access_code"]); c.tls_set_context(tls())
        c.on_connect, c.on_disconnect, c.on_message = self.on_connect, self.on_disconnect, self.on_message
        c.reconnect_delay_set(5, 120); c.connect_async(self.cfg["ip"], self.cfg.get("mqtt_port", 8883), 60)
        c.loop_start(); threading.Thread(target=self.camera, daemon=True).start()
        t = time.monotonic()
        while True:
            time.sleep(self.cfg.get("status_seconds", 10)); self.write()
            if self.connected and time.monotonic() - t > 600: self.ask(c); t = time.monotonic()


if __name__ == "__main__":
    if not CFG.exists():
        CFG.write_text(json.dumps({"ip": "", "serial": "", "access_code": ""}, indent=1))
        sys.exit(f"Fill in {CFG} and run this again.")
    cfg = json.loads(CFG.read_text(encoding="utf-8-sig"))
    if not all(cfg.get(k) for k in ("ip", "serial", "access_code")): sys.exit(f"Fill in ip, serial and access_code in {CFG}")
    try: Watch(cfg).run()
    except KeyboardInterrupt: pass
