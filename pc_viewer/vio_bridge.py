"""PC bridge: phone VIO pose (TCP 8767 via adb forward) -> browser (SSE) + 3D page.

Run:  python vio_bridge.py      then open http://localhost:8794/
"""
import json
import os
import socket
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ADB = os.environ.get("ADB", r"C:\Users\a3162\AppData\Local\Temp\claude\c--Users-a3162-Desktop----"
                            r"\27548596-eef5-4a58-bd39-e92ba44d822c\scratchpad\android\platform-tools\adb.exe")
PKG = "com.indoordrone.vio"
HTTP_PORT = 8794

lock = threading.Lock()
ring = deque(maxlen=3000)          # (seq, row)
seq = [0]
state = {"connected": False, "err": "", "lines": 0}
phone = {"sock": None}


latest_jpg = {"B": None, "F": None}
jpg_seq = {"B": 0, "F": 0}
jpg_cv = threading.Condition()


def frame_reader():
    while True:
        try:
            adb("forward", "tcp:8768", "tcp:8768")
            s = socket.create_connection(("127.0.0.1", 8768), timeout=5)
            s.settimeout(10)
            f = s.makefile("rb")
            while True:
                hdr = f.read(5)
                if len(hdr) < 5:
                    raise ConnectionError("frames closed")
                kind, n = chr(hdr[0]), int.from_bytes(hdr[1:5], "big")
                data = f.read(n)
                if len(data) < n:
                    raise ConnectionError("short frame")
                with jpg_cv:
                    latest_jpg[kind] = data
                    jpg_seq[kind] += 1
                    jpg_cv.notify_all()
        except Exception:  # noqa: BLE001
            time.sleep(2)


def adb(*a):
    return subprocess.run([ADB, *a], capture_output=True, text=True, timeout=20)


def reader():
    while True:
        try:
            adb("forward", "tcp:8767", "tcp:8767")
            if not adb("shell", "pidof", PKG).stdout.strip():
                adb("shell", "am", "start", "-n", f"{PKG}/.MainActivity")
                time.sleep(2)
            s = socket.create_connection(("127.0.0.1", 8767), timeout=5)
            s.settimeout(5)
            phone["sock"] = s
            state.update(connected=True, err="")
            buf = b""
            while True:
                chunk = s.recv(65536)
                if not chunk:
                    raise ConnectionError("stream closed")
                buf += chunk
                *lines, buf = buf.split(b"\n")
                with lock:
                    for ln in lines:
                        txt = ln.decode("ascii", "ignore")
                        if txt.startswith("IMU;"):
                            try:
                                state["imu"] = [float(v) for v in txt[4:].split(",")]
                            except ValueError:
                                pass
                            continue
                        if txt.startswith("MAP;"):
                            tags = []
                            for item in txt[4:].split(";"):
                                f = item.split(",")
                                if len(f) == 8:
                                    tags.append({"id": int(f[0]), "c": [float(v) for v in f[1:4]], "q": [float(v) for v in f[4:8]]})
                            state["map"] = tags
                            continue
                        p = txt.split(",")
                        if len(p) < 10:
                            continue
                        seq[0] += 1
                        ring.append((seq[0], {"ts": int(p[0]), "st": p[1], "p": [float(v) for v in p[2:5]],
                                              "q": [float(v) for v in p[5:9]], "yaw": float(p[9]),
                                              "src": p[10] if len(p) > 10 else "VIO_LOCAL",
                                              "tags": int(p[11]) if len(p) > 11 else 0,
                                              "rep": float(p[12]) if len(p) > 12 else 0.0,
                                              "rec": p[13] == "1" if len(p) > 13 else False,
                                              "v": [float(v) for v in p[14:17]] if len(p) > 16 else [0, 0, 0],
                                              "fv": [float(v) for v in p[17:20]] if len(p) > 19 else [0, 0, 0],
                                              "ff": int(p[20]) if len(p) > 20 else 0,
                                              "sc": float(p[21]) if len(p) > 21 else 0.0,
                                              "err": float(p[22]) if len(p) > 26 else -1.0,
                                              "rmse": float(p[23]) if len(p) > 26 else -1.0,
                                              "emax": float(p[24]) if len(p) > 26 else -1.0,
                                              "dist": float(p[25]) if len(p) > 26 else 0.0,
                                              "flags": p[26] if len(p) > 26 else "VFA",
                                              "ffps": float(p[27]) if len(p) > 31 else 0.0,
                                              "afps": float(p[28]) if len(p) > 31 else 0.0,
                                              "gate": p[29] if len(p) > 31 else "",
                                              "smode": p[30] if len(p) > 31 else "",
                                              "fstat": p[31] if len(p) > 31 else ""}))
                        state["lines"] += 1
        except Exception as e:  # noqa: BLE001
            state.update(connected=False, err=str(e))
            time.sleep(2)


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path.startswith("/cmd"):
            from urllib.parse import parse_qs, urlparse
            q = parse_qs(urlparse(self.path).query)
            c, v = q.get("c", [""])[0], q.get("v", [""])[0]
            ok = False
            if c.isalnum() and (v == "" or v.isalnum()) and phone["sock"] is not None:
                try:
                    phone["sock"].sendall(f"CMD {c} {v}\n".encode())
                    ok = True
                except OSError:
                    ok = False
            body = b"ok" if ok else b"fail"
            self.send_response(200 if ok else 503)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path.startswith("/stream"):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            with lock:
                mine = seq[0]
            try:
                while True:
                    with lock:
                        rows = [r for sq, r in ring if sq > mine]
                        mine = seq[0]
                    self.wfile.write(b"data: " + json.dumps({"rows": rows, "st": state}).encode() + b"\n\n")
                    self.wfile.flush()
                    time.sleep(1 / 30)
            except Exception:  # noqa: BLE001
                return
        if self.path.startswith("/back.mjpg") or self.path.startswith("/front.mjpg"):
            kind = "B" if self.path.startswith("/back") else "F"
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            last = -1
            try:
                while True:
                    with jpg_cv:
                        jpg_cv.wait_for(lambda: jpg_seq[kind] != last, timeout=2)
                        data, last = latest_jpg[kind], jpg_seq[kind]
                    if data is None:
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(data)).encode() + b"\r\n\r\n" + data + b"\r\n")
                    self.wfile.flush()
            except Exception:  # noqa: BLE001
                return
        js = self.path.startswith("/three.min.js")
        body = open(os.path.join(HERE, "three.min.js" if js else "vio.html"), "rb").read()
        self.send_response(200)
        self.send_header("Content-Type", "application/javascript" if js else "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


if __name__ == "__main__":
    threading.Thread(target=reader, daemon=True).start()
    threading.Thread(target=frame_reader, daemon=True).start()
    print(f"open http://localhost:{HTTP_PORT}/", flush=True)
    ThreadingHTTPServer(("127.0.0.1", HTTP_PORT), H).serve_forever()
