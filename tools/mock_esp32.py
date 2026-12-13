"""Sahte ESP32 HTTP sunucusu - kart yokken masaüstü kodunu gerçek HTTP üzerinden test etmek için.

Team47_Firmware_Integration.ino'daki uç noktaları taklit eder:
  GET  /api/v1/status   GET /move?dir=w[&start=1]   POST /api/v1/stop
  POST /api/v1/move     (yalnızca --segment-api verilirse; yoksa 404, mevcut firmware gibi)

Kullanım:  python tools/mock_esp32.py --port 8080 [--segment-api] [--null-sensors]
Masaüstünde IP olarak 127.0.0.1:8080 yerine HttpESP32Link("127.0.0.1", 8080) kullanılır.
"""
import argparse
import json
import os
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "desktop"))
from esp32_link import SimulatedESP32  # noqa: E402


def make_handler(sim: SimulatedESP32):
    class Handler(BaseHTTPRequestHandler):
        def _send(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else (json.dumps(body) if ctype == "application/json" else body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *args):
            pass

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/api/v1/status":
                self._send(200, sim.get_status().raw)
            elif u.path == "/move":
                q = parse_qs(u.query)
                d = q.get("dir", [""])[0].lower()
                if d not in ("w", "a", "s", "d", "x"):
                    self._send(400, "Invalid direction", "text/plain")
                    return
                code = sim.manual_move(d, start=q.get("start", [""])[0] == "1")
                self._send(code, {200: "OK", 409: "A new manual press is required"}.get(code, "ERR"), "text/plain")
            else:
                self._send(404, "Not found", "text/plain")

        def do_POST(self):
            u = urlparse(self.path)
            n = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(n) if n else b""
            if u.path == "/api/v1/stop":
                r = sim.stop()
                self._send(200, {"acknowledged": r["acknowledged"], "motor_control_available": r["motor_control_available"]})
            elif u.path == "/api/v1/move":
                try:
                    cmd = json.loads(raw or b"{}")
                except json.JSONDecodeError:
                    self._send(400, {"error": "bad_json"})
                    return
                code, body = sim.move_segment(cmd)
                self._send(code, body)
            else:
                self._send(404, "Not found", "text/plain")

    return Handler


def serve(port=8080, segment_api=False, null_sensors=False):
    sim = SimulatedESP32(null_sensors=null_sensors, support_segment_api=segment_api)
    httpd = ThreadingHTTPServer(("127.0.0.1", port), make_handler(sim))
    return httpd, sim


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--segment-api", action="store_true")
    ap.add_argument("--null-sensors", action="store_true")
    a = ap.parse_args()
    httpd, _ = serve(a.port, a.segment_api, a.null_sensors)
    print(f"Sahte ESP32: http://127.0.0.1:{a.port}  (Ctrl+C ile çık)")
    httpd.serve_forever()
