"""Team 47 - ESP32 <-> masaüstü iletişim katmanı (HTTP/JSON, API v1).

Gerçek kart:  HttpESP32Link  (Wi-Fi AP "RobotESP32", http://192.168.4.1)
Donanımsız:   SimulatedESP32 (aynı arayüz, örnek sensör verisi üretir)
Kayıt:        TelemetryLogger (her durum okumasını zaman damgasıyla CSV'ye yazar)

Yalnızca Python standart kütüphanesi kullanılır.
"""
from __future__ import annotations

import csv
import json
import math
import os
import random
import threading
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field

DEFAULT_HOST = "192.168.4.1"
DEFAULT_TIMEOUT_S = 1.0
MANUAL_DIRECTIONS = ("w", "a", "s", "d", "x")


class LinkError(Exception):
    """ESP32'ye ulaşılamadı (zaman aşımı, ağ yok, bağlantı reddedildi)."""


class ProtocolError(LinkError):
    """ESP32 yanıt verdi ama yanıt beklenen formatta değil."""


# --------------------------------------------------------------------------- #
# Durum mesajı
# --------------------------------------------------------------------------- #
def _opt_int(data: dict, key: str):
    v = data.get(key)
    if v is None:
        return None
    if isinstance(v, bool) or not isinstance(v, (int, float)) or v < 0:
        raise ProtocolError(f"'{key}' alanı negatif olmayan tam sayı ya da null olmalı: {v!r}")
    return int(v)


def _opt_float(data: dict, key: str):
    v = data.get(key)
    if v is None:
        return None
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ProtocolError(f"'{key}' alanı sayı ya da null olmalı: {v!r}")
    return float(v)


@dataclass
class RobotStatus:
    """GET /api/v1/status yanıtı (doğrulanmış)."""

    received_at: float
    rtt_ms: float
    mode: str
    hardware_ready: bool
    stop_requested: bool
    uptime_ms: int
    left_ticks: int | None
    right_ticks: int | None
    yaw_deg: float | None
    distance_mm: float | None
    servo_angle_deg: float | None
    motor_state: str | None = None
    stop_reason: str | None = None
    last_seq: int | None = None  # önerilen alan: son tamamlanan segment komutu
    drive_dir: str | None = None  # önerilen alan: o an uygulanan WASD yönü (w/a/s/d/x)
    raw: dict = field(default_factory=dict)

    @classmethod
    def from_json(cls, data: dict, received_at: float, rtt_ms: float) -> "RobotStatus":
        if not isinstance(data, dict):
            raise ProtocolError("Durum yanıtı JSON nesnesi değil.")
        for key in ("mode", "hardware_ready", "stop_requested", "uptime_ms"):
            if key not in data:
                raise ProtocolError(f"Durum yanıtında zorunlu alan eksik: '{key}'")
        if not isinstance(data["hardware_ready"], bool) or not isinstance(data["stop_requested"], bool):
            raise ProtocolError("hardware_ready / stop_requested boolean olmalı.")
        uptime = _opt_int(data, "uptime_ms")
        return cls(
            received_at=received_at,
            rtt_ms=rtt_ms,
            mode=str(data["mode"]),
            hardware_ready=data["hardware_ready"],
            stop_requested=data["stop_requested"],
            uptime_ms=uptime if uptime is not None else 0,
            left_ticks=_opt_int(data, "left_ticks"),
            right_ticks=_opt_int(data, "right_ticks"),
            yaw_deg=_opt_float(data, "yaw_deg"),
            distance_mm=_opt_float(data, "distance_mm"),
            servo_angle_deg=_opt_float(data, "servo_angle_deg"),
            motor_state=data.get("motor_state"),
            stop_reason=data.get("stop_reason"),
            last_seq=_opt_int(data, "last_seq"),
            drive_dir=data.get("drive_dir") if data.get("drive_dir") in ("w", "a", "s", "d", "x") else None,
            raw=data,
        )

    def short(self) -> str:
        def f(v, fmt="{}"):
            return "null" if v is None else fmt.format(v)

        return (
            f"ticks L/R={f(self.left_ticks)}/{f(self.right_ticks)} yaw={f(self.yaw_deg, '{:.1f}')}° "
            f"dist={f(self.distance_mm, '{:.0f}')}mm motor={f(self.motor_state)} "
            f"stop={f(self.stop_reason)} rtt={self.rtt_ms:.0f}ms"
        )


# --------------------------------------------------------------------------- #
# Gerçek ESP32 (HTTP)
# --------------------------------------------------------------------------- #
class HttpESP32Link:
    """ESP32 WebServer'ına HTTP ile bağlanır. Her çağrı bloklayıcıdır (UI'da thread içinde kullan)."""

    kind = "ESP32_HTTP"

    def __init__(self, host: str = DEFAULT_HOST, port: int = 80, timeout_s: float = DEFAULT_TIMEOUT_S):
        self.base = f"http://{host}:{port}"
        self.timeout_s = timeout_s
        # Sistem proxy ayarlarını yok say: 192.168.4.1 yerel ağdadır.
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def describe(self) -> str:
        return self.base

    def _request(self, method: str, path: str, body: dict | None = None) -> tuple[int, str, float]:
        data = None
        headers = {"Accept": "application/json"}
        if body is not None:
            data = json.dumps(body).encode("utf-8")
            headers["Content-Type"] = "application/json"
        elif method == "POST":
            data = b""
        req = urllib.request.Request(self.base + path, data=data, method=method, headers=headers)
        t0 = time.perf_counter()
        try:
            with self._opener.open(req, timeout=self.timeout_s) as resp:
                text = resp.read().decode("utf-8", errors="replace")
                code = resp.status
        except urllib.error.HTTPError as exc:  # 4xx/5xx: yanıt geldi, bağlantı var
            text = exc.read().decode("utf-8", errors="replace")
            code = exc.code
        except (urllib.error.URLError, TimeoutError, ConnectionError, OSError) as exc:
            raise LinkError(f"{method} {path}: {exc}") from exc
        return code, text, (time.perf_counter() - t0) * 1000.0

    @staticmethod
    def _parse_json(text: str, what: str) -> dict:
        try:
            return json.loads(text)
        except json.JSONDecodeError as exc:
            raise ProtocolError(f"{what} yanıtı JSON değil: {text[:80]!r}") from exc

    def get_status(self) -> RobotStatus:
        code, text, rtt = self._request("GET", "/api/v1/status")
        if code != 200:
            raise ProtocolError(f"GET /api/v1/status HTTP {code}: {text[:80]}")
        return RobotStatus.from_json(self._parse_json(text, "status"), time.time(), rtt)

    def stop(self) -> dict:
        """POST /api/v1/stop. 200 = motorlar durdu, 503 = komut alındı ama PWM yok."""
        code, text, rtt = self._request("POST", "/api/v1/stop")
        out = self._parse_json(text, "stop") if text.strip().startswith("{") else {"raw": text}
        out["http_status"] = code
        out["rtt_ms"] = round(rtt, 1)
        return out

    def manual_move(self, direction: str, start: bool = False) -> int:
        """Mevcut firmware'in WASD uç noktası: GET /move?dir=w[&start=1].

        Firmware 500 ms içinde yeni komut gelmezse motorları kendisi durdurur
        (ölü adam anahtarı), bu yüzden hareket sürerken ~150 ms'de bir tekrar çağrılmalı.
        Dönüş: HTTP kodu (200 OK, 409 = stop sonrası yeni basış gerekli, 503 = PWM yok).
        """
        if direction not in MANUAL_DIRECTIONS:
            raise ValueError(f"Geçersiz yön: {direction}")
        path = f"/move?dir={direction}" + ("&start=1" if start else "")
        code, _text, _rtt = self._request("GET", path)
        return code

    def move_segment(self, cmd: dict) -> tuple[int, dict]:
        """Önerilen uç nokta: POST /api/v1/move {seq, turn_deg, distance_mm, speed_pwm}.

        Mevcut entegrasyon firmware'inde yok (404); bench firmware 503 döner.
        """
        code, text, _rtt = self._request("POST", "/api/v1/move", cmd)
        try:
            body = json.loads(text) if text else {}
        except json.JSONDecodeError:
            body = {"raw": text}
        return code, body


# --------------------------------------------------------------------------- #
# Donanımsız simülatör (aynı arayüz)
# --------------------------------------------------------------------------- #
class SimulatedESP32:
    """Firmware davranışını taklit eder ve örnek sensör verisi üretir.

    - /move mantığı: 500 ms komut gelmezse durur; /api/v1/stop sonrası start=1 olmadan 409.
    - Encoder: tek kanallı, işaretsiz sayaç (yön bilgisi yok) - gerçek karttaki gibi.
    - yaw_deg / distance_mm / servo_angle_deg: örnek değer (null_sensors=True ise null).
    - Segment API (/api/v1/move) da desteklenir; support_segment_api=False ise 404 döner.
    """

    kind = "SIMULATOR"

    def __init__(self, geometry=None, pose=(1.0, 1.0, 0.0), map_data: dict | None = None,
                 null_sensors: bool = False, support_segment_api: bool = True,
                 speed_mps: float = 0.25, noise: float = 0.02, seed: int | None = 47):
        from odometry import RobotGeometry  # döngüsel import olmasın diye burada

        self.geom = geometry or RobotGeometry()
        self.rng = random.Random(seed)
        self.null_sensors = null_sensors
        self.support_segment_api = support_segment_api
        self.speed = speed_mps
        self.noise = noise
        self.map_data = map_data
        self._lock = threading.Lock()
        self._boot = time.monotonic()
        self._last = self._boot
        self.true_x, self.true_y = pose[0], pose[1]
        self.true_th = math.radians(pose[2])
        self._lt = 0.0
        self._rt = 0.0
        self._wheel = (0, 0)  # +1 ileri, -1 geri, 0 dur
        self.motor_state = "stopped"
        self.stop_reason = "idle"
        self.stop_requested = False
        self.locked = False
        self._last_cmd = self._boot
        self._seg = None  # {"seq", "turn_left", "dist_left"}
        self.last_seq = 0
        # Tekerlek kayması: sol ve sağ teker biraz farklı hızda döner
        self._l_gain = 1.0 + self.rng.uniform(-noise, noise)
        self._r_gain = 1.0 + self.rng.uniform(-noise, noise)

    def describe(self) -> str:
        return "yerleşik simülatör"

    def set_pose(self, x: float, y: float, heading_deg: float):
        with self._lock:
            self.true_x, self.true_y, self.true_th = x, y, math.radians(heading_deg)

    # --- fizik ---------------------------------------------------------------
    def _advance(self):
        now = time.monotonic()
        dt = now - self._last
        self._last = now
        if self._seg is None and self.motor_state == "moving" and now - self._last_cmd >= 0.5:
            self._halt("command_timeout")
            self.locked = True
        if self._seg is not None:
            self._wheel = (-1, 1) if self._seg["turn_left"] > 1e-9 else (1, -1) if self._seg["turn_left"] < -1e-9 else (1, 1)
        if self.motor_state != "moving" or dt <= 0:
            return
        sub = max(1, int(dt / 0.01))
        h = dt / sub
        for _ in range(sub):
            vl = self._wheel[0] * self.speed * self._l_gain
            vr = self._wheel[1] * self.speed * self._r_gain
            dl, dr = vl * h, vr * h
            self._lt += abs(dl) / self.geom.m_per_tick_l
            self._rt += abs(dr) / self.geom.m_per_tick_r
            ds = (dl + dr) / 2.0
            dth = (dr - dl) / self.geom.track_width_m
            self.true_x += ds * math.cos(self.true_th + dth / 2)
            self.true_y += ds * math.sin(self.true_th + dth / 2)
            self.true_th += dth
            if self._seg is not None:
                if abs(self._seg["turn_left"]) > 1e-9:
                    rem = self._seg["turn_left"] - dth
                    if rem * self._seg["turn_left"] <= 0:
                        self._seg["turn_left"] = 0.0
                        self._wheel = (1, 1) if self._seg["dist_left"] > 0 else (0, 0)
                    else:
                        self._seg["turn_left"] = rem
                else:
                    self._seg["dist_left"] -= abs(ds)
                if abs(self._seg["turn_left"]) <= 1e-9 and self._seg["dist_left"] <= 0:
                    self.last_seq = self._seg["seq"]
                    self._seg = None
                    self._halt("segment_done")
                    return

    def _halt(self, reason: str):
        self._wheel = (0, 0)
        self.motor_state = "stopped"
        self.stop_reason = reason

    def _raycast_mm(self) -> float | None:
        """Robotun önündeki ilk duvar/engel mesafesi (VL53L0X ~2 m menzil)."""
        if self.map_data is None:
            return 850.0
        w, hgt = float(self.map_data["width"]), float(self.map_data["height"])
        obstacles = self.map_data.get("obstacles", [])
        c, s = math.cos(self.true_th), math.sin(self.true_th)
        d = 0.0
        while d < 2.0:
            px, py = self.true_x + c * d, self.true_y + s * d
            if not (0 <= px <= w and 0 <= py <= hgt):
                break
            if any(o["x_min"] <= px <= o["x_max"] and o["y_min"] <= py <= o["y_max"] for o in obstacles):
                break
            d += 0.01
        return round(d * 1000.0, 0) if d < 2.0 else None

    # --- HttpESP32Link ile aynı arayüz ---------------------------------------
    def get_status(self) -> RobotStatus:
        with self._lock:
            self._advance()
            yaw = (math.degrees(self.true_th) + self.rng.gauss(0, 0.3) + 180.0) % 360.0 - 180.0
            dist = self._raycast_mm()
            if dist is not None:
                dist = max(30.0, dist + self.rng.gauss(0, 8))
            data = {
                "mode": "simulator",
                "hardware_ready": True,
                "stop_requested": self.stop_requested,
                "uptime_ms": int((time.monotonic() - self._boot) * 1000),
                "left_ticks": int(self._lt),
                "right_ticks": int(self._rt),
                "yaw_deg": None if self.null_sensors else round(yaw, 1),
                "distance_mm": None if self.null_sensors else (None if dist is None else round(dist)),
                "servo_angle_deg": None if self.null_sensors else 90.0,
                "motor_state": self.motor_state,
                "stop_reason": self.stop_reason,
                "last_seq": self.last_seq,
            }
        time.sleep(0.005)
        return RobotStatus.from_json(data, time.time(), 5.0)

    def stop(self) -> dict:
        with self._lock:
            self._advance()
            self._seg = None
            self._halt("api_stop")
            self.stop_requested = True
            self.locked = True
        return {"acknowledged": True, "motor_control_available": True, "http_status": 200, "rtt_ms": 5.0}

    def manual_move(self, direction: str, start: bool = False) -> int:
        if direction not in MANUAL_DIRECTIONS:
            raise ValueError(direction)
        with self._lock:
            self._advance()
            if direction == "x":
                self._seg = None
                self._halt("manual_stop")
                return 200
            if self.locked and not start:
                return 409
            self._seg = None
            self._wheel = {"w": (1, 1), "s": (-1, -1), "a": (-1, 1), "d": (1, -1)}[direction]
            self.motor_state = "moving"
            self.stop_reason = "none"
            self.stop_requested = False
            self.locked = False
            self._last_cmd = time.monotonic()
            return 200

    def move_segment(self, cmd: dict) -> tuple[int, dict]:
        if not self.support_segment_api:
            return 404, {"error": "unknown_endpoint"}
        try:
            seq = int(cmd["seq"])
            turn = math.radians(float(cmd.get("turn_deg", 0.0)))
            dist = float(cmd["distance_mm"]) / 1000.0
        except (KeyError, TypeError, ValueError):
            return 400, {"error": "bad_request"}
        if dist < 0 or dist > 0.20 + 1e-6:
            return 422, {"error": "distance_out_of_range"}
        with self._lock:
            self._advance()
            self._seg = {"seq": seq, "turn_left": turn, "dist_left": dist}
            self.motor_state = "moving"
            self.stop_reason = "none"
            self.stop_requested = False
            self.locked = False
        return 202, {"accepted": True, "seq": seq}


# --------------------------------------------------------------------------- #
# Zaman damgalı telemetri kaydı
# --------------------------------------------------------------------------- #
class TelemetryLogger:
    """Her durum okumasını ve olayı tek bir CSV dosyasına zaman damgasıyla yazar."""

    COLUMNS = [
        "timestamp_iso", "t_rel_s", "source", "event", "rtt_ms",
        "mode", "hardware_ready", "stop_requested", "uptime_ms",
        "left_ticks", "right_ticks", "yaw_deg", "distance_mm", "servo_angle_deg",
        "motor_state", "stop_reason", "last_seq",
        "est_x_m", "est_y_m", "est_heading_deg", "note",
    ]

    def __init__(self, folder: str = "logs", prefix: str = "telemetry"):
        os.makedirs(folder, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.path = os.path.join(folder, f"{prefix}_{stamp}.csv")
        self._t0 = time.time()
        self._lock = threading.Lock()
        self._f = open(self.path, "w", newline="", encoding="utf-8")
        self._w = csv.DictWriter(self._f, fieldnames=self.COLUMNS)
        self._w.writeheader()
        self._f.flush()

    def _row(self, ts: float, source: str, event: str) -> dict:
        lt = time.localtime(ts)
        return {
            "timestamp_iso": time.strftime("%Y-%m-%dT%H:%M:%S", lt) + f".{int((ts % 1) * 1000):03d}",
            "t_rel_s": f"{ts - self._t0:.3f}",
            "source": source,
            "event": event,
        }

    def status(self, st: RobotStatus, source: str, pose=None, event: str = "status", note: str = ""):
        row = self._row(st.received_at, source, event)
        for k in ("mode", "hardware_ready", "stop_requested", "uptime_ms", "left_ticks", "right_ticks",
                  "yaw_deg", "distance_mm", "servo_angle_deg", "motor_state", "stop_reason", "last_seq"):
            v = getattr(st, k)
            row[k] = "null" if v is None else v
        row["rtt_ms"] = f"{st.rtt_ms:.1f}"
        if pose is not None:
            row["est_x_m"], row["est_y_m"], row["est_heading_deg"] = (f"{pose[0]:.3f}", f"{pose[1]:.3f}", f"{pose[2]:.1f}")
        row["note"] = note
        self._write(row)

    def event(self, source: str, event: str, note: str = "", pose=None):
        row = self._row(time.time(), source, event)
        row["note"] = note
        if pose is not None:
            row["est_x_m"], row["est_y_m"], row["est_heading_deg"] = (f"{pose[0]:.3f}", f"{pose[1]:.3f}", f"{pose[2]:.1f}")
        self._write(row)

    def _write(self, row: dict):
        with self._lock:
            if self._f.closed:
                return
            self._w.writerow(row)
            self._f.flush()

    def close(self):
        with self._lock:
            self._f.close()
