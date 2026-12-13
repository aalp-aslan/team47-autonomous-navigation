"""Team 47 - Arif'in rota çıktısını robot hareket komutlarına çevirme ve yürütme.

Rota (NavigationEngine.plan_route -> "segments") her biri <= 0.20 m olan parçalardır:
    {"step_id", "from": (x, y), "to": (x, y), "length": m, "heading_deg": derece}

Her parça iki atomik komuta dönüşür (gerekmiyorsa dönüş atlanır):
    TURN : yerinde dön   {"seq", "action": "turn",  "turn_deg": +sol/-sağ, "distance_mm": 0}
    DRIVE: düz ilerle    {"seq", "action": "drive", "turn_deg": 0, "distance_mm": <=200}

segments_to_commands() rotanın nominal komut listesini verir (rapor/log ve protokol için).
RouteExecutor ise yürütürken Dur-Ölç-Güncelle uygular: her parçadan sonra robot durur, durum
okunur, konum tahmini güncellenir ve bir sonraki parçanın dönüş açısı/mesafesi PLANLANAN değil
ÖLÇÜLEN konumdan yeniden hesaplanır. Böylece hata birikmez; mesafe yine <= 0.20 m (R5).
"""
from __future__ import annotations

import math
import queue
import threading
import time

from esp32_link import LinkError
from odometry import PoseEstimator, RobotGeometry, progress_since, wrap_deg

TURN_DEADBAND_DEG = 2.0


def segments_to_commands(segments: list[dict], start_heading_deg: float,
                         turn_deadband_deg: float = TURN_DEADBAND_DEG) -> list[dict]:
    cmds: list[dict] = []
    heading = start_heading_deg
    for seg in segments:
        turn = wrap_deg(seg["heading_deg"] - heading)
        if abs(turn) >= turn_deadband_deg:
            cmds.append({
                "seq": len(cmds) + 1, "step_id": seg["step_id"], "action": "turn",
                "turn_deg": round(turn, 1), "distance_mm": 0,
                "target_heading_deg": seg["heading_deg"],
            })
            heading = seg["heading_deg"]
        cmds.append({
            "seq": len(cmds) + 1, "step_id": seg["step_id"], "action": "drive",
            "turn_deg": 0.0, "distance_mm": int(round(seg["length"] * 1000)),
            "target_heading_deg": seg["heading_deg"], "to": seg["to"],
        })
    return cmds


class ObstacleStop(Exception):
    pass


class MotionTimeout(Exception):
    pass


class Cancelled(Exception):
    pass


class RouteExecutor(threading.Thread):
    """Komut listesini ESP32 (veya simülatör) üzerinde arka planda yürütür.

    strategy:
      "manual_bridge" : mevcut firmware. /move?dir=..&start=1 ile başlatır, ~100 ms'de bir
                        tekrar gönderir, encoder hedefe ulaşınca dir=x ile durdurur.
      "segment_api"   : önerilen firmware uç noktası POST /api/v1/move. Kapalı döngü ESP32'de.
    UI'ya olaylar `events` kuyruğundan (tür, veri) olarak gelir.
    """

    HEARTBEAT_S = 0.10      # firmware zaman aşımı 500 ms
    SETTLE_S = 0.25         # dur-ölç: durduktan sonra tekerlerin oturması için bekleme
    ACTION_TIMEOUT_S = 8.0
    MAX_LINK_RETRIES = 3
    TURN_DEADBAND_DEG = 3.0

    def __init__(self, link, commands: list[dict], estimator: PoseEstimator, events: queue.Queue,
                 logger=None, strategy: str = "manual_bridge", obstacle_mm: float = 150.0,
                 use_imu: bool = True):
        super().__init__(daemon=True)
        self.link = link
        self.commands = commands
        self.est = estimator
        self.geom: RobotGeometry = estimator.geom
        self.events = events
        self.logger = logger
        self.strategy = strategy
        self.obstacle_mm = obstacle_mm
        self.use_imu = use_imu
        self._cancel = threading.Event()
        self.source = getattr(link, "kind", "?")
        self._last_dir = "x"  # durduktan sonraki kaymayı son hareket yönüyle say
        self._lead = {"turn": 0.0, "drive": 0.0}  # öğrenilen fren payı (motor durduktan sonraki kayma)

    # --- yardımcılar ----------------------------------------------------------
    def cancel(self):
        self._cancel.set()

    def _emit(self, kind: str, payload=None):
        self.events.put((kind, payload))

    def _log(self, msg: str):
        self._emit("log", msg)
        if self.logger:
            self.logger.event(self.source, "executor", msg, self.est.pose)

    def _call(self, fn, *args):
        last = None
        for _ in range(self.MAX_LINK_RETRIES):
            try:
                return fn(*args)
            except LinkError as exc:
                last = exc
                time.sleep(0.05)
        raise LinkError(f"{self.MAX_LINK_RETRIES} deneme başarısız: {last}")

    def _status(self, direction: str | None, event: str = "status"):
        st = self._call(self.link.get_status)
        self.est.update(st, direction or self._last_dir)
        if self.logger:
            self.logger.status(st, self.source, self.est.pose, event=event)
        self._emit("telemetry", (st, self.est.pose))
        return st

    def _check_obstacle(self, st):
        if st.distance_mm is None:
            return
        servo = st.servo_angle_deg
        if servo is not None and abs(servo - 90.0) > 15.0:
            return  # sensör ileriye bakmıyor
        if st.distance_mm < self.obstacle_mm:
            raise ObstacleStop(f"Önde engel: {st.distance_mm:.0f} mm < {self.obstacle_mm:.0f} mm")

    # --- ana döngü -----------------------------------------------------------
    def run(self):
        try:
            st = self._status("x", "run_start")
            if st.left_ticks is None or st.right_ticks is None:
                raise MotionTimeout("Encoder verisi null - kapalı döngü sürüş yapılamaz.")
            drives = [c for c in self.commands if c["action"] == "drive"]
            n = len(drives)
            seq = st.last_seq or 0  # ESP32'nin bildiği son seq'ten devam et (tekrar başlatmalarda çakışmasın)
            for i, plan in enumerate(drives, 1):
                if self._cancel.is_set():
                    raise Cancelled()
                # Dur-Ölç-Güncelle: bir sonraki hedefe, PLANLANAN değil ÖLÇÜLEN konumdan nişan al.
                x, y, h = self.est.pose
                tx, ty = plan["to"]
                desired = math.degrees(math.atan2(ty - y, tx - x))
                dist = math.hypot(tx - x, ty - y)
                turn = wrap_deg(desired - h)
                if dist < 0.01:
                    self._log(f"Adım {i}/{n}: hedefe zaten {dist * 1000:.0f} mm yakın, atlandı")
                    continue
                if abs(turn) >= self.TURN_DEADBAND_DEG:
                    seq += 1
                    self._execute({"seq": seq, "action": "turn", "turn_deg": round(turn, 1), "distance_mm": 0})
                    time.sleep(self.SETTLE_S)
                    self._status(None, "measure")
                    x, y, h = self.est.pose
                    dist = math.hypot(tx - x, ty - y)
                seq += 1
                d_mm = int(round(min(dist, 0.20) * 1000))  # R5: hiçbir hareket 0.20 m'yi geçmez
                self._execute({"seq": seq, "action": "drive", "turn_deg": 0.0, "distance_mm": d_mm})
                time.sleep(self.SETTLE_S)
                self._status(None, "measure")
                x, y, h = self.est.pose
                err = math.hypot(tx - x, ty - y)
                self._log(f"Adım {i}/{n}: dön {turn:+.1f}°, sür {d_mm} mm -> plan ({tx:.3f},{ty:.3f}) "
                          f"tahmin ({x:.3f},{y:.3f}) hata {err * 1000:.0f} mm, yön {h:.1f}° "
                          f"[{self.est.heading_source}] [Dur-Ölç-Güncelle]")
                self._emit("pose", self.est.pose)
            self._emit("done", "goal")
        except Cancelled:
            self._safe_stop("x")
            self._emit("done", "cancelled")
        except ObstacleStop as exc:
            self._safe_stop("api")
            self._log(f"R6: {exc}")
            self._emit("done", "obstacle")
        except MotionTimeout as exc:
            self._safe_stop("api")
            self._log(f"Hareket hatası: {exc}")
            self._emit("done", "fault")
        except LinkError as exc:
            self._log(f"R7: Bağlantı kesildi ({exc}). Firmware 500 ms içinde motorları kendisi durdurur.")
            self._safe_stop("api")
            self._emit("done", "link_loss")
        except Exception as exc:  # beklenmeyen: önce dur
            self._safe_stop("api")
            self._log(f"Beklenmeyen hata: {exc!r}")
            self._emit("done", "fault")

    def _safe_stop(self, how: str):
        try:
            if how == "x" and self.strategy == "manual_bridge":
                self.link.manual_move("x")
            else:
                self.link.stop()
        except Exception:
            pass

    def _execute(self, cmd: dict):
        if self.strategy == "segment_api":
            self._run_segment_api(cmd)
        else:
            self._run_manual(cmd)

    # --- mevcut firmware: WASD köprüsü ---------------------------------------
    def _run_manual(self, cmd: dict):
        if cmd["action"] == "turn":
            direction = "a" if cmd["turn_deg"] > 0 else "d"
            kind, target = "turn", abs(cmd["turn_deg"])
        else:
            direction, kind, target = "w", "drive", cmd["distance_mm"] / 1000.0
        if target <= 0:
            return
        st0 = self._status(None, "action_start")
        code = self._call(self.link.manual_move, direction, True)
        if code != 200:
            raise MotionTimeout(f"/move?dir={direction}&start=1 HTTP {code}")
        self._last_dir = direction
        t_start = time.monotonic()
        try:
            while True:
                if self._cancel.is_set():
                    raise Cancelled()
                st = self._status(direction)
                if kind == "drive":
                    self._check_obstacle(st)
                done = progress_since(st0, st, self.geom, kind, self.use_imu)
                lead_used = min(self._lead[kind], 0.5 * target)
                if done >= target - lead_used:
                    break
                if st.motor_state == "stopped" and st.stop_reason not in (None, "none"):
                    raise MotionTimeout(f"Robot kendi durdu (stop_reason={st.stop_reason})")
                if time.monotonic() - t_start > self.ACTION_TIMEOUT_S:
                    raise MotionTimeout(f"{kind} {target} hedefine {self.ACTION_TIMEOUT_S} sn'de ulaşılamadı "
                                        f"(encoder sayıyor mu?)")
                code = self._call(self.link.manual_move, direction, False)
                if code == 409:
                    raise MotionTimeout("Robot başka bir kaynaktan durduruldu (409)")
                time.sleep(self.HEARTBEAT_S / 2)
        finally:
            try:
                self.link.manual_move("x")
            except LinkError:
                pass
        # Durduktan sonraki kayma (overshoot) da aynı yönde sayılır
        time.sleep(0.05)
        st_end = self._status(direction, "action_end")
        actual = progress_since(st0, st_end, self.geom, kind, self.use_imu)
        # Eşiği ne kadar geçtik (örnekleme gecikmesi + fren kayması) -> bir sonraki hareket o kadar erken dursun
        past = max(0.0, actual - (target - lead_used))
        limit = 30.0 if kind == "turn" else 0.05
        self._lead[kind] = min(0.6 * self._lead[kind] + 0.4 * past, limit)
        unit = "°" if kind == "turn" else " m"
        self._emit("log", f"   {kind}: hedef {target:.3f}{unit}, ölçülen {actual:.3f}{unit} "
                          f"({time.monotonic() - t_start:.2f} s)")

    # --- önerilen firmware: POST /api/v1/move -------------------------------
    def _run_segment_api(self, cmd: dict):
        direction = "w" if cmd["action"] == "drive" else ("a" if cmd["turn_deg"] > 0 else "d")
        body = {"seq": cmd["seq"], "turn_deg": cmd["turn_deg"], "distance_mm": cmd["distance_mm"]}
        code, resp = self._call(self.link.move_segment, body)
        self._last_dir = direction
        if code in (404, 501, 503):
            raise MotionTimeout(f"Firmware /api/v1/move desteklemiyor (HTTP {code}). "
                                f"'ESP32 - WASD köprüsü' modunu kullanın.")
        if code not in (200, 202):
            raise MotionTimeout(f"/api/v1/move reddedildi HTTP {code}: {resp}")
        t_start = time.monotonic()
        while True:
            if self._cancel.is_set():
                raise Cancelled()
            st = self._status(direction)
            if cmd["action"] == "drive":
                self._check_obstacle(st)
            if st.last_seq is not None and st.last_seq >= cmd["seq"] and st.motor_state == "stopped":
                return
            if st.motor_state == "stopped" and st.stop_reason not in ("none", "segment_done", None):
                raise MotionTimeout(f"Robot kendi durdu (stop_reason={st.stop_reason})")
            if time.monotonic() - t_start > self.ACTION_TIMEOUT_S:
                raise MotionTimeout(f"seq {cmd['seq']} {self.ACTION_TIMEOUT_S} sn'de tamamlanmadı")
            time.sleep(0.05)
