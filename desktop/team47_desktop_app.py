"""Team 47 - Otonom Mobil Robot Navigasyon Masaüstü Uygulaması (v3.1, birleşik sürüm)

Arif'in v3.0 uygulaması (harita, köşe korumalı A*, R1/R2 testleri, arayüz) ile
ESP32 entegrasyon katmanının (esp32_link / odometry / route_commands) birleşimi.

  - ESP32 HTTP API: GET /api/v1/status, POST /api/v1/stop, GET /move (WASD köprüsü),
    POST /api/v1/move (önerilen segment uç noktası)
  - Rota -> dön/sür komutları -> robotta Dur-Ölç-Güncelle ile yürütme (R5)
  - Encoder (+ MPU6050 yaw) ile konum tahmini, haritada tahmini iz
  - Zaman damgalı telemetri CSV kaydı (logs/), engel (R6), bağlantı kaybı (R7), durum (R8/R9)

Çalıştırma:  python team47_desktop_app.py      (aynı klasörde esp32_link.py, odometry.py, route_commands.py)
"""
from __future__ import annotations

import copy
import heapq
import json
import math
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from esp32_link import DEFAULT_HOST, HttpESP32Link, LinkError, SimulatedESP32, TelemetryLogger
from odometry import PoseEstimator, RobotGeometry
from route_commands import RouteExecutor, segments_to_commands

# Kalibrasyon sabitleri (Deniz/Sude gerçek ölçümleri verdiğinde buradan güncellenebilir)
WHEEL_RADIUS_M = 0.0325     # m (A0015 2WD standart tekerlek yarıçapı ~3.25 cm)
WHEELBASE_M = 0.135         # m (iki tekerlek arası mesafe)
TICKS_PER_REV_L = 20.0      # sol tekerlek 1 tam tur darbe sayısı
TICKS_PER_REV_R = 20.0      # sağ tekerlek 1 tam tur darbe sayısı
ROBOT_GEOMETRY = RobotGeometry(WHEEL_RADIUS_M, WHEELBASE_M, TICKS_PER_REV_L, TICKS_PER_REV_R)

OBSTACLE_STOP_MM = 150.0    # R6: düz giderken önde bu mesafeden yakın engel varsa dur
POLL_PERIOD_S = 0.5         # boştayken durum okuma aralığı
LINK_LOSS_AFTER = 3         # art arda bu kadar başarısız okuma -> LINK LOSS (R7)
LOG_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs"))

STRATEGIES = {
    "WASD köprüsü (mevcut firmware, /move)": "manual_bridge",
    "Segment API (/api/v1/move - firmware'e eklenince)": "segment_api",
}

# Doküman Bölüm 6'daki 3m x 3m temel harita ve R2 kapalı rota test senaryoları
PRESET_MAPS = {
    "1. Standart 3x3m Harita (R1 & R2 Açık Rotalar)": {
        "name": "Atlas_Indoor_3x3_Nominal",
        "width": 3.0,
        "height": 3.0,
        "resolution": 0.05,
        "robot_radius": 0.10,
        "safety_clearance": 0.20,
        "max_segment_length": 0.20,
        "obstacles": [
            {"id": "OBS_1", "x_min": 1.40, "y_min": 1.40, "x_max": 1.80, "y_max": 1.80}
        ],
        "landmarks": {
            "A": {"x": 1.00, "y": 1.00, "heading_deg": 0.0},
            "B": {"x": 2.20, "y": 1.00, "heading_deg": 90.0},
            "C": {"x": 2.20, "y": 2.20, "heading_deg": 90.0},
        },
    },
    "2. Kapalı Rota Senaryosu 1 (Tam Yatay Bariyer - R2)": {
        "name": "Atlas_Indoor_3x3_Blocked_Wall",
        "width": 3.0,
        "height": 3.0,
        "resolution": 0.05,
        "robot_radius": 0.10,
        "safety_clearance": 0.20,
        "max_segment_length": 0.20,
        "obstacles": [
            {"id": "BARRIER_WALL", "x_min": 0.00, "y_min": 1.50, "x_max": 3.00, "y_max": 1.70}
        ],
        "landmarks": {
            "A": {"x": 1.00, "y": 0.80, "heading_deg": 90.0},
            "B": {"x": 2.20, "y": 0.80, "heading_deg": 90.0},
            "C": {"x": 2.20, "y": 2.40, "heading_deg": 90.0},
        },
    },
    "3. Kapalı Rota Senaryosu 2 (Çevrili Hedef C - R2)": {
        "name": "Atlas_Indoor_3x3_Enclosed_Goal",
        "width": 3.0,
        "height": 3.0,
        "resolution": 0.05,
        "robot_radius": 0.10,
        "safety_clearance": 0.20,
        "max_segment_length": 0.20,
        "obstacles": [
            {"id": "OBS_CENTER", "x_min": 1.40, "y_min": 1.40, "x_max": 1.80, "y_max": 1.80},
            {"id": "CAGE_LEFT", "x_min": 1.75, "y_min": 1.80, "x_max": 1.90, "y_max": 3.00},
            {"id": "CAGE_BOTTOM", "x_min": 1.75, "y_min": 1.75, "x_max": 3.00, "y_max": 1.90},
        ],
        "landmarks": {
            "A": {"x": 1.00, "y": 1.00, "heading_deg": 0.0},
            "B": {"x": 2.20, "y": 1.00, "heading_deg": 90.0},
            "C": {"x": 2.35, "y": 2.35, "heading_deg": 90.0},
        },
    },
}


class NavigationEngine:
    """Harita doğrulama (R1), köşe kesmesiz A* rota planlama (R2) ve <=0.20m segmentleme (R5) motoru."""

    def __init__(self, map_data: dict):
        self.load_map(map_data)

    def load_map(self, map_data: dict):
        self.map_data = copy.deepcopy(map_data)
        self.width = float(map_data["width"])
        self.height = float(map_data["height"])
        self.res = float(map_data.get("resolution", 0.05))
        self.robot_radius = float(map_data.get("robot_radius", 0.10))
        self.clearance = float(map_data.get("safety_clearance", 0.20))
        self.inflation = round(self.robot_radius + self.clearance, 4)
        self.max_seg = float(map_data.get("max_segment_length", 0.20))
        self.obstacles = map_data.get("obstacles", [])
        self.landmarks = map_data.get("landmarks", {})
        self.cols = int(round(self.width / self.res))
        self.rows = int(round(self.height / self.res))
        self._build_occupancy_grid()

    def _build_occupancy_grid(self):
        self.grid = [[False for _ in range(self.cols)] for _ in range(self.rows)]
        for r in range(self.rows):
            cy = (r + 0.5) * self.res
            for c in range(self.cols):
                cx = (c + 0.5) * self.res
                if self.is_point_occupied(cx, cy, use_inflation=True):
                    self.grid[r][c] = True

    def is_in_bounds(self, x: float, y: float) -> bool:
        return 0.0 <= x <= self.width and 0.0 <= y <= self.height

    def is_point_occupied(self, x: float, y: float, use_inflation: bool = True) -> bool:
        margin = self.inflation if use_inflation else 0.0
        if use_inflation:
            if x < margin or x > (self.width - margin) or y < margin or y > (self.height - margin):
                return True
        for obs in self.obstacles:
            if (
                (obs["x_min"] - margin) <= x <= (obs["x_max"] + margin)
                and (obs["y_min"] - margin) <= y <= (obs["y_max"] + margin)
            ):
                return True
        return False

    def validate_point(self, x: float, y: float, label: str = "Nokta") -> tuple[bool, str]:
        """R1: Harita dışı ve engel/güvenlik payı içi koordinatları reddeder."""
        if not self.is_in_bounds(x, y):
            return False, f"R1 RED [{label}]: ({x:.2f}, {y:.2f}) harita dışı (0.00-{self.width:.2f} m)."
        if self.is_point_occupied(x, y, use_inflation=False):
            return False, f"R1 RED [{label}]: ({x:.2f}, {y:.2f}) engel içinde (occupied)."
        if self.is_point_occupied(x, y, use_inflation=True):
            return (
                False,
                f"R1 RED [{label}]: ({x:.2f}, {y:.2f}) güvenlik payı ({self.inflation:.2f} m) içinde.",
            )
        return True, f"R1 KABUL [{label}]: ({x:.2f}, {y:.2f}) geçerli."

    def _to_grid(self, x: float, y: float) -> tuple[int, int]:
        c = min(max(int(x / self.res), 0), self.cols - 1)
        r = min(max(int(y / self.res), 0), self.rows - 1)
        return (r, c)

    def _to_world(self, r: int, c: int) -> tuple[float, float]:
        return (round((c + 0.5) * self.res, 3), round((r + 0.5) * self.res, 3))

    def plan_route(self, start: tuple[float, float], goal: tuple[float, float]) -> dict:
        """R2 & R5: Güvenlik bölgesi köşelerini kesmeden <= 5 sn içinde A* rota üretir."""
        t0 = time.perf_counter()

        for pt, name in [(start, "Başlangıç"), (goal, "Hedef")]:
            ok, msg = self.validate_point(pt[0], pt[1], name)
            if not ok:
                return {
                    "success": False,
                    "error_type": "INVALID_POINT",
                    "reason": msg,
                    "elapsed_ms": round((time.perf_counter() - t0) * 1000.0, 2),
                }

        start_rc = self._to_grid(*start)
        goal_rc = self._to_grid(*goal)

        open_heap = [(0.0, start_rc)]
        came_from = {}
        g_score = {start_rc: 0.0}

        neighbors = [
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
            (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2)),
        ]

        found = False
        while open_heap:
            _, current = heapq.heappop(open_heap)
            if current == goal_rc:
                found = True
                break
            for dr, dc, step_cost in neighbors:
                nr, nc = current[0] + dr, current[1] + dc
                if not (0 <= nr < self.rows and 0 <= nc < self.cols):
                    continue
                if self.grid[nr][nc]:
                    continue

                # Güvenlik bölgesi köşesine teması önleyen corner-cutting kontrolü
                if dr != 0 and dc != 0:
                    if self.grid[current[0] + dr][current[1]] or self.grid[current[0]][current[1] + dc]:
                        continue

                tentative_g = g_score[current] + step_cost
                if tentative_g < g_score.get((nr, nc), float("inf")):
                    came_from[(nr, nc)] = current
                    g_score[(nr, nc)] = tentative_g
                    h = math.hypot(goal_rc[0] - nr, goal_rc[1] - nc)
                    heapq.heappush(open_heap, (tentative_g + h, (nr, nc)))

        elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        if not found:
            return {
                "success": False,
                "error_type": "NO_ROUTE",
                "reason": "R2 NO-ROUTE: Başlangıç ve hedef arasında engelsiz yol bulunamadı.",
                "elapsed_ms": elapsed_ms,
            }

        cell_path = []
        curr = goal_rc
        while curr in came_from:
            cell_path.append(curr)
            curr = came_from[curr]
        cell_path.append(start_rc)
        cell_path.reverse()

        raw_points = [start] + [self._to_world(r, c) for r, c in cell_path[1:-1]] + [goal]
        simplified = self._simplify_path(raw_points)
        segments = self._segment_path(simplified)
        total_dist = round(sum(s["length"] for s in segments), 3)

        return {
            "success": True,
            "waypoints": simplified,
            "segments": segments,
            "total_distance": total_dist,
            "elapsed_ms": elapsed_ms,
        }

    def _simplify_path(self, pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
        if len(pts) <= 2:
            return pts
        result = [pts[0]]
        for i in range(1, len(pts) - 1):
            ang1 = math.atan2(pts[i][1] - result[-1][1], pts[i][0] - result[-1][0])
            ang2 = math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0])
            if abs(ang1 - ang2) > 1e-3:
                result.append(pts[i])
        result.append(pts[-1])
        return result

    def _segment_path(self, waypoints: list[tuple[float, float]]) -> list[dict]:
        """R5: Her hareket segmenti <= 0.20 m sınırında bölünür."""
        segments = []
        for i in range(len(waypoints) - 1):
            x1, y1 = waypoints[i]
            x2, y2 = waypoints[i + 1]
            dist = math.hypot(x2 - x1, y2 - y1)
            heading_deg = round(math.degrees(math.atan2(y2 - y1, x2 - x1)), 1)
            steps = max(1, math.ceil(dist / self.max_seg))
            for s in range(steps):
                t0, t1 = s / steps, (s + 1) / steps
                sx, sy = x1 + (x2 - x1) * t0, y1 + (y2 - y1) * t0
                ex, ey = x1 + (x2 - x1) * t1, y1 + (y2 - y1) * t1
                segments.append({
                    "step_id": len(segments) + 1,
                    "from": (round(sx, 3), round(sy, 3)),
                    "to": (round(ex, 3), round(ey, 3)),
                    "length": round(math.hypot(ex - sx, ey - sy), 3),
                    "heading_deg": heading_deg,
                })
        return segments



class Team47DesktopApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Team 47 - Autonomous Mobile Robot Navigation Desktop App (v3.1)")
        self.engine = NavigationEngine(PRESET_MAPS["1. Standart 3x3m Harita (R1 & R2 Açık Rotalar)"])

        self.current_route = None
        self.robot_pose = [1.00, 1.00, 0.0]
        self.fault_active = False
        self.robot_state = "STOPPED (IDLE)"

        # ESP32 bağlantısı ve yürütme
        self.geometry = ROBOT_GEOMETRY
        self.estimator = PoseEstimator(self.geometry)
        self.telemetry = TelemetryLogger(LOG_DIR)
        self.events: queue.Queue = queue.Queue()
        self.link = None                    # SimulatedESP32 veya HttpESP32Link
        self.executor: RouteExecutor | None = None
        self.trail: list[tuple[float, float]] = []
        self._poll_enabled = False          # yalnızca Wi-Fi modunda arka planda okunur
        self._poll_fail = 0
        self._prev_ticks = None
        self._idle_track = False            # boşta WASD ile sürülürken haritada izle (drive_dir gerekir)
        self._closing = False

        self._build_ui()
        self._refresh_landmarks()
        self._use_simulator(log=False)
        self.draw_map()
        threading.Thread(target=self._poll_worker, daemon=True).start()
        self.root.after(50, self._pump_events)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.log(f"Telemetri CSV: {self.telemetry.path}")

    # ================================================================== UI ==
    def _build_ui(self):
        main = ttk.Frame(self.root, padding=10)
        main.pack(fill=tk.BOTH, expand=True)

        # SOL PANEL: 3m x 3m Metrik Harita Kanvası
        left = ttk.Frame(main)
        left.pack(side=tk.LEFT, padx=(0, 12))

        self.canvas_size = 540
        self.canvas = tk.Canvas(
            left, width=self.canvas_size, height=self.canvas_size, bg="#F8FAFC", highlightthickness=1
        )
        self.canvas.pack()

        legend = (
            "Gösterge:  ■ Gri: Fiziksel Engel   ■ Pembe: Robot + 0.20m Güvenlik Payı   "
            "● Yeşil: Etiketli Nokta & Yön   ━ Mavi: Planlı Rota   ▲ Turuncu: Robot   ┅ Turuncu: Tahmini İz"
        )
        ttk.Label(left, text=legend, font=("Segoe UI", 8), wraplength=self.canvas_size).pack(anchor=tk.W, pady=(4, 0))

        # SAĞ PANEL
        right = ttk.Frame(main, width=430)
        right.pack(side=tk.RIGHT, fill=tk.Y)

        # 0. ESP32 Wi-Fi HTTP Bağlantı Paneli
        conn_box = ttk.LabelFrame(right, text="0. ESP32 Wi-Fi Bağlantısı (RobotESP32 / HTTP API)", padding=6)
        conn_box.pack(fill=tk.X, pady=(0, 5))

        url_row = ttk.Frame(conn_box)
        url_row.pack(fill=tk.X)
        ttk.Label(url_row, text="ESP32 IP:").pack(side=tk.LEFT)
        self.ip_entry = ttk.Entry(url_row, width=20)
        self.ip_entry.insert(0, f"http://{DEFAULT_HOST}")
        self.ip_entry.pack(side=tk.LEFT, padx=4)
        ttk.Button(url_row, text="Wi-Fi Bağlan", command=self.on_connect_wifi).pack(side=tk.LEFT, padx=2)
        ttk.Button(url_row, text="Simülatör Modu", command=self.on_switch_simulator).pack(side=tk.RIGHT)

        strat_row = ttk.Frame(conn_box)
        strat_row.pack(fill=tk.X, pady=(4, 0))
        ttk.Label(strat_row, text="Sürüş yöntemi:").pack(side=tk.LEFT)
        self.strategy_var = tk.StringVar(value=list(STRATEGIES)[0])
        ttk.Combobox(strat_row, textvariable=self.strategy_var, values=list(STRATEGIES),
                     state="readonly", width=40).pack(side=tk.LEFT, padx=4, fill=tk.X, expand=True)

        self.telemetry_lbl = tk.Label(
            conn_box, text="Mod: SİMÜLATÖR | left_ticks: - | right_ticks: - | motor: -",
            bg="#F1F5F9", fg="#334155", font=("Consolas", 8), anchor=tk.W, justify=tk.LEFT, padx=4, pady=3,
        )
        self.telemetry_lbl.pack(fill=tk.X, pady=(4, 0))

        # 1. Harita Seçimi
        map_box = ttk.LabelFrame(right, text="1. Harita Yükleme ve Senaryo Seçimi", padding=6)
        map_box.pack(fill=tk.X, pady=4)

        self.preset_var = tk.StringVar(value="1. Standart 3x3m Harita (R1 & R2 Açık Rotalar)")
        preset_cb = ttk.Combobox(
            map_box, textvariable=self.preset_var, values=list(PRESET_MAPS.keys()), state="readonly"
        )
        preset_cb.pack(fill=tk.X, pady=(0, 4))
        preset_cb.bind("<<ComboboxSelected>>", self.on_preset_selected)
        ttk.Button(map_box, text="Harici Harita Dosyası Aç (.json)", command=self.load_map_file).pack(fill=tk.X)

        # 2. Başlangıç & Hedef Seçimi (R1)
        pt_box = ttk.LabelFrame(right, text="2. Başlangıç ve Hedef Seçimi (R1 Doğrulama)", padding=6)
        pt_box.pack(fill=tk.X, pady=4)

        ttk.Label(pt_box, text="Etiketli Başlangıç:").grid(row=0, column=0, sticky=tk.W)
        self.start_cb = ttk.Combobox(pt_box, state="readonly", width=10)
        self.start_cb.grid(row=0, column=1, padx=4, pady=2)
        self.start_cb.bind("<<ComboboxSelected>>", lambda e: self._sync_coords_from_landmark("start"))

        ttk.Label(pt_box, text="X (m):").grid(row=0, column=2)
        self.sx_entry = ttk.Entry(pt_box, width=7)
        self.sx_entry.grid(row=0, column=3, padx=2)
        ttk.Label(pt_box, text="Y (m):").grid(row=0, column=4)
        self.sy_entry = ttk.Entry(pt_box, width=7)
        self.sy_entry.grid(row=0, column=5, padx=2)

        ttk.Label(pt_box, text="Etiketli Hedef:").grid(row=1, column=0, sticky=tk.W)
        self.goal_cb = ttk.Combobox(pt_box, state="readonly", width=10)
        self.goal_cb.grid(row=1, column=1, padx=4, pady=2)
        self.goal_cb.bind("<<ComboboxSelected>>", lambda e: self._sync_coords_from_landmark("goal"))

        ttk.Label(pt_box, text="X (m):").grid(row=1, column=2)
        self.gx_entry = ttk.Entry(pt_box, width=7)
        self.gx_entry.grid(row=1, column=3, padx=2)
        ttk.Label(pt_box, text="Y (m):").grid(row=1, column=4)
        self.gy_entry = ttk.Entry(pt_box, width=7)
        self.gy_entry.grid(row=1, column=5, padx=2)

        btn_plan_row = ttk.Frame(pt_box)
        btn_plan_row.grid(row=2, column=0, columnspan=6, sticky=tk.EW, pady=(6, 0))
        ttk.Button(btn_plan_row, text="Rota Planla (A*)", command=self.on_plan_route).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 4)
        )
        ttk.Button(
            btn_plan_row, text="Otomatik R1 & R2 Testlerini Koş", command=self.run_r1_r2_verification_suite
        ).pack(side=tk.RIGHT, expand=True, fill=tk.X)

        # 3. Robot Durumu ve Operatör Kontrolleri (R8 & R9)
        st_box = ttk.LabelFrame(right, text="3. Robot Durumu ve Operatör Kontrolleri (R8 & R9)", padding=6)
        st_box.pack(fill=tk.X, pady=4)

        self.status_lbl = tk.Label(
            st_box, text=f"DURUM: {self.robot_state}", bg="#E2E8F0", fg="#0F172A",
            font=("Segoe UI", 9, "bold"), pady=6
        )
        self.status_lbl.pack(fill=tk.X, pady=(0, 5))

        row1 = ttk.Frame(st_box)
        row1.pack(fill=tk.X, pady=2)
        ttk.Button(row1, text="▶ Sürüşü Başlat", command=self.on_start_run).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 4)
        )
        tk.Button(
            row1, text="■ ACİL DURDUR (STOP)", bg="#DC2626", fg="white",
            font=("Segoe UI", 9, "bold"), command=self.on_emergency_stop
        ).pack(side=tk.RIGHT, expand=True, fill=tk.X)

        row2 = ttk.Frame(st_box)
        row2.pack(fill=tk.X, pady=(4, 0))
        ttk.Button(row2, text="⚠ Engel Simüle Et (R8)", command=self.on_sim_obstacle).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 2)
        )
        ttk.Button(row2, text="⚡ Bağlantı Kes (R8)", command=self.on_sim_link_loss).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=2
        )
        ttk.Button(row2, text="↻ Hatayı Gider (R9)", command=self.on_recover_fault).pack(
            side=tk.RIGHT, expand=True, fill=tk.X, padx=(2, 0)
        )

        # 4. Tanılama Konsolu ve Log Dışa Aktarma
        log_box = ttk.LabelFrame(right, text="4. Tanılama Çıktısı & Test Logları (§5.4 / §7)", padding=6)
        log_box.pack(fill=tk.BOTH, expand=True, pady=4)

        self.log_text = tk.Text(log_box, height=10, width=50, font=("Consolas", 9))
        self.log_text.pack(fill=tk.BOTH, expand=True)
        ttk.Button(log_box, text="Logları Dosyaya Kaydet (.txt)", command=self.save_logs).pack(
            fill=tk.X, pady=(4, 0)
        )
        self.log("Uygulama başlatıldı (v3.1 - Köşe korumalı A* + ESP32 HTTP entegrasyonu).")

    def log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        self.log_text.insert(tk.END, f"[{ts}] {msg}\n")
        self.log_text.see(tk.END)

    # =========================================================== bağlantı ==
    def _busy(self) -> bool:
        return self.executor is not None and self.executor.is_alive()

    def _use_simulator(self, log: bool = True):
        self._poll_enabled = False
        self.link = SimulatedESP32(self.geometry, pose=tuple(self.robot_pose), map_data=self.engine.map_data)
        self.telemetry.event(self.link.kind, "link_mode", "simulator")
        if log:
            self.log("Simülatör moduna geçildi (örnek sensör verisi üretir).")

    def on_connect_wifi(self):
        if self._busy():
            messagebox.showwarning("Bağlantı", "Sürüş devam ederken bağlantı değiştirilemez. Önce durdurun.")
            return
        text = self.ip_entry.get().strip().replace("http://", "").replace("https://", "").rstrip("/")
        host, _, port = (text or DEFAULT_HOST).partition(":")  # "192.168.4.1" veya test için "127.0.0.1:8080"
        link = HttpESP32Link(host, int(port) if port else 80, timeout_s=1.2)
        try:
            st = link.get_status()
        except LinkError as exc:
            self.log(f"ESP32 bağlantı hatası ({exc}). 'RobotESP32' Wi-Fi ağına bağlı olduğunuzdan emin olun. "
                     "Simülatörde kalındı.")
            messagebox.showwarning(
                "Wi-Fi Bağlantı Uyarısı",
                f"ESP32 ({link.describe()}) yanıt vermedi.\n"
                "Bilgisayarınızın 'RobotESP32' ağına bağlı olduğunu kontrol edin.",
            )
            return
        self.link = link
        self._poll_fail = 0
        self._prev_ticks = (st.left_ticks, st.right_ticks)
        self._idle_track = False
        self.fault_active = False
        self.telemetry.status(st, link.kind, event="connect")
        self._show_telemetry(st)
        self.log(f"ESP32 Wi-Fi BAĞLANDI ({link.describe()}) | mode={st.mode} | hw_ready={st.hardware_ready} | "
                 f"L={st.left_ticks} R={st.right_ticks}")
        if st.yaw_deg is None:
            self.log("Not: yaw_deg null - IMU bağlanana kadar yön encoder'dan hesaplanır.")
        self.set_state("STOPPED (ESP32 Wi-Fi Bağlı)", "#DCFCE7")
        self._poll_enabled = True

    def on_switch_simulator(self):
        if self._busy():
            self._halt_executor()
            self._stop_robot_async("switch_to_simulator")
        self._use_simulator()
        self.fault_active = False
        self.telemetry_lbl.config(text="Mod: SİMÜLATÖR | left_ticks: - | right_ticks: - | motor: -")
        self.set_state("STOPPED (IDLE - Simülatör)", "#E2E8F0")

    def _poll_worker(self):
        """Wi-Fi modunda, sürüş yokken durumu periyodik okur (sürüşte executor okur)."""
        while not self._closing:
            time.sleep(POLL_PERIOD_S)
            if not self._poll_enabled or self._busy() or not isinstance(self.link, HttpESP32Link):
                continue
            link = self.link
            try:
                st = link.get_status()
                self._poll_fail = 0
                self.events.put(("idle_status", st))
            except LinkError as exc:
                self._poll_fail += 1
                self.telemetry.event(link.kind, "poll_error", str(exc))
                if self._poll_fail == LINK_LOSS_AFTER:
                    self.events.put(("idle_link_lost", str(exc)))

    def _show_telemetry(self, st):
        mode = "SİM" if isinstance(self.link, SimulatedESP32) else "Wi-Fi OK"
        yaw = "-" if st.yaw_deg is None else f"{st.yaw_deg:.1f}°"
        dist = "-" if st.distance_mm is None else f"{st.distance_mm:.0f}mm"
        self.telemetry_lbl.config(
            text=f"{mode} | L:{st.left_ticks} R:{st.right_ticks} | yaw:{yaw} | mesafe:{dist}\n"
                 f"motor:{st.motor_state} | reason:{st.stop_reason} | rtt:{st.rtt_ms:.0f}ms"
        )

    def _on_idle_status(self, st):
        self._show_telemetry(st)
        cur = (st.left_ticks, st.right_ticks)
        moved = self._prev_ticks is not None and None not in cur and None not in self._prev_ticks \
            and cur != self._prev_ticks
        note = ""
        if moved:
            dl, dr = cur[0] - self._prev_ticks[0], cur[1] - self._prev_ticks[1]
            self.log(f"Telemetri Encoder -> left_ticks: {cur[0]} (+{dl}), right_ticks: {cur[1]} (+{dr}) "
                     f"| motor: {st.motor_state}")
            # Encoder işaretsiz: yön bilinmeden haritada ilerletmek yanlış olur (dönüşü ileri sanar).
            # Firmware status'a "drive_dir" eklerse boşta WASD sürüşü de haritada izlenir.
            if st.drive_dir is not None:
                if not self._idle_track:
                    self.estimator.reset(*self.robot_pose)
                    self._idle_track = True
                    self.estimator.update(st, "x")  # referans al
                else:
                    self.estimator.update(st, st.drive_dir)
                    self.robot_pose = list(self.estimator.pose)
                    self.draw_map()
            else:
                note = "drive_dir yok - harita konumu güncellenmedi"
        self._prev_ticks = cur
        self.telemetry.status(st, self.link.kind, pose=self.robot_pose, note=note)
        if st.stop_requested and self.robot_state.startswith("MOVING"):
            self.set_state(f"STOPPED ({st.stop_reason})", "#FECACA")

    # ============================================================== harita ==
    def _refresh_landmarks(self):
        keys = list(self.engine.landmarks.keys())
        self.start_cb["values"] = keys
        self.goal_cb["values"] = keys
        if keys:
            self.start_cb.set(keys[0])
            self.goal_cb.set(keys[-1])
            self._sync_coords_from_landmark("start")
            self._sync_coords_from_landmark("goal")

    def _sync_coords_from_landmark(self, which: str):
        if which == "start":
            key = self.start_cb.get()
            info = self.engine.landmarks[key]
            self.sx_entry.delete(0, tk.END)
            self.sx_entry.insert(0, f"{info['x']:.2f}")
            self.sy_entry.delete(0, tk.END)
            self.sy_entry.insert(0, f"{info['y']:.2f}")
            self.robot_pose = [info["x"], info["y"], info.get("heading_deg", 0.0)]
            self.trail = []
            self._idle_track = False
            self.draw_map()
        else:
            key = self.goal_cb.get()
            info = self.engine.landmarks[key]
            self.gx_entry.delete(0, tk.END)
            self.gx_entry.insert(0, f"{info['x']:.2f}")
            self.gy_entry.delete(0, tk.END)
            self.gy_entry.insert(0, f"{info['y']:.2f}")

    def on_preset_selected(self, _event=None):
        self._cancel_sim()
        data = PRESET_MAPS[self.preset_var.get()]
        self.engine.load_map(data)
        self.current_route = None
        self._refresh_landmarks()
        self.set_state("STOPPED (IDLE)", "#E2E8F0")
        self.draw_map()
        self.log(f"Senaryo yüklendi: {data['name']}")

    def load_map_file(self):
        path = filedialog.askopenfilename(filetypes=[("JSON Map", "*.json")])
        if not path:
            return
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        self._cancel_sim()
        self.engine.load_map(data)
        self.current_route = None
        self._refresh_landmarks()
        self.draw_map()
        self.log(f"Harita dosyası yüklendi: {path}")

    def _w2c(self, x: float, y: float) -> tuple[float, float]:
        scale = self.canvas_size / self.engine.width
        return (x * scale, self.canvas_size - (y * scale))

    def draw_map(self):
        self.canvas.delete("all")
        val = 0.0
        while val <= self.engine.width + 1e-6:
            px, py = self._w2c(val, val)
            self.canvas.create_line(px, 0, px, self.canvas_size, fill="#E2E8F0")
            self.canvas.create_line(0, py, self.canvas_size, py, fill="#E2E8F0")
            val += 0.20

        for r in range(self.engine.rows):
            for c in range(self.engine.cols):
                if self.engine.grid[r][c]:
                    x0, y0 = c * self.engine.res, r * self.engine.res
                    cx0, cy0 = self._w2c(x0, y0 + self.engine.res)
                    cx1, cy1 = self._w2c(x0 + self.engine.res, y0)
                    self.canvas.create_rectangle(cx0, cy0, cx1, cy1, fill="#FEE2E2", outline="")

        for obs in self.engine.obstacles:
            cx0, cy0 = self._w2c(obs["x_min"], obs["y_max"])
            cx1, cy1 = self._w2c(obs["x_max"], obs["y_min"])
            self.canvas.create_rectangle(cx0, cy0, cx1, cy1, fill="#475569", outline="#0F172A", width=2)
            self.canvas.create_text(
                (cx0 + cx1) / 2, (cy0 + cy1) / 2, text=obs.get("id", "OBS"),
                fill="white", font=("Segoe UI", 8, "bold")
            )

        if self.current_route and self.current_route["success"]:
            pts = self.current_route["waypoints"]
            for i in range(len(pts) - 1):
                x1, y1 = self._w2c(*pts[i])
                x2, y2 = self._w2c(*pts[i + 1])
                self.canvas.create_line(x1, y1, x2, y2, fill="#2563EB", width=3)
            for seg in self.current_route["segments"]:
                sx, sy = self._w2c(*seg["to"])
                self.canvas.create_oval(sx - 3, sy - 3, sx + 3, sy + 3, fill="#1D4ED8", outline="")

        # Tahmini iz (encoder/IMU ile hesaplanan gerçek hareket)
        if len(self.trail) >= 2:
            flat = []
            for x, y in self.trail:
                flat.extend(self._w2c(x, y))
            self.canvas.create_line(*flat, fill="#F97316", width=2, dash=(4, 3))

        for name, info in self.engine.landmarks.items():
            cx, cy = self._w2c(info["x"], info["y"])
            rad = math.radians(info.get("heading_deg", 0.0))
            self.canvas.create_line(
                cx, cy, cx + 22 * math.cos(rad), cy - 22 * math.sin(rad),
                arrow=tk.LAST, fill="#059669", width=2
            )
            self.canvas.create_oval(cx - 6, cy - 6, cx + 6, cy + 6, fill="#10B981", outline="#064E3B", width=2)
            self.canvas.create_text(
                cx, cy - 14, text=f"{name} ({info['x']:.2f},{info['y']:.2f})",
                font=("Segoe UI", 8, "bold"), fill="#065F46"
            )

        rx, ry = self._w2c(self.robot_pose[0], self.robot_pose[1])
        rrad = math.radians(self.robot_pose[2])
        self.canvas.create_oval(rx - 9, ry - 9, rx + 9, ry + 9, fill="#F97316", outline="#9A3412", width=2)
        self.canvas.create_line(
            rx, ry, rx + 18 * math.cos(rrad), ry - 18 * math.sin(rrad),
            arrow=tk.LAST, fill="#7C2D12", width=2
        )

    def _start_heading(self, x: float, y: float) -> float:
        """Robot etiketli noktaya o noktanın yönüyle konur; değilse mevcut yön kullanılır."""
        for info in self.engine.landmarks.values():
            if abs(info["x"] - x) < 1e-6 and abs(info["y"] - y) < 1e-6:
                return float(info.get("heading_deg", 0.0))
        return float(self.robot_pose[2])

    def on_plan_route(self):
        try:
            start = (float(self.sx_entry.get()), float(self.sy_entry.get()))
            goal = (float(self.gx_entry.get()), float(self.gy_entry.get()))
        except ValueError:
            self.log("R1 RED: Sayısal olmayan koordinat girişi!")
            messagebox.showerror("Giriş Hatası", "Koordinatlar sayısal değer olmalıdır.")
            return

        res = self.engine.plan_route(start, goal)
        self.current_route = res
        if res["success"]:
            self.robot_pose = [start[0], start[1], self._start_heading(*start)]
            self.trail = []
            cmds = segments_to_commands(res["segments"], self.robot_pose[2])
            n_turn = sum(c["action"] == "turn" for c in cmds)
            self.log(
                f"R2 ROTA OK: {start} -> {goal} | Mesafe: {res['total_distance']} m | "
                f"Segment: {len(res['segments'])} (<=0.20m) | Nominal komut: {len(cmds)} "
                f"({n_turn} dön, {len(cmds) - n_turn} sür) | Süre: {res['elapsed_ms']} ms"
            )
        else:
            self.log(f"{res['reason']} (Süre: {res['elapsed_ms']} ms)")
            messagebox.showwarning("Rota / Nokta Doğrulama (R1/R2)", res["reason"])
        self.draw_map()

    def set_state(self, state_text: str, bg: str):
        self.robot_state = state_text
        self.status_lbl.config(text=f"DURUM: {state_text}", bg=bg)
        self.log(f"[DURUM R8/R9] -> {state_text}")

    # ============================================================== sürüş ==
    def on_start_run(self):
        if self.fault_active:
            messagebox.showwarning("R9 Güvenlik Kilidi", "Önce aktif engel/bağlantı hatasını giderin.")
            return
        if not self.current_route or not self.current_route["success"]:
            messagebox.showinfo("Bilgi", "Önce geçerli bir rota planlamalısınız.")
            return
        if self._busy():
            return
        segs = self.current_route["segments"]
        sx, sy = segs[0]["from"]
        heading = self._start_heading(sx, sy)
        cmds = segments_to_commands(segs, heading)
        strategy = STRATEGIES[self.strategy_var.get()]

        self.estimator.reset(sx, sy, heading)
        self.robot_pose = [sx, sy, heading]
        self.trail = [(sx, sy)]
        self._idle_track = False
        self._prev_ticks = None  # sürüş sonrası ilk boşta okuma yeni referans olsun
        if isinstance(self.link, SimulatedESP32):
            self.link.map_data = self.engine.map_data
            self.link.set_pose(sx, sy, heading)

        self.log(f"Sürüş: {len(segs)} segment, başlangıç yönü {heading:.1f}°, yöntem: {self.strategy_var.get()}, "
                 f"bağlantı: {self.link.describe()}")
        self.telemetry.event(self.link.kind, "run_start", f"{len(cmds)} nominal komut, {strategy}",
                             self.estimator.pose)
        self.executor = RouteExecutor(self.link, cmds, self.estimator, self.events, self.telemetry,
                                      strategy=strategy, obstacle_mm=OBSTACLE_STOP_MM)
        self.set_state("MOVING (Otonom İlerliyor)", "#BBF7D0")
        self.executor.start()

    def _halt_executor(self):
        if self._busy():
            self.executor.cancel()

    def _stop_robot_async(self, reason: str):
        """POST /api/v1/stop arayüzü dondurmadan arka planda gönderilir."""
        link = self.link

        def work():
            try:
                resp = link.stop()
                self.events.put(("log", f"POST /api/v1/stop ({reason}) -> acknowledged={resp.get('acknowledged')}, "
                                        f"motor_control_available={resp.get('motor_control_available')}, "
                                        f"HTTP {resp.get('http_status')}"))
                self.telemetry.event(link.kind, "stop", f"{reason}: {resp}")
            except LinkError as exc:
                self.events.put(("log", f"POST /api/v1/stop UYARI ({exc}). "
                                        "Firmware 500 ms içinde komut gelmezse motorları kendisi durdurur."))
                self.telemetry.event(link.kind, "stop_failed", str(exc))

        threading.Thread(target=work, daemon=True).start()

    def _cancel_sim(self):
        """Harita değişirse süren sürüşü durdur (Arif'in v2/v3 adıyla uyumlu)."""
        if self._busy():
            self._halt_executor()
            self._stop_robot_async("map_changed")

    def on_emergency_stop(self):
        self._halt_executor()
        self.fault_active = True
        self._stop_robot_async("operator")
        self.set_state("STOPPED (Acil Durdurma - R9 Kilitli)", "#FECACA")

    def on_sim_obstacle(self):
        self._halt_executor()
        self._stop_robot_async("obstacle_test")
        self.fault_active = True
        self.set_state("STOPPED - OBSTACLE DETECTED (R6/R8)", "#FED7AA")

    def on_sim_link_loss(self):
        # Gerçek kopmayı test etmek için laptop Wi-Fi'ı kapatılmalı; bu buton yalnızca arayüz durumunu dener.
        self._halt_executor()
        self.fault_active = True
        self.set_state("STOPPED - LINK LOSS (R7/R8)", "#FCA5A5")

    def on_recover_fault(self):
        # R9: hata giderilse bile operatör etiketli noktadan yeni başlatma verene kadar STOPPED kalır
        self.fault_active = False
        self._poll_fail = 0
        self.set_state("STOPPED (Kurtarıldı - Yeni Başlatma Bekleniyor - R9)", "#FEF08A")

    def _on_run_done(self, outcome: str):
        self.telemetry.event(self.link.kind, f"run_{outcome}", "", self.estimator.pose)
        x, y, h = self.estimator.pose
        self.log(f"Sürüş bitti ({outcome}). Tahmini konum ({x:.3f}, {y:.3f}), yön {h:.1f}°")
        if outcome == "goal":
            gx, gy = self.current_route["segments"][-1]["to"]
            self.log(f"Hedefe tahmini uzaklık: {math.hypot(gx - x, gy - y) * 1000:.0f} mm "
                     "(R4 için gerçek konumu metreyle ölçün)")
            self.set_state("GOAL REACHED (Hedefe Ulaşıldı)", "#BFDBFE")
        elif outcome == "obstacle":
            self.fault_active = True
            self.set_state("STOPPED - OBSTACLE DETECTED (R6/R8)", "#FED7AA")
        elif outcome == "link_loss":
            self.fault_active = True
            self.set_state("STOPPED - LINK LOSS (R7/R8)", "#FCA5A5")
        elif outcome == "fault":
            self.fault_active = True
            self.set_state("STOPPED - FAULT (log'a bakın)", "#FCA5A5")
        # "cancelled": durum zaten ACİL DURDUR / hata butonu tarafından ayarlandı

    # ======================================================== olay pompası ==
    def _pump_events(self):
        try:
            while True:
                kind, data = self.events.get_nowait()
                if kind == "log":
                    self.log(data)
                elif kind == "telemetry":
                    self._show_telemetry(data[0])
                elif kind == "pose":
                    self.robot_pose = list(data)
                    self.trail.append((data[0], data[1]))
                    self.draw_map()
                elif kind == "done":
                    self._on_run_done(data)
                elif kind == "idle_status":
                    self._on_idle_status(data)
                elif kind == "idle_link_lost":
                    self.telemetry_lbl.config(text="Wi-Fi KOPTU! Bağlantı bekleniyor...")
                    self.log(f"R7: {LINK_LOSS_AFTER} durum okuması başarısız ({data})")
                    if not self.fault_active:
                        self.fault_active = True
                        self.set_state("STOPPED - LINK LOSS (R7/R8)", "#FCA5A5")
        except queue.Empty:
            pass
        if not self._closing:
            self.root.after(50, self._pump_events)

    # ============================================================ testler ==
    def run_r1_r2_verification_suite(self):
        self.log("=== OTOMATİK R1 & R2 DOĞRULAMA TEST PAKETİ BAŞLADI ===")
        nom_engine = NavigationEngine(PRESET_MAPS["1. Standart 3x3m Harita (R1 & R2 Açık Rotalar)"])

        r1_cases = [
            ("R1-T1 (Geçerli A->C)", (1.00, 1.00), (2.20, 2.20)),
            ("R1-T2 (Geçerli A->B)", (1.00, 1.00), (2.20, 1.00)),
            ("R1-T3 (Geçerli B->C)", (2.20, 1.00), (2.20, 2.20)),
            ("R1-T4 (Geçersiz: Engel İçi)", (1.60, 1.60), (2.20, 2.20)),
            ("R1-T5 (Geçersiz: Harita Dışı)", (1.00, 1.00), (3.40, 1.20)),
        ]
        for name, s, g in r1_cases:
            res = nom_engine.plan_route(s, g)
            status = "KABUL" if res["success"] else f"RED ({res['reason']})"
            self.log(f"{name}: {status} [{res['elapsed_ms']} ms]")

        blk1 = NavigationEngine(PRESET_MAPS["2. Kapalı Rota Senaryosu 1 (Tam Yatay Bariyer - R2)"])
        res_b1 = blk1.plan_route((1.00, 0.80), (2.20, 2.40))
        self.log(f"R2-T4 (Kapalı Bariyer A->C): {res_b1['reason']} [{res_b1['elapsed_ms']} ms]")

        blk2 = NavigationEngine(PRESET_MAPS["3. Kapalı Rota Senaryosu 2 (Çevrili Hedef C - R2)"])
        res_b2 = blk2.plan_route((2.20, 1.00), (2.35, 2.35))
        self.log(f"R2-T5 (Çevrili Hedef B->C): {res_b2['reason']} [{res_b2['elapsed_ms']} ms]")
        self.log("=== TEST PAKETİ TAMAMLANDI ===")

    def save_logs(self):
        with open("team47_r1_r2_verification_log.txt", "w", encoding="utf-8") as f:
            f.write(self.log_text.get("1.0", tk.END))
        self.log("Log dosyası kaydedildi: team47_r1_r2_verification_log.txt")
        messagebox.showinfo("Kaydedildi", "team47_r1_r2_verification_log.txt oluşturuldu.")

    def _on_close(self):
        self._closing = True
        if self._busy():
            self.executor.cancel()
            try:
                self.link.stop()
            except Exception:
                pass
        self.telemetry.close()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = Team47DesktopApp(root)
    root.mainloop()
