import copy
import heapq
import json
import math
import socket
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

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
            # y = 1.50 - 1.70 boyunca haritayı ikiye bölen tam engel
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
    """Harita doğrulama (R1), A* rota planlama (R2) ve <=0.20m segmentleme (R5) motoru."""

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
        """R2 & R5: <= 5 sn içinde A* rota üretir veya no-route döner, <= 0.20 m adımlara böler."""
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
                if 0 <= nr < self.rows and 0 <= nc < self.cols and not self.grid[nr][nc]:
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


class ESP32Bridge:
    """Emre'nin Wi-Fi bağlantı kodu için adaptör katmanı + yerleşik donanımsız simülatör."""

    def __init__(self):
        self.mode = "SIMULATOR"  # "SIMULATOR" veya "WIFI_TCP"
        self.sock = None
        self.connected = True

    def connect_tcp(self, host: str, port: int) -> tuple[bool, str]:
        try:
            self.sock = socket.create_connection((host, port), timeout=2.0)
            self.mode = "WIFI_TCP"
            self.connected = True
            return True, f"ESP32 Wi-Fi bağlantısı kuruldu ({host}:{port})"
        except Exception as exc:
            self.mode = "SIMULATOR"
            self.connected = True
            return False, f"Wi-Fi bağlantısı başarısız ({exc}). Simülatör modunda kalındı."

    def send_command(self, cmd_dict: dict) -> dict:
        payload = json.dumps(cmd_dict) + "\n"
        if self.mode == "WIFI_TCP" and self.sock:
            self.sock.sendall(payload.encode("utf-8"))
            raw = self.sock.recv(1024).decode("utf-8").strip()
            return json.loads(raw)
        # Simülatör yanıtı (Emre'nin ESP32 telemetri şemasıyla birebir uyumlu)
        return {
            "ack": True,
            "cmd": cmd_dict.get("type"),
            "status": "OK",
            "tof_front_m": 0.85,
            "enc_l": 120,
            "enc_r": 120,
        }


class Team47DesktopApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Team 47 - Autonomous Mobile Robot Navigation Desktop App (v2.0)")
        self.engine = NavigationEngine(PRESET_MAPS["1. Standart 3x3m Harita (R1 & R2 Açık Rotalar)"])
        self.bridge = ESP32Bridge()

        self.current_route = None
        self.robot_pose = [1.00, 1.00, 0.0]  # x, y, heading_deg
        self.current_seg_idx = 0
        self.fault_active = False
        self.sim_job = None

        # R8 / R9 Durum Makinesi
        self.robot_state = "STOPPED (IDLE)"

        self._build_ui()
        self._refresh_landmarks()
        self.draw_map()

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
            "● Yeşil: Etiketli Nokta & Yön   ━ Mavi: Planlı Rota (<=0.20m adımlar)   ▲ Turuncu: Robot Konumu"
        )
        ttk.Label(left, text=legend, font=("Segoe UI", 8)).pack(anchor=tk.W, pady=(4, 0))

        # SAĞ PANEL: Kontroller, Durum ve Tanılama
        right = ttk.Frame(main, width=410)
        right.pack(side=tk.RIGHT, fill=tk.Y)

        # 1. Harita Seçimi
        map_box = ttk.LabelFrame(right, text="1. Harita Yükleme ve Senaryo Seçimi", padding=6)
        map_box.pack(fill=tk.X, pady=(0, 5))

        self.preset_var = tk.StringVar(value="1. Standart 3x3m Harita (R1 & R2 Açık Rotalar)")
        preset_cb = ttk.Combobox(
            map_box, textvariable=self.preset_var, values=list(PRESET_MAPS.keys()), state="readonly"
        )
        preset_cb.pack(fill=tk.X, pady=(0, 4))
        preset_cb.bind("<<ComboboxSelected>>", self.on_preset_selected)

        ttk.Button(map_box, text="Harici Harita Dosyası Aç (.json)", command=self.load_map_file).pack(fill=tk.X)

        # 2. Başlangıç & Hedef Seçimi (Etiketli veya Manuel Koordinat - R1)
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

        # 3. Robot Durumu, Hareket ve R8/R9 Hata-Kurtarma Kontrolleri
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

        self.log_text = tk.Text(log_box, height=13, width=48, font=("Consolas", 9))
        self.log_text.pack(fill=tk.BOTH, expand=True)

        ttk.Button(log_box, text="Logları Dosyaya Kaydet (.txt)", command=self.save_logs).pack(
            fill=tk.X, pady=(4, 0)
        )

        self.log("Uygulama başlatıldı (Mod: ESP32 Simülatör / Wi-Fi Hazır).")

    def log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        self.log_text.insert(tk.END, f"[{ts}] {msg}\n")
        self.log_text.see(tk.END)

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
        # 0.20 m metrik ızgara
        val = 0.0
        while val <= self.engine.width + 1e-6:
            px, py = self._w2c(val, val)
            self.canvas.create_line(px, 0, px, self.canvas_size, fill="#E2E8F0")
            self.canvas.create_line(0, py, self.canvas_size, py, fill="#E2E8F0")
            val += 0.20

        # Genişletilmiş (Clearance) yasaklı hücreler
        for r in range(self.engine.rows):
            for c in range(self.engine.cols):
                if self.engine.grid[r][c]:
                    x0, y0 = c * self.engine.res, r * self.engine.res
                    cx0, cy0 = self._w2c(x0, y0 + self.engine.res)
                    cx1, cy1 = self._w2c(x0 + self.engine.res, y0)
                    self.canvas.create_rectangle(cx0, cy0, cx1, cy1, fill="#FEE2E2", outline="")

        # Fiziksel engeller
        for obs in self.engine.obstacles:
            cx0, cy0 = self._w2c(obs["x_min"], obs["y_max"])
            cx1, cy1 = self._w2c(obs["x_max"], obs["y_min"])
            self.canvas.create_rectangle(cx0, cy0, cx1, cy1, fill="#475569", outline="#0F172A", width=2)
            self.canvas.create_text(
                (cx0 + cx1) / 2, (cy0 + cy1) / 2, text=obs.get("id", "OBS"),
                fill="white", font=("Segoe UI", 8, "bold")
            )

        # Planlanan rota ve <=0.20 m segment düğümleri
        if self.current_route and self.current_route["success"]:
            pts = self.current_route["waypoints"]
            for i in range(len(pts) - 1):
                x1, y1 = self._w2c(*pts[i])
                x2, y2 = self._w2c(*pts[i + 1])
                self.canvas.create_line(x1, y1, x2, y2, fill="#2563EB", width=3)
            for seg in self.current_route["segments"]:
                sx, sy = self._w2c(*seg["to"])
                self.canvas.create_oval(sx - 3, sy - 3, sx + 3, sy + 3, fill="#1D4ED8", outline="")

        # Etiketli noktalar (A, B, C)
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

        # Robotun anlık konumu ve yönelim vektörü
        rx, ry = self._w2c(self.robot_pose[0], self.robot_pose[1])
        rrad = math.radians(self.robot_pose[2])
        self.canvas.create_oval(rx - 9, ry - 9, rx + 9, ry + 9, fill="#F97316", outline="#9A3412", width=2)
        self.canvas.create_line(
            rx, ry, rx + 18 * math.cos(rrad), ry - 18 * math.sin(rrad),
            arrow=tk.LAST, fill="#7C2D12", width=2.5
        )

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
        self.current_seg_idx = 0
        if res["success"]:
            self.robot_pose = [start[0], start[1], res["segments"][0]["heading_deg"]]
            self.log(
                f"R2 ROTA OK: {start} -> {goal} | Mesafe: {res['total_distance']} m | "
                f"Segment: {len(res['segments'])} (<=0.20m) | Süre: {res['elapsed_ms']} ms"
            )
        else:
            self.log(f"{res['reason']} (Süre: {res['elapsed_ms']} ms)")
            messagebox.showwarning("Rota / Nokta Doğrulama (R1/R2)", res["reason"])
        self.draw_map()

    def set_state(self, state_text: str, bg: str):
        self.robot_state = state_text
        self.status_lbl.config(text=f"DURUM: {state_text}", bg=bg)
        self.log(f"[DURUM R8/R9] -> {state_text}")

    def _cancel_sim(self):
        if self.sim_job is not None:
            self.root.after_cancel(self.sim_job)
            self.sim_job = None

    def on_start_run(self):
        if self.fault_active:
            messagebox.showwarning("R9 Güvenlik Kilidi", "Önce aktif engel/bağlantı hatasını giderin.")
            return
        if not self.current_route or not self.current_route["success"]:
            messagebox.showinfo("Bilgi", "Önce geçerli bir rota planlamalısınız.")
            return
        if self.current_seg_idx >= len(self.current_route["segments"]):
            self.current_seg_idx = 0
        self.set_state("MOVING (Otonom İlerliyor)", "#BBF7D0")
        self._step_simulation()

    def _step_simulation(self):
        if not self.robot_state.startswith("MOVING"):
            return
        segs = self.current_route["segments"]
        if self.current_seg_idx >= len(segs):
            self.set_state("GOAL REACHED (Hedefe Ulaşıldı)", "#BFDBFE")
            return

        seg = segs[self.current_seg_idx]
        self.bridge.send_command({"type": "MOVE_SEGMENT", "step": seg["step_id"], "dist": seg["length"]})
        self.robot_pose = [seg["to"][0], seg["to"][1], seg["heading_deg"]]
        self.log(
            f"Adım {seg['step_id']}/{len(segs)}: {seg['from']}->{seg['to']} "
            f"({seg['length']}m) [Dur-Ölç-Güncelle OK]"
        )
        self.current_seg_idx += 1
        self.draw_map()
        self.sim_job = self.root.after(450, self._step_simulation)

    def on_emergency_stop(self):
        self._cancel_sim()
        self.bridge.send_command({"type": "STOP"})
        self.set_state("STOPPED (Operatör Durdurdu)", "#FECACA")

    def on_sim_obstacle(self):
        self._cancel_sim()
        self.fault_active = True
        self.set_state("STOPPED - OBSTACLE DETECTED (R6/R8)", "#FED7AA")

    def on_sim_link_loss(self):
        self._cancel_sim()
        self.fault_active = True
        self.bridge.connected = False
        self.set_state("STOPPED - LINK LOSS (R7/R8)", "#FCA5A5")

    def on_recover_fault(self):
        # R9: Hata giderilse bile operatör yeni başlatma verene kadar STOPPED kalır
        self.fault_active = False
        self.bridge.connected = True
        self.set_state("STOPPED (Kurtarıldı - Yeni Başlatma Bekleniyor - R9)", "#FEF08A")

    def run_r1_r2_verification_suite(self):
        """R1 (3 geçerli, 2 geçersiz) ve R2 (3 ulaşılabilir, 2 kapalı) testlerini otomatik koşar."""
        self.log("=== OTOMATİK R1 & R2 DOĞRULAMA TEST PAKETİ BAŞLADI ===")
        nom_engine = NavigationEngine(PRESET_MAPS["1. Standart 3x3m Harita (R1 & R2 Açık Rotalar)"])

        # R1 Testleri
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

        # R2 Kapalı Rota Testleri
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


if __name__ == "__main__":
    root = tk.Tk()
    app = Team47DesktopApp(root)
    root.mainloop()