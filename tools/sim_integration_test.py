"""Donanımsız entegrasyon testi: Arif'in rotası -> komutlar -> (simüle) ESP32 -> konum tahmini.

Kart gelmeden önce tüm zinciri tekrarlanabilir şekilde dener ve logs/ altına
özet (txt) + her senaryo için telemetri (csv) yazar. Gerçek kart sonuçlarının yerine GEÇMEZ.

    python tools/sim_integration_test.py
"""
import math
import os
import queue
import sys
import time

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "desktop"))
try:
    import tkinter  # noqa: F401
except ImportError:  # tkinter'sız ortamlarda (CI) Arif'in modülünü içe aktarabilmek için
    import types
    _tk = types.ModuleType("tkinter")
    _tk.Tk = object
    _tk.filedialog = _tk.messagebox = _tk.ttk = types.ModuleType("tkinter.stub")
    sys.modules.update({"tkinter": _tk, "tkinter.filedialog": _tk.filedialog,
                        "tkinter.messagebox": _tk.messagebox, "tkinter.ttk": _tk.ttk})

from esp32_link import SimulatedESP32, TelemetryLogger  # noqa: E402
from odometry import PoseEstimator, RobotGeometry  # noqa: E402
from route_commands import RouteExecutor, segments_to_commands  # noqa: E402
from team47_desktop_app import PRESET_MAPS, NavigationEngine  # noqa: E402

NOMINAL = "1. Standart 3x3m Harita (R1 & R2 Açık Rotalar)"
BARRIER = "2. Kapalı Rota Senaryosu 1 (Tam Yatay Bariyer - R2)"


def drive(map_key, start, goal, start_heading, strategy, null_sensors, out, seed=47):
    eng = NavigationEngine(PRESET_MAPS[map_key])
    route = eng.plan_route(start, goal)
    if not route["success"]:
        out(f"  rota yok: {route['reason']}")
        return None
    cmds = segments_to_commands(route["segments"], start_heading)
    geom = RobotGeometry()
    sim = SimulatedESP32(geom, pose=(start[0], start[1], start_heading), map_data=eng.map_data,
                         null_sensors=null_sensors, seed=seed)
    est = PoseEstimator(geom)
    est.reset(start[0], start[1], start_heading)
    name = f"{strategy}{'_nullsens' if null_sensors else ''}"
    lg = TelemetryLogger(os.path.join(ROOT, "logs"), prefix=f"sim_{name}")
    q = queue.Queue()
    ex = RouteExecutor(sim, cmds, est, q, lg, strategy=strategy)
    t0 = time.time()
    ex.start()
    ex.join(180)
    outcome, step_errs = None, []
    while not q.empty():
        kind, data = q.get()
        if kind == "done":
            outcome = data
        elif kind == "log" and "hata" in data:
            step_errs.append(float(data.split("hata ")[1].split(" mm")[0]))
    lg.close()
    ex_, ey_, eh_ = est.pose
    true_err = math.hypot(sim.true_x - goal[0], sim.true_y - goal[1]) * 1000
    est_err = math.hypot(sim.true_x - ex_, sim.true_y - ey_) * 1000
    out(f"  {name}: sonuç={outcome}, süre={time.time() - t0:.1f}s, {len(route['segments'])} segment / "
        f"{len(cmds)} nominal komut, adım sonu plan-tahmin farkı maks {max(step_errs):.0f} mm, "
        f"hedefte GERÇEK konum hatası {true_err:.0f} mm, tahmin-gerçek farkı {est_err:.0f} mm")
    out(f"    telemetri: {os.path.relpath(lg.path, ROOT)}")
    return outcome


def main():
    stamp = time.strftime("%Y%m%d_%H%M%S")
    path = os.path.join(ROOT, "logs", f"sim_integration_summary_{stamp}.txt")
    lines = []

    def out(m):
        print(m)
        lines.append(m)

    out(f"Team 47 donanımsız entegrasyon testi - {time.strftime('%Y-%m-%d %H:%M:%S')}")
    out("NOT: Simülatör sonuçlarıdır; gerçek kart testlerinin yerine geçmez.")
    out("[1] A(1.00,1.00, 0°) -> C(2.20,2.20), nominal harita")
    for strategy, null in (("manual_bridge", False), ("segment_api", False), ("manual_bridge", True)):
        drive(NOMINAL, (1.0, 1.0), (2.2, 2.2), 0.0, strategy, null, out)
    out("[2] R6 engel testi: bariyerli harita, B(2.20,0.80, 90°) -> duvara doğru düz sürüş")
    eng = NavigationEngine(PRESET_MAPS[BARRIER])
    geom = RobotGeometry()
    sim = SimulatedESP32(geom, pose=(2.2, 0.8, 90.0), map_data=eng.map_data)
    est = PoseEstimator(geom)
    est.reset(2.2, 0.8, 90.0)
    cmds = [{"seq": i, "step_id": i, "action": "drive", "turn_deg": 0.0, "distance_mm": 200,
             "target_heading_deg": 90.0, "to": (2.2, 0.8 + 0.2 * i)} for i in range(1, 7)]
    q = queue.Queue()
    ex = RouteExecutor(sim, cmds, est, q, None, strategy="manual_bridge", obstacle_mm=150)
    ex.start()
    ex.join(60)
    while not q.empty():
        kind, data = q.get()
        if kind == "done" or (kind == "log" and "R6" in data):
            out(f"  {kind}: {data}")
    gap = (1.50 - sim.true_y) * 1000
    out(f"  robot durduğunda duvara (y=1.50) gerçek mesafe: {gap:.0f} mm, motor_state={sim.motor_state}")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"Özet: {path}")


if __name__ == "__main__":
    main()
