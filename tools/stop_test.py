"""Motor çalışırken STOP testi (R8/R9) - tek kişiyle, tuşa basılı tutmadan.

Script telefonun yerine geçer: /move?dir=w&start=1 ile motorları başlatır ve basılı tutulan
tuşu taklit ederek 150 ms'de bir tekrar gönderir. --drive-s saniye sonra POST /api/v1/stop
gönderir, sonra "tuş hâlâ basılı" gibi tekrar göndermeye devam ederek robotun tekrar
kalkmadığını (409) ve encoder'ların durduğunu ölçer.

GÜVENLİK: Tekerlekler yere DEĞMEZKEN çalıştırın. Ctrl+C her an motorları durdurur.

Kullanım (RobotESP32 Wi-Fi'ına bağlı bilgisayarda, repo kökünden):
    python tools/stop_test.py
    python tools/stop_test.py --dir w --drive-s 2 --trials 3
"""
import argparse
import csv
import os
import sys
import time

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "desktop"))
from esp32_link import HttpESP32Link, LinkError  # noqa: E402

HEARTBEAT_S = 0.15  # web arayüzündeki setInterval ile aynı


def ts() -> str:
    t = time.time()
    return time.strftime("%H:%M:%S", time.localtime(t)) + f".{int((t % 1) * 1000):03d}"


def run_trial(link, direction, drive_s, hold_after_s, rows, trial, out):
    def sample(phase, http_code=""):
        st = link.get_status()
        rows.append({"trial": trial, "time": ts(), "t_s": f"{time.monotonic() - t0:.3f}", "phase": phase,
                     "http_move": http_code, "left_ticks": st.left_ticks, "right_ticks": st.right_ticks,
                     "motor_state": st.motor_state, "stop_reason": st.stop_reason,
                     "stop_requested": st.stop_requested, "rtt_ms": f"{st.rtt_ms:.0f}"})
        return st

    t0 = time.monotonic()
    before = sample("before")
    out(f"[{ts()}] Deneme {trial}: başlangıç ticks L/R={before.left_ticks}/{before.right_ticks}")
    code = link.manual_move(direction, start=True)
    out(f"[{ts()}] GET /move?dir={direction}&start=1 -> HTTP {code}")
    if code != 200:
        out("  Motor başlatılamadı, deneme iptal.")
        return None
    end_drive = time.monotonic() + drive_s
    while time.monotonic() < end_drive:
        time.sleep(HEARTBEAT_S)
        c = link.manual_move(direction)
        sample("driving", c)
    at_stop = rows[-1]
    t_stop0 = time.perf_counter()
    resp = link.stop()
    stop_ms = (time.perf_counter() - t_stop0) * 1000
    out(f"[{ts()}] POST /api/v1/stop -> HTTP {resp.get('http_status')} {resp}  ({stop_ms:.0f} ms)")

    # Tuş hâlâ basılıymış gibi tekrar gönder: firmware 409 dönmeli ve motor kalkmamalı
    codes = []
    t_end = time.monotonic() + hold_after_s
    last_change_s = 0.0
    prev = None
    t_after0 = time.monotonic()
    while time.monotonic() < t_end:
        time.sleep(HEARTBEAT_S)
        c = link.manual_move(direction)
        codes.append(c)
        st = sample("after_stop", c)
        cur = (st.left_ticks, st.right_ticks)
        if prev is not None and cur != prev:
            last_change_s = time.monotonic() - t_after0
        prev = cur
    final = rows[-1]
    coast_l = (final["left_ticks"] or 0) - (at_stop["left_ticks"] or 0)
    coast_r = (final["right_ticks"] or 0) - (at_stop["right_ticks"] or 0)
    drive_l = (at_stop["left_ticks"] or 0) - (before.left_ticks or 0)
    drive_r = (at_stop["right_ticks"] or 0) - (before.right_ticks or 0)

    res = {
        "trial": trial,
        "stop_http": resp.get("http_status"),
        "acknowledged": resp.get("acknowledged"),
        "motor_control_available": resp.get("motor_control_available"),
        "stop_rtt_ms": round(stop_ms),
        "motor_state_after": final["motor_state"],
        "stop_reason_after": final["stop_reason"],
        "repeat_codes": sorted(set(codes)),
        "drive_ticks_lr": (drive_l, drive_r),
        "coast_ticks_lr": (coast_l, coast_r),
        "ticks_settled_within_s": round(last_change_s + HEARTBEAT_S, 2),
    }
    res["pass"] = bool(
        res["stop_http"] == 200 and res["acknowledged"] and res["motor_control_available"]
        and res["motor_state_after"] == "stopped" and res["stop_reason_after"] == "api_stop"
        and set(codes) <= {409} and drive_l + drive_r > 0
    )
    out(f"  sürüşte ticks L/R={drive_l}/{drive_r}, stop sonrası kayma L/R={coast_l}/{coast_r}, "
        f"encoder ~{res['ticks_settled_within_s']} s içinde sabitlendi")
    out(f"  stop sonrası tekrar komut kodları={res['repeat_codes']} (beklenen [409]), "
        f"motor_state={res['motor_state_after']}, stop_reason={res['stop_reason_after']}")
    out(f"  SONUÇ: {'PASS' if res['pass'] else 'FAIL'}")
    if drive_l + drive_r > 0 and min(drive_l, drive_r) < 0.7 * max(drive_l, drive_r):
        out(f"  UYARI: sol/sağ encoder farkı büyük ({drive_l} vs {drive_r}). Encoder/motor kontrol edilmeli.")
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="192.168.4.1")
    ap.add_argument("--port", type=int, default=80)
    ap.add_argument("--dir", default="w", choices=list("wasd"))
    ap.add_argument("--drive-s", type=float, default=2.0)
    ap.add_argument("--hold-after-s", type=float, default=1.5)
    ap.add_argument("--trials", type=int, default=3)
    ap.add_argument("--yes", action="store_true", help="tekerlek uyarısını sorma")
    a = ap.parse_args(argv)

    link = HttpESP32Link(a.host, a.port, timeout_s=1.5)
    os.makedirs(os.path.join(ROOT, "logs"), exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    txt_path = os.path.join(ROOT, "logs", f"stop_test_{stamp}.txt")
    csv_path = os.path.join(ROOT, "logs", f"stop_test_{stamp}.csv")
    lines = []

    def out(msg):
        print(msg)
        lines.append(msg)

    if not a.yes:
        input("Tekerlekler havada mı? Devam için Enter, iptal için Ctrl+C: ")
    rows, results = [], []
    try:
        st = link.get_status()
        out(f"[{ts()}] Bağlandı {link.describe()}  mode={st.mode} hardware_ready={st.hardware_ready}")
        for i in range(1, a.trials + 1):
            r = run_trial(link, a.dir, a.drive_s, a.hold_after_s, rows, i, out)
            if r:
                results.append(r)
            link.manual_move("x")  # kilidi temiz bırak
            time.sleep(1.0)
    except KeyboardInterrupt:
        out("Ctrl+C: motorlar durduruluyor")
    except LinkError as exc:
        out(f"Bağlantı hatası: {exc}")
    finally:
        try:
            link.stop()
        except LinkError:
            pass
    passed = sum(r["pass"] for r in results)
    out(f"ÖZET: {passed}/{len(results)} deneme PASS")
    with open(txt_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    if rows:
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    print(f"Log: {txt_path}\nCSV: {csv_path}")
    return 0 if results and passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
