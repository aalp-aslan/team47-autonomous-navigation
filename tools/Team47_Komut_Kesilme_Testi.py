"""Team 47: measure the ESP32 manual-drive watchdog on the bench."""

import json
import time
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import ProxyHandler, Request, build_opener

ROBOT = "http://192.168.4.1"
HTTP = build_opener(ProxyHandler({}))
STATUS_PATH = "/api/v1/status"
STOP_PATH = "/api/v1/stop"
MOVE_START = "/move?dir=w&start=1"
MOVE_REPEAT = "/move?dir=w"
TRIALS = 3


def request(path, method="GET"):
    try:
        with HTTP.open(Request(ROBOT + path, method=method), timeout=0.75) as response:
            return response.status, response.read()
    except HTTPError as error:
        with error:
            return error.code, error.read()


def status():
    code, data = request(STATUS_PATH)
    if code != 200:
        raise RuntimeError(f"Durum ekrani HTTP {code} dondurdu.")
    return json.loads(data)


def require_move(path):
    code, _ = request(path)
    if code != 200:
        raise RuntimeError(f"Surus komutu HTTP {code} dondurdu.")


def measure_timeout(log, trial):
    log(f"Deneme {trial}: kisa ileri komut dizisi.")
    require_move(MOVE_START)
    for _ in range(4):
        time.sleep(0.12)
        require_move(MOVE_REPEAT)

    if status().get("motor_state") != "moving":
        raise RuntimeError("Surus oncesi MOVING durumu gorulmedi.")

    # Use the send time as a conservative reference. Status reads never
    # refresh the last-movement timestamp in this firmware.
    last_send = time.monotonic()
    require_move(MOVE_REPEAT)

    while time.monotonic() - last_send < 1.5:
        reading = status()
        elapsed = time.monotonic() - last_send
        if reading.get("motor_state") == "stopped":
            reason = reading.get("stop_reason")
            log(f"  STOPPED ilk gorulme: {elapsed * 1000:.0f} ms, neden: {reason}")
            repeat_code, _ = request(MOVE_REPEAT)
            after_repeat = status().get("motor_state")
            log(f"  Eski komut: HTTP {repeat_code}, tekrar sonrasi: {after_repeat}")
            return (
                elapsed <= 1.0
                and reason == "command_timeout"
                and repeat_code == 409
                and after_repeat == "stopped"
            )
        time.sleep(0.04)

    log("  1.5 s icinde STOPPED gorulmedi.")
    return False


def main():
    log_lines = []

    def log(line):
        print(line, flush=True)
        log_lines.append(line)

    log("Team 47 - Komut kesilmesi testi")
    log("Wi-Fi acik kalir. Surus komutlari kesilir ve ESP32 durumunu okuruz.")
    log("Iki teker havada olmali. Acil durumda pil dugmesini O konumuna alin.")
    try:
        before = status()
        if before.get("mode") != "manual" or before.get("hardware_ready") is not True:
            raise RuntimeError("Gercek robotun manuel surus modu hazir degil.")
        if before.get("motor_state") != "stopped":
            raise RuntimeError("Robot baslangicta STOPPED olmalidir.")
    except (URLError, OSError, ValueError, RuntimeError) as error:
        log(f"Test baslamadi: {error}")
        return 1

    answer = input("Tekerlekler havada ve pil I konumundaysa EVET yazin: ")
    if answer.strip().upper() != "EVET":
        log("Test iptal edildi.")
        return 1

    results = []
    started = False
    try:
        for trial in range(1, TRIALS + 1):
            started = True
            passed = measure_timeout(log, trial)
            results.append(passed)
            log(f"  SONUC: {'PASS' if passed else 'FAIL'}")
            if not passed:
                break
            time.sleep(0.75)
    except (KeyboardInterrupt, URLError, OSError, ValueError, RuntimeError) as error:
        log(f"Test kesildi: {str(error) or 'Ctrl+C'}")
    finally:
        if started:
            try:
                request(STOP_PATH, method="POST")
            except (URLError, OSError):
                log("Son STOP istegine yanit gelmedi. Pili O konumuna alin.")

    passed_count = sum(results)
    log(f"OZET: {passed_count}/{TRIALS} PASS, {len(results)} deneme tamamlandi.")
    log("Rapor icin tekerlerin gozle durdugunu ayrica kaydedin. Pili O konumuna alin.")
    folder = Path("logs")
    folder.mkdir(exist_ok=True)
    path = folder / f"command_timeout_{time.strftime('%Y%m%d_%H%M%S')}.txt"
    path.write_text("\n".join(log_lines) + "\n", encoding="utf-8")
    print(f"Log: {path.resolve()}")
    return 0 if passed_count == TRIALS else 1


if __name__ == "__main__":
    raise SystemExit(main())
