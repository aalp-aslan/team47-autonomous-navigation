# Team 47 — Autonomous Mobile Robot Navigation Using a Predefined Map

**Course:** 1413411011 - Interdisciplinary Design Project (Atlas University)  
**Team Members:**
* **Arif Alp Aslan** (CE) — Software and Data Lead (Desktop Application, A* Route Planning, Localization)
* **Emre Yolaçan** (CE) — Systems and Software Integration (Wi-Fi Communication)
* **Sude Tekden** (SE) — Hardware and Embedded Firmware
* **Deniz Tükle** (CE) — Hardware Lead

## Repository Structure
* `team47_desktop_v2.py` — Cross-platform Python/Tkinter desktop application for predefined metric map loading, R1 coordinate validation, A* path planning with clearance inflation (R2), $\le 0.20\text{ m}$ segment generation (R5), R8/R9 state management, and ESP32 Wi-Fi/simulator communication.
* `team47_r1_r2_verification_log.txt` — Timestamped verification test logs for R1, R2, R5, R8, and R9.

## How to Run the Desktop Application
1. Ensure **Python 3.10+** is installed (uses built-in `tkinter`, `math`, `heapq`, `json`, `socket`, and `time` libraries; no external `pip` packages required).
2. Run the application from the terminal:
   ```bash
   python team47_desktop_v2.py
