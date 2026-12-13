"""Team 47 - Encoder (+ varsa IMU) verisinden konum hesabı (diferansiyel sürüş odometrisi).

ÖNEMLİ: Encoder'lar tek kanallı (yalnızca FALLING kesmesi) ve sayaç işaretsiz.
Yani darbe sayısı yönü söylemez; yön, o an gönderilen komuttan alınır
(w: ++, s: --, a: sol geri/sağ ileri, d: sol ileri/sağ geri).
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class RobotGeometry:
    # Varsayılanlar A0015 2WD şasi tahminleri (Arif'in v3 sabitleri). Deniz ölçünce güncellenecek;
    # yanlışsa mesafe/açı hesabı orantılı olarak yanlış çıkar.
    wheel_radius_m: float = 0.0325    # tekerlek yarıçapı
    track_width_m: float = 0.135      # iki tekerleğin yere değdiği noktalar arası (wheelbase)
    ticks_per_rev_l: float = 20.0     # sol tekerlek bir tam turdaki darbe sayısı
    ticks_per_rev_r: float = 20.0     # sağ tekerlek bir tam turdaki darbe sayısı

    @property
    def m_per_tick_l(self) -> float:
        return 2.0 * math.pi * self.wheel_radius_m / self.ticks_per_rev_l

    @property
    def m_per_tick_r(self) -> float:
        return 2.0 * math.pi * self.wheel_radius_m / self.ticks_per_rev_r

    @property
    def m_per_tick(self) -> float:
        return (self.m_per_tick_l + self.m_per_tick_r) / 2.0


# Komut -> (sol işaret, sağ işaret). Firmware'deki forward/backward/left/right ile aynı.
DIRECTION_SIGNS = {"w": (1, 1), "s": (-1, -1), "a": (-1, 1), "d": (1, -1), "x": (0, 0)}


def wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


class PoseEstimator:
    """Harita koordinatında (x, y metre; heading derece, +x ekseninden saat yönü tersine) konum tahmini."""

    def __init__(self, geometry: RobotGeometry | None = None, use_imu: bool = True):
        self.geom = geometry or RobotGeometry()
        self.use_imu = use_imu
        self.x = self.y = self.heading_deg = 0.0
        self._last_l = self._last_r = None
        self._last_yaw = None
        self._last_uptime = None
        self.heading_source = "encoder"

    @property
    def pose(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.heading_deg)

    def reset(self, x: float, y: float, heading_deg: float, status=None):
        """Bilinen bir başlangıç noktasında (ör. etiketli nokta A) tahmini sıfırla."""
        self.x, self.y, self.heading_deg = x, y, heading_deg
        self._last_l = self._last_r = self._last_yaw = self._last_uptime = None
        if status is not None:
            self._baseline(status)

    def _baseline(self, st):
        self._last_l, self._last_r = st.left_ticks, st.right_ticks
        self._last_yaw = st.yaw_deg
        self._last_uptime = st.uptime_ms

    def update(self, st, direction: str) -> dict:
        """Yeni bir durum okumasıyla konumu ilerlet. direction: o aralıkta uygulanan komut."""
        info = {"ok": False, "dl_m": 0.0, "dr_m": 0.0, "dtheta_deg": 0.0, "source": None}
        if st.left_ticks is None or st.right_ticks is None:
            info["reason"] = "encoder verisi null"
            return info
        rebooted = self._last_uptime is not None and st.uptime_ms < self._last_uptime
        if self._last_l is None or rebooted or st.left_ticks < self._last_l or st.right_ticks < self._last_r:
            self._baseline(st)  # ilk okuma veya ESP32 yeniden başladı: sayaçları yeniden referans al
            info["reason"] = "yeniden referans" + (" (ESP32 reset)" if rebooted else "")
            return info

        sl, sr = DIRECTION_SIGNS.get(direction, (0, 0))
        dl = sl * (st.left_ticks - self._last_l) * self.geom.m_per_tick_l
        dr = sr * (st.right_ticks - self._last_r) * self.geom.m_per_tick_r
        ds = (dl + dr) / 2.0
        dth_enc = math.degrees((dr - dl) / self.geom.track_width_m)

        if self.use_imu and st.yaw_deg is not None and self._last_yaw is not None:
            dth = wrap_deg(st.yaw_deg - self._last_yaw)
            self.heading_source = "imu"
        else:
            dth = dth_enc
            self.heading_source = "encoder"

        mid = math.radians(self.heading_deg + dth / 2.0)
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.heading_deg = wrap_deg(self.heading_deg + dth)
        self._baseline(st)
        info.update(ok=True, dl_m=dl, dr_m=dr, dtheta_deg=dth, dtheta_enc_deg=dth_enc, source=self.heading_source)
        return info


def progress_since(st0, st, geom: RobotGeometry, kind: str, use_imu: bool = True) -> float:
    """Bir hareketin başından beri kat edilen miktar.

    kind == "drive": ortalama tekerlek yolu (m)
    kind == "turn":  dönülen açı (derece, mutlak). IMU varsa IMU, yoksa encoder.
    """
    if st.left_ticks is None or st0.left_ticks is None:
        return 0.0
    dl = abs(st.left_ticks - st0.left_ticks) * geom.m_per_tick_l
    dr = abs(st.right_ticks - st0.right_ticks) * geom.m_per_tick_r
    if kind == "drive":
        return (dl + dr) / 2.0
    if use_imu and st.yaw_deg is not None and st0.yaw_deg is not None:
        return abs(wrap_deg(st.yaw_deg - st0.yaw_deg))
    return math.degrees((dl + dr) / geom.track_width_m)
