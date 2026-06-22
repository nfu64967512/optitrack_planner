"""
軌跡資料結構與建構流程。

設計：每個 pattern 只負責產生「單圈、起點==終點」的水平折線 (Nx2, 公尺, 已縮放到
SafeBox)。本模組負責：
  1. 依 timing 決定的圈數把單圈接成連續折線
  2. 以定速沿弧長重新取樣 (constant-speed resample) -> 時間參數化
  3. 疊加垂直高度調變 z(t) 使其成為 3D
  4. 計算速度與機頭朝向 yaw
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Tuple

import numpy as np

from .geometry import SafeBox


@dataclass
class Trajectory:
    """時間參數化的 3D 軌跡 (房間本地 ENU; x=東, y=北, z=上)。"""

    name: str
    t: np.ndarray          # (N,) 秒, 由 0 起
    x: np.ndarray          # (N,) 東 (m)
    y: np.ndarray          # (N,) 北 (m)
    z: np.ndarray          # (N,) 上 (m, 相對地板)
    yaw: np.ndarray        # (N,) 弧度 (ENU: 0=+x 東, 逆時針為正)
    vx: np.ndarray         # (N,) m/s
    vy: np.ndarray
    vz: np.ndarray
    meta: Dict = field(default_factory=dict)

    @property
    def duration(self) -> float:
        return float(self.t[-1] - self.t[0]) if len(self.t) > 1 else 0.0

    @property
    def n(self) -> int:
        return int(len(self.t))

    @property
    def path_length_3d(self) -> float:
        d = np.sqrt(np.diff(self.x) ** 2 + np.diff(self.y) ** 2 + np.diff(self.z) ** 2)
        return float(np.sum(d))

    @property
    def speed_profile(self) -> np.ndarray:
        return np.sqrt(self.vx ** 2 + self.vy ** 2 + self.vz ** 2)

    @property
    def max_speed(self) -> float:
        return float(np.max(self.speed_profile)) if self.n else 0.0

    def bounds(self) -> Dict[str, Tuple[float, float]]:
        return {
            "x": (float(self.x.min()), float(self.x.max())),
            "y": (float(self.y.min()), float(self.y.max())),
            "z": (float(self.z.min()), float(self.z.max())),
        }


# ----------------------------------------------------------------------
# 折線工具
# ----------------------------------------------------------------------
def _dedupe(poly: np.ndarray, tol: float = 1e-6) -> np.ndarray:
    """移除連續重複點 (避免零長線段)。"""
    if len(poly) <= 1:
        return poly
    keep = [0]
    for i in range(1, len(poly)):
        if np.hypot(*(poly[i] - poly[keep[-1]])) > tol:
            keep.append(i)
    return poly[keep]


def arclength(poly: np.ndarray) -> float:
    """折線總長 (公尺)。"""
    poly = _dedupe(poly)
    if len(poly) < 2:
        return 0.0
    d = np.hypot(np.diff(poly[:, 0]), np.diff(poly[:, 1]))
    return float(np.sum(d))


def tile_closed(lap_xy: np.ndarray, laps: int) -> np.ndarray:
    """把「起點==終點」的單圈接成 laps 圈的連續折線 (接縫去重)。"""
    lap_xy = np.asarray(lap_xy, dtype=float)
    if laps <= 1:
        return lap_xy.copy()
    parts = [lap_xy]
    for _ in range(laps - 1):
        parts.append(lap_xy[1:])  # 丟掉與上一圈終點重複的起點
    return np.vstack(parts)


def _resample_constant_speed(
    poly: np.ndarray, speed: float, dt: float
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """沿折線弧長以定速重新取樣，回傳 (t, x, y)。"""
    poly = _dedupe(poly)
    seg = np.hypot(np.diff(poly[:, 0]), np.diff(poly[:, 1]))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(s[-1])
    duration = total / speed
    n = max(2, int(round(duration / dt)) + 1)
    t = np.linspace(0.0, duration, n)
    dist = np.clip(speed * t, 0.0, total)
    x = np.interp(dist, s, poly[:, 0])
    y = np.interp(dist, s, poly[:, 1])
    return t, x, y


def _compute_yaw(
    t: np.ndarray, vx: np.ndarray, vy: np.ndarray, cfg: Dict
) -> np.ndarray:
    """依設定計算機頭朝向 (弧度, ENU)。"""
    mode = cfg.get("yaw", {}).get("mode", "travel")
    if mode == "fixed":
        return np.full_like(t, np.radians(cfg["yaw"].get("fixed_deg", 0.0)))
    if mode == "spin":
        rate = np.radians(cfg["yaw"].get("spin_rate", 6.0))
        return np.unwrap((rate * t) % (2 * np.pi))
    # travel: 朝行進方向; 速度過小時沿用前一個有效角
    yaw = np.arctan2(vy, vx)
    speed = np.hypot(vx, vy)
    thresh = 0.05 * max(np.max(speed), 1e-6)
    last = yaw[0]
    for i in range(len(yaw)):
        if speed[i] < thresh:
            yaw[i] = last
        else:
            last = yaw[i]
    return np.unwrap(yaw)


def build_trajectory(
    name: str,
    lap_xy: np.ndarray,
    laps: int,
    box: SafeBox,
    cfg: Dict,
    altitude_fn,
) -> Trajectory:
    """把單圈折線 + 圈數組裝成完整 3D 軌跡。

    altitude_fn(t, box, cfg) -> z 陣列 (見 core/altitude.py)。
    """
    speed = float(cfg["flight"]["cruise_speed"])
    dt = float(cfg["flight"]["sample_dt"])

    full = tile_closed(np.asarray(lap_xy, dtype=float), laps)
    t, x, y = _resample_constant_speed(full, speed, dt)

    z = altitude_fn(t, box, cfg)

    vx = np.gradient(x, t)
    vy = np.gradient(y, t)
    vz = np.gradient(z, t)
    yaw = _compute_yaw(t, vx, vy, cfg)

    horiz_len = arclength(full)
    return Trajectory(
        name=name,
        t=t, x=x, y=y, z=z, yaw=yaw, vx=vx, vy=vy, vz=vz,
        meta={
            "laps": laps,
            "cruise_speed": speed,
            "horizontal_length_m": horiz_len,
            "single_lap_length_m": arclength(lap_xy),
        },
    )
