"""
幾何 / 座標工具。

- SafeBox：由空間尺寸 + 安全邊界推導的可用飛行盒 (房間本地 ENU, 中心為原點)。
- ENU(公尺) <-> WGS84 lat/lon：繞一個可設定假原點的本地切平面近似 (室內 5 m 等級
  誤差可忽略)。給 .waypoints (AUTO) 用，搭配飛控的 SET_GPS_GLOBAL_ORIGIN。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Tuple

import numpy as np

EARTH_RADIUS_M = 6378137.0  # WGS84 長半徑


@dataclass
class SafeBox:
    """可用飛行盒 (公尺, 房間本地座標; x=東, y=北, z=上, 中心原點在地板上方)。"""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    @property
    def half_x(self) -> float:
        return (self.x_max - self.x_min) / 2.0

    @property
    def half_y(self) -> float:
        return (self.y_max - self.y_min) / 2.0

    @property
    def z_mid(self) -> float:
        return (self.z_min + self.z_max) / 2.0

    @property
    def z_span(self) -> float:
        return self.z_max - self.z_min

    def contains(self, x: float, y: float, z: float, eps: float = 1e-6) -> bool:
        return (
            self.x_min - eps <= x <= self.x_max + eps
            and self.y_min - eps <= y <= self.y_max + eps
            and self.z_min - eps <= z <= self.z_max + eps
        )

    def clamp(self, x: float, y: float, z: float) -> Tuple[float, float, float]:
        return (
            min(max(x, self.x_min), self.x_max),
            min(max(y, self.y_min), self.y_max),
            min(max(z, self.z_min), self.z_max),
        )


def safe_box_from_config(cfg: Dict) -> SafeBox:
    """由 volume + margin 推導 SafeBox (水平置中)。"""
    v = cfg["volume"]
    m = cfg["margin"]
    half_x = max(0.0, v["size_x"] / 2.0 - m["wall"])
    half_y = max(0.0, v["size_y"] / 2.0 - m["wall"])
    z_min = m["floor"]
    z_max = max(z_min + 1e-3, v["size_z"] - m["ceiling"])
    return SafeBox(-half_x, half_x, -half_y, half_y, z_min, z_max)


def enu_to_latlon(
    east_m: np.ndarray | float,
    north_m: np.ndarray | float,
    origin_lat: float,
    origin_lon: float,
) -> Tuple[np.ndarray, np.ndarray]:
    """本地 ENU 位移 (公尺) -> WGS84 lat/lon (度)。等距切平面近似。"""
    east_m = np.asarray(east_m, dtype=float)
    north_m = np.asarray(north_m, dtype=float)
    dlat = north_m / EARTH_RADIUS_M
    dlon = east_m / (EARTH_RADIUS_M * math.cos(math.radians(origin_lat)))
    lat = origin_lat + np.degrees(dlat)
    lon = origin_lon + np.degrees(dlon)
    return lat, lon


def enu_to_ned(x_e: np.ndarray, y_n: np.ndarray, z_u: np.ndarray):
    """ENU (東,北,上) -> NED (北,東,下)。給 MAV_FRAME_LOCAL_NED 串流用。"""
    north = np.asarray(y_n, dtype=float)
    east = np.asarray(x_e, dtype=float)
    down = -np.asarray(z_u, dtype=float)
    return north, east, down
