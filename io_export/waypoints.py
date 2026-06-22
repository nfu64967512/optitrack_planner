"""
QGC WPL 110 .waypoints 匯出 (AUTO 任務)。

欄位排列與 aeroplan-studio (mission/waypoint.py:to_qgc_line) 一致：
  seq, current, frame, command, p1..p4, lat, lon, alt, autocontinue (以 TAB 分隔)
差異：室內 5 m 等級需要更高座標精度，故 lat/lon 用 8 位小數 (~1.1 mm)，而非戶外的 6 位。

任務序列：HOME -> TAKEOFF -> DO_CHANGE_SPEED -> (NAV_WAYPOINT / NAV_SPLINE_WAYPOINT)*N
          -> LAND / RTL
座標：把房間本地 ENU 換算成繞「假原點」的 lat/lon (搭配飛控 SET_GPS_GLOBAL_ORIGIN)，
      高度用相對高度 (frame=3)。
"""

from __future__ import annotations

import os
from typing import Dict, List, Tuple

import numpy as np

from core.geometry import enu_to_latlon
from core.planner import PlanResult

# MAVLink 命令 / 座標系 (用整數，輸出格式穩定)
CMD_WAYPOINT = 16
CMD_RTL = 20
CMD_LAND = 21
CMD_TAKEOFF = 22
CMD_SPLINE_WAYPOINT = 82
CMD_DO_CHANGE_SPEED = 178
FRAME_GLOBAL = 0            # 絕對高度 (home 用)
FRAME_GLOBAL_REL_ALT = 3   # 相對 home 高度


def _p(v) -> str:
    """參數格式化：整數印整數、其餘精簡浮點。"""
    return f"{v:g}"


def _line(seq, current, frame, cmd, p1, p2, p3, p4, lat, lon, alt, cont) -> str:
    return (
        f"{seq}\t{current}\t{frame}\t{cmd}\t"
        f"{_p(p1)}\t{_p(p2)}\t{_p(p3)}\t{_p(p4)}\t"
        f"{lat:.8f}\t{lon:.8f}\t{alt:.2f}\t{cont}"
    )


def _resample_by_spacing(
    x: np.ndarray, y: np.ndarray, z: np.ndarray, spacing: float,
    max_points: int | None = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """沿 3D 弧長以固定間距取樣 (給航點用)。

    max_points: 若指定且依間距取樣會超過此數，改用等分 (linspace) 取剛好 max_points 點，
                以保證點數不超過上限 (精簡/上飛控版用)。
    """
    d = np.sqrt(np.diff(x) ** 2 + np.diff(y) ** 2 + np.diff(z) ** 2)
    s = np.concatenate([[0.0], np.cumsum(d)])
    total = float(s[-1])
    if total <= 0:
        return x[:1], y[:1], z[:1]
    target = np.arange(0.0, total, max(spacing, 1e-3))
    target = np.append(target, total)  # 確保含終點
    if max_points is not None and len(target) > max_points:
        target = np.linspace(0.0, total, max(2, int(max_points)))
    return (
        np.interp(target, s, x),
        np.interp(target, s, y),
        np.interp(target, s, z),
    )


# 非導航的固定項數 (home + takeoff + change_speed + 結束動作)
_OVERHEAD_ITEMS = 4

# fc_budget 設定缺省時的後備預設 (與 config/default.yaml 一致; 集中定義一處)
DEFAULT_FC_BUDGET = 650


def trajectory_to_waypoints(
    plan: PlanResult, cfg: Dict, mode: str = "precision"
) -> Tuple[List[str], int]:
    """回傳 (QGC WPL 110 行列表, 導航航點數)。

    mode:
      'precision' — 依 point_spacing 取樣，最忠實 (點數可能很多)。
      'compact'   — 保證「總任務項 <= fc_budget」，確保寫得進飛控。
                    若 precision 本來就在預算內，結果與 precision 相同。
    """
    w = cfg["waypoints"]
    origin_lat = float(w["origin_lat"])
    origin_lon = float(w["origin_lon"])
    spacing = float(w["point_spacing"])
    takeoff_alt = float(w["takeoff_alt"])
    speed = float(cfg["flight"]["cruise_speed"])
    use_spline = bool(w.get("use_spline", True)) and plan.pattern.is_smooth
    end_action = str(w.get("end_action", "land")).lower()
    if use_spline:
        spacing *= float(w.get("spline_spacing_mult", 3.0))

    max_points = None
    if mode == "compact":
        budget = int(w.get("fc_budget", DEFAULT_FC_BUDGET))
        max_points = max(2, budget - _OVERHEAD_ITEMS)  # 預留固定項

    t = plan.trajectory
    xs, ys, zs = _resample_by_spacing(t.x, t.y, t.z, spacing, max_points=max_points)
    lats, lons = enu_to_latlon(xs, ys, origin_lat, origin_lon)

    lines = ["QGC WPL 110"]
    seq = 0

    # 0: HOME (絕對, current=1) —— Mission Planner 慣例
    lines.append(_line(seq, 1, FRAME_GLOBAL, CMD_WAYPOINT, 0, 0, 0, 0,
                       origin_lat, origin_lon, 0.0, 1)); seq += 1
    # 1: TAKEOFF 到 takeoff_alt
    lines.append(_line(seq, 0, FRAME_GLOBAL_REL_ALT, CMD_TAKEOFF, 0, 0, 0, 0,
                       0.0, 0.0, takeoff_alt, 1)); seq += 1
    # 2: 設定巡航速度 (param1=1 groundspeed, param2=速度, param3=-1 不改油門)
    lines.append(_line(seq, 0, FRAME_GLOBAL_REL_ALT, CMD_DO_CHANGE_SPEED, 1, speed, -1, 0,
                       0.0, 0.0, 0.0, 1)); seq += 1

    # 導航航點
    nav_cmd = CMD_SPLINE_WAYPOINT if use_spline else CMD_WAYPOINT
    for lat, lon, alt in zip(lats, lons, zs):
        lines.append(_line(seq, 0, FRAME_GLOBAL_REL_ALT, nav_cmd, 0, 0, 0, 0,
                           float(lat), float(lon), float(alt), 1)); seq += 1
    n_nav = len(lats)

    # 結束動作
    if end_action == "rtl":
        lines.append(_line(seq, 0, FRAME_GLOBAL_REL_ALT, CMD_RTL, 0, 0, 0, 0,
                           0.0, 0.0, 0.0, 1)); seq += 1
    else:  # land 在最後一點
        lines.append(_line(seq, 0, FRAME_GLOBAL_REL_ALT, CMD_LAND, 0, 0, 0, 0,
                           float(lats[-1]), float(lons[-1]), 0.0, 1)); seq += 1

    return lines, n_nav


def export_waypoints_dual(plan: PlanResult, cfg: Dict, base_path: str) -> Dict:
    """雙通道輸出。

    base_path 例: 'output/circle.waypoints'
      -> 'output/circle.waypoints'          (高精度)
      -> 'output/circle_compact.waypoints'  (精簡, 總任務項 <= fc_budget)

    回傳 {'precision': {...}, 'compact': {...}}，含路徑、nav 數、總任務項數、是否在預算內。
    """
    root, ext = os.path.splitext(base_path)
    budget = int(cfg["waypoints"].get("fc_budget", DEFAULT_FC_BUDGET))
    out = {}
    for mode, p in (("precision", base_path), ("compact", f"{root}_compact{ext}")):
        lines, n_nav = trajectory_to_waypoints(plan, cfg, mode=mode)
        total = len(lines) - 1  # 扣掉 'QGC WPL 110' 標頭
        os.makedirs(os.path.dirname(os.path.abspath(p)) or ".", exist_ok=True)
        with open(p, "w", encoding="utf-8", newline="\n") as f:
            f.write("\n".join(lines) + "\n")
        out[mode] = {
            "path": p, "nav": n_nav, "total_items": total,
            "within_budget": total <= budget,
        }
    out["budget"] = budget
    return out
