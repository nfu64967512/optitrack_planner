"""
安全檢查：超界、超速、工時不足、航點數過多。

回傳 SafetyReport (ok + 訊息列表)，GUI / CLI 會顯示。errors 會擋下飛行。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Tuple

import numpy as np

from .geometry import SafeBox
from .trajectory import Trajectory

# 設定鍵缺省時的後備預設 (與 config/default.yaml 一致; 集中定義避免各檔字面量分歧)
DEFAULT_MAX_WAYPOINTS = 1000


@dataclass
class SafetyReport:
    errors: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return len(self.errors) == 0

    def as_lines(self) -> List[str]:
        out = [f"[ERROR] {m}" for m in self.errors]
        out += [f"[WARN]  {m}" for m in self.warnings]
        if not out:
            out = ["[OK] 通過所有安全檢查"]
        return out


def check_trajectory(
    traj: Trajectory, box: SafeBox, cfg: Dict, n_waypoints: int | None = None
) -> SafetyReport:
    """對已建好的軌跡做安全檢查。"""
    r = SafetyReport()
    f = cfg["flight"]

    # 1) 邊界
    out = ~np.array(
        [box.contains(x, y, z) for x, y, z in zip(traj.x, traj.y, traj.z)]
    )
    if out.any():
        b = traj.bounds()
        r.errors.append(
            f"{int(out.sum())} 個點超出安全盒 "
            f"(x={b['x'][0]:.2f}~{b['x'][1]:.2f}, "
            f"y={b['y'][0]:.2f}~{b['y'][1]:.2f}, "
            f"z={b['z'][0]:.2f}~{b['z'][1]:.2f})"
        )

    # 2) 速度
    max_speed = float(f.get("max_speed", 1.0))
    if traj.max_speed > max_speed + 1e-3:
        r.errors.append(
            f"最大速度 {traj.max_speed:.2f} m/s 超過上限 {max_speed:.2f} m/s "
            f"(請降低 cruise_speed 或放大軌跡)"
        )

    # 3) 工時
    min_dur = float(f.get("min_duration", 200))
    max_dur = float(f.get("max_duration", 300))
    dur = traj.duration
    if dur < min_dur:
        r.warnings.append(
            f"純飛行工時 {dur:.0f} s 低於下限 {min_dur:.0f} s "
            f"(增加圈數或降低速度)"
        )
    elif dur > max_dur:
        r.warnings.append(
            f"純飛行工時 {dur:.0f} s 高於建議上限 {max_dur:.0f} s"
        )

    # 4) 航點數 (僅在有提供時)
    if n_waypoints is not None:
        max_wp = int(cfg.get("waypoints", {}).get("max_waypoints", DEFAULT_MAX_WAYPOINTS))
        if n_waypoints > max_wp:
            r.warnings.append(
                f"航點數 {n_waypoints} 超過建議上限 {max_wp} "
                f"(放大 point_spacing、開啟 use_spline，或改用 GUIDED 串流)"
            )

    return r


def box_summary(box: SafeBox) -> str:
    return (
        f"可用盒: x∈[{box.x_min:.2f},{box.x_max:.2f}] "
        f"y∈[{box.y_min:.2f},{box.y_max:.2f}] "
        f"z∈[{box.z_min:.2f},{box.z_max:.2f}] (m)"
    )
