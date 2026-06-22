"""
高階規劃入口：pattern -> 圈數 -> 3D 軌跡 -> 安全檢查。
CLI 與 GUI 都呼叫 plan()。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict

from . import patterns
from .altitude import altitude_profile, coprime_cycles
from .config import deep_update
from .geometry import SafeBox, safe_box_from_config
from .patterns.base import PatternResult
from .safety import SafetyReport, check_trajectory
from .timing import decide_laps
from .trajectory import Trajectory, arclength, build_trajectory


@dataclass
class PlanResult:
    key: str
    box: SafeBox
    pattern: PatternResult
    trajectory: Trajectory
    laps: int
    report: SafetyReport


def plan(key: str, cfg: Dict) -> PlanResult:
    box = safe_box_from_config(cfg)
    pr = patterns.generate(key, box, cfg)
    lap_len = arclength(pr.lap_xy)
    laps, _ = decide_laps(lap_len, cfg)

    # 避免高度起伏與圈數共振導致各圈在 3D 中重疊 (路徑「收斂成一圈」)
    req_cycles = cfg["altitude"].get("cycles", 6)
    eff_cycles = coprime_cycles(req_cycles, laps)
    cfg_eff = cfg
    if eff_cycles != int(round(float(req_cycles))):
        cfg_eff = deep_update(cfg, {"altitude": {"cycles": eff_cycles}})

    traj = build_trajectory(pr.display_name, pr.lap_xy, laps, box, cfg_eff, altitude_profile)
    traj.meta["altitude_cycles_requested"] = int(round(float(req_cycles)))
    traj.meta["altitude_cycles_effective"] = eff_cycles
    report = check_trajectory(traj, box, cfg)
    return PlanResult(key=key, box=box, pattern=pr, trajectory=traj, laps=laps, report=report)
