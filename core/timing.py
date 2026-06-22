"""
工時規劃：依單圈長度、巡航速度與目標工時，決定要飛幾圈 (laps)，
使純飛行時間盡量落在 [min_duration, max_duration]、貼近 target_duration。
"""

from __future__ import annotations

import math
from typing import Dict, Tuple


def predicted_duration(lap_length_m: float, laps: int, speed: float) -> float:
    """估計純飛行工時 (秒, 以水平弧長計)。"""
    if speed <= 0:
        return 0.0
    return lap_length_m * laps / speed


def decide_laps(lap_length_m: float, cfg: Dict) -> Tuple[int, float]:
    """回傳 (laps, 預估工時)。

    cfg.flight.laps = 'auto' 時自動求圈數；給整數則直接採用。
    """
    f = cfg["flight"]
    speed = float(f["cruise_speed"])
    target = float(f["target_duration"])
    laps_cfg = f.get("laps", "auto")

    if isinstance(laps_cfg, int) or (isinstance(laps_cfg, str) and laps_cfg.isdigit()):
        laps = max(1, int(laps_cfg))
        return laps, predicted_duration(lap_length_m, laps, speed)

    if lap_length_m <= 0 or speed <= 0:
        return 1, 0.0

    # 最接近 target 的圈數，至少 1 圈
    laps = max(1, round(target * speed / lap_length_m))

    # 若仍低於下限，往上加圈直到 >= min_duration
    min_dur = float(f.get("min_duration", 200))
    while predicted_duration(lap_length_m, laps, speed) < min_dur:
        laps += 1

    return laps, predicted_duration(lap_length_m, laps, speed)
