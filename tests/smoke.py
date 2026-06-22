"""核心管線 smoke test：跑 5 種 pattern，檢查工時/邊界/速度。
用法: python tests/smoke.py
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
try:  # Windows 主控台預設非 UTF-8
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass

from core import patterns  # noqa: E402
from core.config import load_config  # noqa: E402
from core.geometry import safe_box_from_config  # noqa: E402
from core.planner import plan  # noqa: E402
from core.safety import box_summary  # noqa: E402


def main() -> int:
    cfg = load_config()
    print(box_summary(safe_box_from_config(cfg)))
    print(f"目標工時 {cfg['flight']['target_duration']}s, 速度 {cfg['flight']['cruise_speed']} m/s\n")

    header = f"{'pattern':<14}{'laps':>5}{'dur(s)':>9}{'len(m)':>9}{'vmax':>7}{'z range (m)':>16}{'  safety'}"
    print(header)
    print("-" * len(header))

    failures = 0
    for key, name in patterns.list_patterns():
        pr = plan(key, cfg)
        t = pr.trajectory
        b = t.bounds()
        zr = f"{b['z'][0]:.2f}~{b['z'][1]:.2f}"
        safe = "OK" if pr.report.ok else "ERR:" + "; ".join(pr.report.errors)
        warns = (" | " + "; ".join(pr.report.warnings)) if pr.report.warnings else ""
        print(f"{key:<14}{pr.laps:>5}{t.duration:>9.1f}{t.path_length_3d:>9.1f}"
              f"{t.max_speed:>7.2f}{zr:>16}   {safe}{warns}")

        # 斷言
        if not pr.report.ok:
            failures += 1
        if t.duration < cfg["flight"]["min_duration"] - 1:
            print(f"   !! {key} 工時 {t.duration:.0f}s < 下限")
            failures += 1
        # 邊界
        box = pr.box
        inside = all(box.contains(x, y, z) for x, y, z in zip(t.x, t.y, t.z))
        if not inside:
            print(f"   !! {key} 有點超出安全盒")
            failures += 1
        # z 確實有變化 (3D)
        if (b["z"][1] - b["z"][0]) < 0.2:
            print(f"   !! {key} z 幾乎沒變化，未達 3D")
            failures += 1
        # 閉合 (起點≈終點 in xy)
        if not (abs(t.x[0] - t.x[-1]) < 0.3 and abs(t.y[0] - t.y[-1]) < 0.3):
            print(f"   !! {key} 起點/終點 xy 未閉合")
            failures += 1

    print()
    if failures:
        print(f"FAILED: {failures} 項問題")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
