"""
命令列介面 (headless)。由 main.py --cli 進入。

  python main.py --cli list
  python main.py --cli preview circle [--out out.png]
  python main.py --cli export circle [--out output] [--formats waypoints,csv,plan,png]
  python main.py --cli export all
  python main.py --cli fly circle [--connect tcp:127.0.0.1:5760] [--confirm]
"""

from __future__ import annotations

import argparse
import os
import sys

try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass

from core import patterns
from core.config import load_config
from core.geometry import safe_box_from_config
from core.planner import plan as plan_pattern
from core.safety import DEFAULT_MAX_WAYPOINTS, box_summary


def _all_keys():
    return [k for k, _ in patterns.list_patterns()]


def _resolve_keys(name: str):
    if name == "all":
        return _all_keys()
    if name not in dict(patterns.list_patterns()):
        raise SystemExit(f"未知 pattern: {name}; 可用: {_all_keys()} 或 all")
    return [name]


def _print_plan_summary(pr):
    t = pr.trajectory
    print(f"  {pr.pattern.display_name}: {pr.laps} 圈, 工時 {t.duration:.0f}s, "
          f"長度 {t.path_length_3d:.0f}m, vmax {t.max_speed:.2f} m/s")
    for line in pr.report.as_lines():
        print("   " + line)


def cmd_list(args, cfg):
    print(box_summary(safe_box_from_config(cfg)))
    print("可用軌跡 patterns:")
    for k, name in patterns.list_patterns():
        print(f"  {k:<14} {name}")


def cmd_preview(args, cfg):
    import viz
    pr = plan_pattern(args.pattern, cfg)
    out = args.out or os.path.join("output", f"{args.pattern}_preview.png")
    viz.save_png(pr, cfg, out)
    _print_plan_summary(pr)
    print(f"  -> 已存預覽: {out}")


def cmd_export(args, cfg):
    from io_export import export_waypoints_dual, export_csv
    import viz

    fmts = [f.strip() for f in args.formats.split(",") if f.strip()]
    out_dir = args.out or "output"
    os.makedirs(out_dir, exist_ok=True)

    for key in _resolve_keys(args.pattern):
        pr = plan_pattern(key, cfg)
        _print_plan_summary(pr)
        base = os.path.join(out_dir, key)
        if "waypoints" in fmts:
            res = export_waypoints_dual(pr, cfg, base + ".waypoints")
            pinfo, cinfo = res["precision"], res["compact"]
            print(f"   -> {pinfo['path']} [高精度] 總項 {pinfo['total_items']} "
                  f"({pinfo['nav']} nav wp)")
            tag = "OK <=預算" if cinfo["within_budget"] else "仍超過!"
            print(f"   -> {cinfo['path']} [精簡/上飛控] 總項 {cinfo['total_items']} "
                  f"({cinfo['nav']} nav wp)  預算 {res['budget']} [{tag}]")
            max_wp = int(cfg.get("waypoints", {}).get("max_waypoints", DEFAULT_MAX_WAYPOINTS))
            if pinfo["total_items"] > max_wp:
                print(f"   [WARN] 高精度版 {pinfo['total_items']} 項 > {max_wp}; "
                      f"上飛控請用 _compact 版")
        if "csv" in fmts:
            n = export_csv(pr, cfg, base + ".csv")
            print(f"   -> {base}.csv ({n} 列)")
        if "png" in fmts:
            viz.save_png(pr, cfg, base + "_preview.png")
            print(f"   -> {base}_preview.png")


def cmd_fly(args, cfg):
    from runner import GuidedRunner
    pr = plan_pattern(args.pattern, cfg)
    _print_plan_summary(pr)
    conn = args.connect or cfg["guided"]["connection"]
    runner = GuidedRunner(conn)
    runner.run(pr, cfg, confirm=args.confirm)


def run_cli(argv):
    ap = argparse.ArgumentParser(prog="indoor_traj_studio", description="室內 3D 軌跡規劃 (CLI)")
    ap.add_argument("--config", default=None, help="自訂 YAML 設定檔")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="列出 patterns 與可用盒")

    p = sub.add_parser("preview", help="存 3D 預覽 PNG")
    p.add_argument("pattern")
    p.add_argument("--out", default=None)

    p = sub.add_parser("export", help="匯出 .waypoints / .csv / png")
    p.add_argument("pattern", help="pattern key 或 all")
    p.add_argument("--out", default=None, help="輸出資料夾 (預設 output)")
    p.add_argument("--formats", default="waypoints,csv", help="逗號分隔: waypoints,csv,png")

    p = sub.add_parser("fly", help="GUIDED 即時串流 (預設乾跑, 加 --confirm 才真飛)")
    p.add_argument("pattern")
    p.add_argument("--connect", default=None)
    p.add_argument("--confirm", action="store_true", help="真的解鎖起飛 (謹慎!)")

    args = ap.parse_args(argv)
    cfg = load_config(args.config)

    {
        "list": cmd_list,
        "preview": cmd_preview,
        "export": cmd_export,
        "fly": cmd_fly,
    }[args.cmd](args, cfg)
