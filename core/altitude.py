"""
垂直高度調變 z(t)。

讓水平圖形在飛行中自由變化高度 -> 成為 3D 軌跡，對 VIO / 預測模型是更好的測試資料。
所有輸出都夾限在 SafeBox 的 [z_min, z_max] 安全帶內。
"""

from __future__ import annotations

from math import gcd
from typing import Dict

import numpy as np

from .geometry import SafeBox


def coprime_cycles(cycles, laps: int) -> int:
    """把高度起伏次數調成與圈數「互質」的最接近整數。

    若 cycles 與 laps 不互質 (例如 cycles==laps、或同為偶數)，每一圈在相同 XY 位置的
    高度會相同 -> 各圈在 3D 中完全重疊，看起來「收斂成一圈」。互質時各圈相位均勻錯開，
    形成 3D 編織/螺旋，每圈皆不同 (對 VIO/預測模型也是更好的資料)。
    """
    c = int(round(float(cycles)))
    if laps <= 1 or c <= 0:
        return c
    if gcd(c, laps) == 1:
        return c
    for d in range(1, laps + 1):          # 找最接近且互質的整數
        for cand in (c + d, c - d):
            if cand >= 1 and gcd(cand, laps) == 1:
                return cand
    return c


def _resolve_base_amp(box: SafeBox, cfg: Dict) -> tuple[float, float]:
    """解析 base 與 amplitude (auto 時用滿安全 z 帶)。"""
    a = cfg.get("altitude", {})
    base = a.get("base", "auto")
    amp = a.get("amplitude", "auto")

    base = box.z_mid if base == "auto" else float(base)
    if amp == "auto":
        # 用安全帶半幅的 ~90%，留一點餘裕避免夾限變平頂
        amp = 0.45 * box.z_span
    else:
        amp = float(amp)

    # 確保 base ± amp 不超出安全帶
    amp = min(amp, box.z_max - base, base - box.z_min)
    amp = max(amp, 0.0)
    return base, amp


def altitude_profile(t: np.ndarray, box: SafeBox, cfg: Dict) -> np.ndarray:
    """回傳與 t 等長的 z 陣列 (公尺, 相對地板)。"""
    a = cfg.get("altitude", {})
    mode = a.get("mode", "sine")
    cycles = float(a.get("cycles", 6))
    base, amp = _resolve_base_amp(box, cfg)

    duration = float(t[-1] - t[0]) if len(t) > 1 else 1.0
    if duration <= 0 or amp <= 0:
        return np.full_like(t, base)

    if mode == "triangle":
        # 三角波: 用反正弦把正弦轉成線性升降
        phase = 2 * np.pi * cycles * (t / duration)
        z = base + amp * (2.0 / np.pi) * np.arcsin(np.sin(phase))
    elif mode == "smooth_random":
        z = _smooth_random(t, base, amp, cycles, int(a.get("seed", 0)))
    else:  # sine (預設)
        phase = 2 * np.pi * cycles * (t / duration)
        z = base + amp * np.sin(phase)

    return np.clip(z, box.z_min, box.z_max)


def _smooth_random(
    t: np.ndarray, base: float, amp: float, cycles: float, seed: int
) -> np.ndarray:
    """平滑亂數高度: 在數個控制點間做三次內插。"""
    rng = np.random.default_rng(seed)
    n_ctrl = max(3, int(round(cycles)) + 2)
    duration = float(t[-1] - t[0])
    t_ctrl = np.linspace(t[0], t[-1], n_ctrl)
    z_ctrl = base + amp * rng.uniform(-1.0, 1.0, size=n_ctrl)
    z_ctrl[0] = base  # 起降平順
    z_ctrl[-1] = base
    try:
        from scipy.interpolate import CubicSpline  # 可選

        return CubicSpline(t_ctrl, z_ctrl)(t)
    except Exception:
        # 無 scipy 時退回平滑的 PCHIP-ish: 用 numpy 多段三次 Hermite 近似 -> 簡單線性後再平滑
        z = np.interp(t, t_ctrl, z_ctrl)
        # 移動平均平滑
        win = max(1, int(len(t) / (n_ctrl * 4)))
        if win > 1:
            kernel = np.ones(win) / win
            z = np.convolve(z, kernel, mode="same")
        return z
