"""
右側參數面板。把控制項的值收集成 overrides，套用到 cfg。
"""

from __future__ import annotations

from typing import Dict

from PyQt6 import QtWidgets

from core.config import deep_update


def _dspin(lo, hi, val, step=0.1, decimals=2):
    w = QtWidgets.QDoubleSpinBox()
    w.setRange(lo, hi)
    w.setSingleStep(step)
    w.setDecimals(decimals)
    w.setValue(val)
    return w


class ParamPanel(QtWidgets.QScrollArea):
    def __init__(self, cfg: Dict, parent=None):
        super().__init__(parent)
        self.setWidgetResizable(True)
        host = QtWidgets.QWidget()
        self.setWidget(host)
        form = QtWidgets.QVBoxLayout(host)
        form.setSpacing(8)

        # ---- 飛行空間 ----
        g = QtWidgets.QGroupBox("飛行空間 (m)")
        gl = QtWidgets.QFormLayout(g)
        self.size_x = _dspin(0.5, 50, cfg["volume"]["size_x"], 0.5)
        self.size_y = _dspin(0.5, 50, cfg["volume"]["size_y"], 0.5)
        self.size_z = _dspin(0.5, 20, cfg["volume"]["size_z"], 0.5)
        self.m_wall = _dspin(0.0, 5, cfg["margin"]["wall"], 0.1)
        self.m_floor = _dspin(0.0, 5, cfg["margin"]["floor"], 0.1)
        self.m_ceil = _dspin(0.0, 5, cfg["margin"]["ceiling"], 0.1)
        gl.addRow("長 X", self.size_x)
        gl.addRow("寬 Y", self.size_y)
        gl.addRow("高 Z", self.size_z)
        gl.addRow("離牆", self.m_wall)
        gl.addRow("離地", self.m_floor)
        gl.addRow("離頂", self.m_ceil)
        form.addWidget(g)

        # ---- 飛行 ----
        g = QtWidgets.QGroupBox("飛行")
        gl = QtWidgets.QFormLayout(g)
        self.speed = _dspin(0.05, 5, cfg["flight"]["cruise_speed"], 0.05)
        self.max_speed = _dspin(0.1, 10, cfg["flight"]["max_speed"], 0.1)
        self.target = _dspin(10, 1200, cfg["flight"]["target_duration"], 10, 0)
        self.laps_auto = QtWidgets.QCheckBox("自動圈數")
        self.laps_auto.setChecked(str(cfg["flight"].get("laps", "auto")) == "auto")
        self.laps = QtWidgets.QSpinBox()
        self.laps.setRange(1, 999)
        self.laps.setValue(int(cfg["flight"]["laps"]) if str(cfg["flight"].get("laps")).isdigit() else 8)
        self.laps.setEnabled(not self.laps_auto.isChecked())
        self.laps_auto.toggled.connect(lambda c: self.laps.setEnabled(not c))
        gl.addRow("巡航速度 m/s", self.speed)
        gl.addRow("速度上限 m/s", self.max_speed)
        gl.addRow("目標工時 s", self.target)
        gl.addRow("", self.laps_auto)
        gl.addRow("手動圈數", self.laps)
        form.addWidget(g)

        # ---- 高度調變 ----
        g = QtWidgets.QGroupBox("垂直高度調變 (3D)")
        gl = QtWidgets.QFormLayout(g)
        self.alt_mode = QtWidgets.QComboBox()
        self.alt_mode.addItems(["sine", "triangle", "smooth_random"])
        self.alt_mode.setCurrentText(cfg["altitude"].get("mode", "sine"))
        self.alt_cycles = _dspin(0, 30, float(cfg["altitude"].get("cycles", 6)), 1, 0)
        self.alt_amp_auto = QtWidgets.QCheckBox("自動振幅")
        self.alt_amp_auto.setChecked(cfg["altitude"].get("amplitude", "auto") == "auto")
        self.alt_amp = _dspin(0, 10, 0.8, 0.1)
        if isinstance(cfg["altitude"].get("amplitude"), (int, float)):
            self.alt_amp.setValue(float(cfg["altitude"]["amplitude"]))
        self.alt_amp.setEnabled(not self.alt_amp_auto.isChecked())
        self.alt_amp_auto.toggled.connect(lambda c: self.alt_amp.setEnabled(not c))
        gl.addRow("模式", self.alt_mode)
        gl.addRow("起伏次數", self.alt_cycles)
        gl.addRow("", self.alt_amp_auto)
        gl.addRow("振幅 m", self.alt_amp)
        form.addWidget(g)

        # ---- 朝向 ----
        g = QtWidgets.QGroupBox("機頭朝向")
        gl = QtWidgets.QFormLayout(g)
        self.yaw_mode = QtWidgets.QComboBox()
        self.yaw_mode.addItems(["travel", "fixed", "spin"])
        self.yaw_mode.setCurrentText(cfg["yaw"].get("mode", "travel"))
        gl.addRow("模式", self.yaw_mode)
        form.addWidget(g)

        # ---- 匯出 (.waypoints) ----
        g = QtWidgets.QGroupBox("匯出 .waypoints")
        gl = QtWidgets.QFormLayout(g)
        self.origin_lat = _dspin(-90, 90, cfg["waypoints"]["origin_lat"], 0.0001, 8)
        self.origin_lon = _dspin(-180, 180, cfg["waypoints"]["origin_lon"], 0.0001, 8)
        self.spacing = _dspin(0.05, 5, cfg["waypoints"]["point_spacing"], 0.05)
        self.use_spline = QtWidgets.QCheckBox("曲線用 SPLINE")
        self.use_spline.setChecked(bool(cfg["waypoints"].get("use_spline", True)))
        self.takeoff_alt = _dspin(0.2, 10, cfg["waypoints"]["takeoff_alt"], 0.1)
        self.end_action = QtWidgets.QComboBox()
        self.end_action.addItems(["land", "rtl"])
        self.end_action.setCurrentText(cfg["waypoints"].get("end_action", "land"))
        gl.addRow("原點緯度", self.origin_lat)
        gl.addRow("原點經度", self.origin_lon)
        gl.addRow("航點間距 m", self.spacing)
        gl.addRow("", self.use_spline)
        gl.addRow("起飛高度 m", self.takeoff_alt)
        gl.addRow("結束動作", self.end_action)
        form.addWidget(g)

        # ---- GUIDED ----
        g = QtWidgets.QGroupBox("GUIDED 即時串流")
        gl = QtWidgets.QFormLayout(g)
        self.connection = QtWidgets.QLineEdit(cfg["guided"]["connection"])
        self.g_takeoff = _dspin(0.2, 10, cfg["guided"]["takeoff_alt"], 0.1)
        gl.addRow("連線", self.connection)
        gl.addRow("起飛高度 m", self.g_takeoff)
        form.addWidget(g)

        form.addStretch(1)

    def apply_to(self, base_cfg: Dict) -> Dict:
        """把面板值套到 base_cfg，回傳新的 cfg。"""
        laps = "auto" if self.laps_auto.isChecked() else int(self.laps.value())
        amp = "auto" if self.alt_amp_auto.isChecked() else float(self.alt_amp.value())
        overrides = {
            "volume": {
                "size_x": self.size_x.value(),
                "size_y": self.size_y.value(),
                "size_z": self.size_z.value(),
            },
            "margin": {
                "wall": self.m_wall.value(),
                "floor": self.m_floor.value(),
                "ceiling": self.m_ceil.value(),
            },
            "flight": {
                "cruise_speed": self.speed.value(),
                "max_speed": self.max_speed.value(),
                "target_duration": self.target.value(),
                "laps": laps,
            },
            "altitude": {
                "mode": self.alt_mode.currentText(),
                "cycles": self.alt_cycles.value(),
                "amplitude": amp,
            },
            "yaw": {"mode": self.yaw_mode.currentText()},
            "waypoints": {
                "origin_lat": self.origin_lat.value(),
                "origin_lon": self.origin_lon.value(),
                "point_spacing": self.spacing.value(),
                "use_spline": self.use_spline.isChecked(),
                "takeoff_alt": self.takeoff_alt.value(),
                "end_action": self.end_action.currentText(),
            },
            "guided": {
                "connection": self.connection.text().strip(),
                "takeoff_alt": self.g_takeoff.value(),
            },
        }
        return deep_update(base_cfg, overrides)
