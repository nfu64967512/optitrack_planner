"""
主視窗：左 pattern 清單 / 中 3D 預覽 / 右 參數面板 / 下 狀態與安全訊息。
"""

from __future__ import annotations

import os
import sys

from PyQt6 import QtCore, QtGui, QtWidgets

from core import patterns
from core.config import get, load_config, save_config
from core.planner import plan as plan_pattern
from .param_panel import ParamPanel
from .preview3d import Preview3D

_THIS = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_THIS)
_OUTPUT = os.path.join(_ROOT, "output")


class FlyWorker(QtCore.QThread):
    """背景執行 GUIDED 串流，避免卡住 UI。"""

    log = QtCore.pyqtSignal(str)
    done = QtCore.pyqtSignal(bool)

    def __init__(self, plan, cfg, confirm):
        super().__init__()
        self._plan, self._cfg, self._confirm = plan, cfg, confirm

    def run(self):
        try:
            from runner import GuidedRunner
            runner = GuidedRunner(self._cfg["guided"]["connection"],
                                  log=lambda m: self.log.emit(m))
            ok = runner.run(self._plan, self._cfg, confirm=self._confirm)
            self.done.emit(bool(ok))
        except Exception as e:  # noqa: BLE001
            self.log.emit(f"[ERROR] 飛行執行緒例外: {e}")
            self.done.emit(False)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Indoor Trajectory Studio — 室內 3D 軌跡規劃")
        self.resize(1280, 820)
        self.base_cfg = load_config()
        self.current_plan = None
        self._worker = None

        self._build_ui()
        self._select_first()

    # ---- UI 組裝 ----
    def _build_ui(self):
        self._build_toolbar()

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QHBoxLayout(central)

        # 左：pattern 清單
        self.pattern_list = QtWidgets.QListWidget()
        self.pattern_list.setMaximumWidth(220)
        for key, name in patterns.list_patterns():
            it = QtWidgets.QListWidgetItem(name)
            it.setData(QtCore.Qt.ItemDataRole.UserRole, key)
            self.pattern_list.addItem(it)
        self.pattern_list.currentRowChanged.connect(lambda _: self.generate())
        root.addWidget(self.pattern_list)

        # 中：預覽 + 狀態
        mid = QtWidgets.QWidget()
        midl = QtWidgets.QVBoxLayout(mid)
        midl.setContentsMargins(0, 0, 0, 0)
        self.preview = Preview3D(dpi=int(get(self.base_cfg, "ui.preview_dpi", 130)))
        midl.addWidget(self.preview, 1)
        self.stats = QtWidgets.QPlainTextEdit()
        self.stats.setReadOnly(True)
        self.stats.setMaximumHeight(150)
        self.stats.setObjectName("stats")
        midl.addWidget(self.stats)
        root.addWidget(mid, 1)

        # 右：參數
        self.panel = ParamPanel(self.base_cfg)
        self.panel.setMinimumWidth(330)
        self.panel.setMaximumWidth(380)
        root.addWidget(self.panel)

        self.statusBar().showMessage("就緒")
        self._apply_style()

    def _build_toolbar(self):
        tb = self.addToolBar("main")
        tb.setMovable(False)

        def act(text, slot):
            a = QtGui.QAction(text, self)
            a.triggered.connect(slot)
            tb.addAction(a)
            return a

        act("產生 / 預覽", self.generate)
        tb.addSeparator()
        act("匯出 .waypoints", lambda: self.export("waypoints"))
        act("匯出 CSV", lambda: self.export("csv"))
        act("匯出 PNG", lambda: self.export("png"))
        tb.addSeparator()
        act("連線並飛行 (GUIDED)", self.fly)
        tb.addSeparator()
        act("載入設定", self.load_cfg)
        act("儲存設定", self.save_cfg)

    def _apply_style(self):
        qss = os.path.join(_THIS, "style.qss")
        if os.path.exists(qss):
            with open(qss, "r", encoding="utf-8") as f:
                self.setStyleSheet(f.read())

    def _select_first(self):
        if self.pattern_list.count():
            self.pattern_list.setCurrentRow(0)

    # ---- 動作 ----
    def _selected_key(self):
        it = self.pattern_list.currentItem()
        return it.data(QtCore.Qt.ItemDataRole.UserRole) if it else None

    def _cfg(self):
        return self.panel.apply_to(self.base_cfg)

    def generate(self):
        key = self._selected_key()
        if not key:
            return
        try:
            cfg = self._cfg()
            self.current_plan = plan_pattern(key, cfg)
            self.preview.show_plan(self.current_plan, cfg)
            self._update_stats(self.current_plan)
        except Exception as e:  # noqa: BLE001
            self.statusBar().showMessage(f"產生失敗: {e}")
            self.stats.setPlainText(f"[ERROR] {e}")

    def _update_stats(self, pr):
        t = pr.trajectory
        b = t.bounds()
        cfg = self._cfg()
        from io_export.waypoints import DEFAULT_FC_BUDGET, trajectory_to_waypoints
        pl, _ = trajectory_to_waypoints(pr, cfg, mode="precision")
        cl, _ = trajectory_to_waypoints(pr, cfg, mode="compact")
        n_prec = len(pl) - 1
        n_comp = len(cl) - 1
        budget = int(cfg["waypoints"].get("fc_budget", DEFAULT_FC_BUDGET))
        comp_tag = "<=預算" if n_comp <= budget else "仍超過!"
        lines = [
            f"軌跡: {pr.pattern.display_name}    圈數: {pr.laps}",
            f"純飛行工時: {t.duration:.0f} s   (需求 ≥200s, 目標 240~300s)",
            f"3D 路徑長: {t.path_length_3d:.1f} m    最大速度: {t.max_speed:.2f} m/s",
            f"高度範圍 Z: {b['z'][0]:.2f} ~ {b['z'][1]:.2f} m",
            f"AUTO 任務項數 — 高精度: {n_prec}   精簡(上飛控): {n_comp}/{budget} [{comp_tag}]",
        ]
        req_c = pr.trajectory.meta.get("altitude_cycles_requested")
        eff_c = pr.trajectory.meta.get("altitude_cycles_effective")
        if req_c is not None and eff_c != req_c:
            lines.append(f"高度起伏次數: {req_c} → {eff_c} (自動避開與圈數 {pr.laps} 共振, 防止各圈重疊)")
        lines.append("—")
        lines += pr.report.as_lines()
        self.stats.setPlainText("\n".join(lines))
        ok = pr.report.ok
        self.statusBar().showMessage("安全檢查通過" if ok else "安全檢查未通過，請調整參數")

    def export(self, fmt):
        if not self.current_plan:
            self.generate()
        if not self.current_plan:
            return
        cfg = self._cfg()
        key = self.current_plan.key
        os.makedirs(_OUTPUT, exist_ok=True)
        try:
            if fmt == "waypoints":
                from io_export import export_waypoints_dual
                base = os.path.join(_OUTPUT, key + ".waypoints")
                res = export_waypoints_dual(self.current_plan, cfg, base)
                p, c = res["precision"], res["compact"]
                tag = "OK" if c["within_budget"] else "仍超過!"
                msg = (f"已匯出雙通道: 高精度 {p['total_items']} 項 | "
                       f"精簡 {c['total_items']}/{res['budget']} 項 [{tag}]")
            elif fmt == "csv":
                from io_export import export_csv
                path = os.path.join(_OUTPUT, key + ".csv")
                n = export_csv(self.current_plan, cfg, path)
                msg = f"已匯出 {path} ({n} 列)"
            else:  # png
                import viz
                path = os.path.join(_OUTPUT, key + "_preview.png")
                viz.save_png(self.current_plan, cfg, path)
                msg = f"已匯出 {path}"
            self.statusBar().showMessage(msg)
            self.stats.appendPlainText("[OK] " + msg)
        except Exception as e:  # noqa: BLE001
            self.statusBar().showMessage(f"匯出失敗: {e}")
            self.stats.appendPlainText(f"[ERROR] 匯出失敗: {e}")

    def fly(self):
        if not self.current_plan:
            self.generate()
        if not self.current_plan or not self.current_plan.report.ok:
            QtWidgets.QMessageBox.warning(self, "無法飛行", "安全檢查未通過或尚未產生軌跡。")
            return
        cfg = self._cfg()
        box = QtWidgets.QMessageBox(self)
        box.setWindowTitle("GUIDED 飛行")
        box.setText(
            f"連線: {cfg['guided']['connection']}\n"
            f"軌跡: {self.current_plan.pattern.display_name}, "
            f"工時 {self.current_plan.trajectory.duration:.0f}s\n\n"
            "「乾跑」只連線測試不解鎖；「真的起飛」會解鎖並飛行 (請確認場地淨空)。"
        )
        dry = box.addButton("乾跑", QtWidgets.QMessageBox.ButtonRole.AcceptRole)
        real = box.addButton("真的起飛", QtWidgets.QMessageBox.ButtonRole.DestructiveRole)
        box.addButton("取消", QtWidgets.QMessageBox.ButtonRole.RejectRole)
        box.exec()
        clicked = box.clickedButton()
        if clicked not in (dry, real):
            return
        confirm = clicked is real
        self._start_fly(cfg, confirm)

    def _start_fly(self, cfg, confirm):
        self.stats.appendPlainText(f"--- 開始{'飛行' if confirm else '乾跑'} ---")
        self._worker = FlyWorker(self.current_plan, cfg, confirm)
        self._worker.log.connect(lambda m: self.stats.appendPlainText(m))
        self._worker.done.connect(lambda ok: self.statusBar().showMessage(
            "飛行流程結束" if ok else "飛行流程中止"))
        self._worker.start()

    def load_cfg(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "載入設定", _ROOT, "YAML (*.yaml *.yml)")
        if path:
            self.base_cfg = load_config(path)
            # 重建面板
            self.panel.setParent(None)
            self.panel = ParamPanel(self.base_cfg)
            self.panel.setMinimumWidth(330)
            self.panel.setMaximumWidth(380)
            self.centralWidget().layout().addWidget(self.panel)
            self.generate()
            self.statusBar().showMessage(f"已載入 {path}")

    def save_cfg(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "儲存設定", _ROOT, "YAML (*.yaml)")
        if path:
            save_config(self._cfg(), path)
            self.statusBar().showMessage(f"已儲存 {path}")


def launch(argv=None):
    app = QtWidgets.QApplication(sys.argv if argv is None else [sys.argv[0]] + list(argv))
    win = MainWindow()
    win.show()
    sys.exit(app.exec())
