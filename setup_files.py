from pathlib import Path

files = {
    "pyproject.toml": """[build-system]
requires = ["setuptools>=68"]
build-backend = "setuptools.build_meta"

[project]
name = "pid-live-bridge"
version = "0.1.0"
description = "Live serial telemetry and PID tuning bridge for ESP32/STM32 and Python"
readme = "README.md"
license = {text = "MIT"}
requires-python = ">=3.10"
dependencies = ["pyserial>=3.5", "pyqtgraph>=0.13", "PyQt6>=6.5"]

[project.scripts]
pid-bridge = "pid_bridge.app:main"

[tool.setuptools.packages.find]
where = ["src"]
""",
    "src/pid_bridge/__init__.py": "",
    "src/pid_bridge/simulator.py": """import json
import random


class MockMotorBridge:
    def __init__(self, dt: float = 0.01) -> None:
        self.dt = dt
        self.t_ms = 0
        self.kp = 0.012
        self.ki = 0.045
        self.kd = 0.0005
        self.sp = 0.0
        self.pv = 0.0
        self.integral = 0.0
        self.prev_err = 0.0
        self.enabled = False

    def send(self, payload: dict) -> None:
        cmd = payload.get("cmd")
        if cmd == "stop":
            self.enabled = False
            self.integral = 0.0
        elif cmd == "pid":
            self.kp = float(payload["kp"])
            self.ki = float(payload["ki"])
            self.kd = float(payload["kd"])
        elif cmd == "step":
            self.sp = float(payload["sp"])
            self.enabled = True

    def read_line(self) -> str:
        out = 0.0
        if self.enabled:
            err = self.sp - self.pv
            self.integral = max(-1.0, min(1.0, self.integral + err * self.dt))
            deriv = (err - self.prev_err) / self.dt
            self.prev_err = err
            out = max(-1.0, min(1.0, self.kp * err + self.ki * self.integral + self.kd * deriv))

        max_rpm = 300.0
        tau = 0.25
        self.pv += ((out * max_rpm - self.pv) / tau) * self.dt
        noisy_pv = self.pv + random.uniform(-0.35, 0.35)
        self.t_ms += int(self.dt * 1000)

        return json.dumps({
            "t": self.t_ms,
            "sp": round(self.sp, 2),
            "pv": round(noisy_pv, 2),
            "out": round(out, 3),
            "kp": round(self.kp, 4),
            "ki": round(self.ki, 4),
            "kd": round(self.kd, 5),
        })
""",
    "src/pid_bridge/app.py": """import argparse
import json
from collections import deque

import pyqtgraph as pg
import serial
from PyQt6 import QtCore, QtWidgets

from pid_bridge.simulator import MockMotorBridge


class SerialBridge:
    def __init__(self, port: str, baud: int) -> None:
        self.ser = serial.Serial(port, baud, timeout=0.05)

    def send(self, payload: dict) -> None:
        self.ser.write((json.dumps(payload) + "\\n").encode("utf-8"))

    def read_line(self) -> str:
        return self.ser.readline().decode("utf-8", errors="ignore").strip()


class TunerWindow(QtWidgets.QWidget):
    def __init__(self, bridge) -> None:
        super().__init__()
        self.bridge = bridge
        self.setWindowTitle("PID Live Bridge")
        self.resize(900, 560)

        self.t_buf = deque(maxlen=500)
        self.sp_buf = deque(maxlen=500)
        self.pv_buf = deque(maxlen=500)

        layout = QtWidgets.QVBoxLayout(self)
        self.plot = pg.PlotWidget(title="Step Response (RPM)")
        self.plot.addLegend()
        self.plot.setLabel("left", "Speed", units="RPM")
        self.plot.setLabel("bottom", "Time", units="s")
        self.sp_curve = self.plot.plot(
            name="Setpoint",
            pen=pg.mkPen("#f59e0b", width=2, style=QtCore.Qt.PenStyle.DashLine),
        )
        self.pv_curve = self.plot.plot(name="Measured", pen=pg.mkPen("#38bdf8", width=2))
        layout.addWidget(self.plot)

        controls = QtWidgets.QHBoxLayout()
        self.kp_box = self._make_spin("Kp", 0.012, 0.001, 4)
        self.ki_box = self._make_spin("Ki", 0.045, 0.005, 4)
        self.kd_box = self._make_spin("Kd", 0.0005, 0.0001, 5)
        self.sp_box = self._make_spin("Target RPM", 180.0, 10.0, 1, maximum=10000.0)

        for label, box in [
            ("Kp", self.kp_box),
            ("Ki", self.ki_box),
            ("Kd", self.kd_box),
            ("Target", self.sp_box),
        ]:
            controls.addWidget(QtWidgets.QLabel(label))
            controls.addWidget(box)

        apply_btn = QtWidgets.QPushButton("Apply PID")
        step_btn = QtWidgets.QPushButton("Trigger Step")
        stop_btn = QtWidgets.QPushButton("Stop")
        apply_btn.clicked.connect(self.send_pid)
        step_btn.clicked.connect(self.trigger_step)
        stop_btn.clicked.connect(lambda: self.bridge.send({"cmd": "stop"}))

        controls.addWidget(apply_btn)
        controls.addWidget(step_btn)
        controls.addWidget(stop_btn)
        layout.addLayout(controls)

        self.metrics = QtWidgets.QLabel("Overshoot: -- %")
        layout.addWidget(self.metrics)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(10)

    def _make_spin(self, name: str, val: float, step: float, decimals: int, maximum: float = 100.0):
        box = QtWidgets.QDoubleSpinBox()
        box.setObjectName(name)
        box.setDecimals(decimals)
        box.setRange(0.0, maximum)
        box.setSingleStep(step)
        box.setValue(val)
        return box

    def send_pid(self) -> None:
        self.bridge.send({
            "cmd": "pid",
            "kp": self.kp_box.value(),
            "ki": self.ki_box.value(),
            "kd": self.kd_box.value(),
        })

    def trigger_step(self) -> None:
        self.t_buf.clear()
        self.sp_buf.clear()
        self.pv_buf.clear()
        self.send_pid()
        self.bridge.send({"cmd": "step", "sp": self.sp_box.value()})

    def tick(self) -> None:
        line = self.bridge.read_line()
        if not line:
            return
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            return

        self.t_buf.append(msg["t"] / 1000.0)
        self.sp_buf.append(msg["sp"])
        self.pv_buf.append(msg["pv"])
        self.sp_curve.setData(self.t_buf, self.sp_buf)
        self.pv_curve.setData(self.t_buf, self.pv_buf)

        sp = msg["sp"]
        if sp > 0 and self.pv_buf:
            overshoot = max(0.0, (max(self.pv_buf) - sp) / sp * 100.0)
            self.metrics.setText(f"Overshoot: {overshoot:.1f}%   |   Current PV: {msg['pv']:.1f} RPM")


def main() -> None:
    parser = argparse.ArgumentParser(description="Live PID tuning bridge")
    parser.add_argument("--mock", action="store_true", help="Run with built-in DC motor simulator")
    parser.add_argument("--port", type=str, help="Serial port (e.g. COM3 or /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate")
    args = parser.parse_args()

    if not args.mock and not args.port:
        parser.error("Specify either --mock or --port")

    bridge = MockMotorBridge() if args.mock else SerialBridge(args.port, args.baud)
    app = QtWidgets.QApplication([])
    win = TunerWindow(bridge)
    win.show()
    app.exec()


if __name__ == "__main__":
    main()
""",
    "tests/test_simulator.py": """import json
from pid_bridge.simulator import MockMotorBridge


def test_step_converges_near_setpoint() -> None:
    sim = MockMotorBridge(dt=0.01)
    sim.send({"cmd": "step", "sp": 150.0})
    last = {}
    for _ in range(400):
        last = json.loads(sim.read_line())
    assert abs(last["pv"] - 150.0) < 5.0
""",
}

for rel, content in files.items():
    p = Path(rel)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(content, encoding="utf-8")
print("OK - toate fisierele au fost scrise")

