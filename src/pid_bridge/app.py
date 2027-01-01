import argparse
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
        self.ser.write((json.dumps(payload) + "\n").encode("utf-8"))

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
