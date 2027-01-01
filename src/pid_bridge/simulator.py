import json
import random


class MockMotorBridge:
    def __init__(self, dt: float = 0.01) -> None:
        self.dt = dt
        self.t_ms = 0
        self.kp = 0.015
        self.ki = 0.045
        self.kd = 0.0004
        self.sp = 0.0
        self.pv = 0.0
        self.integral = 0.0
        self.prev_pv = 0.0
        self.deriv_filt = 0.0
        self.enabled = False

    def send(self, payload: dict) -> None:
        cmd = payload.get("cmd")
        if cmd == "stop":
            self.enabled = False
            self.sp = 0.0
            self.integral = 0.0
            self.deriv_filt = 0.0
        elif cmd == "pid":
            self.kp = float(payload["kp"])
            self.ki = float(payload["ki"])
            self.kd = float(payload["kd"])
        elif cmd == "step":
            self.sp = float(payload["sp"])
            self.enabled = True

    def read_line(self) -> str:
        noisy_pv = self.pv + random.uniform(-0.35, 0.35)
        out = 0.0
        if self.enabled:
            err = self.sp - noisy_pv
            i_limit = 1.0 / max(self.ki, 1e-6)
            self.integral = max(-i_limit, min(i_limit, self.integral + err * self.dt))
            raw_deriv = -(noisy_pv - self.prev_pv) / self.dt
            self.deriv_filt = 0.8 * self.deriv_filt + 0.2 * raw_deriv
            out = max(
                -1.0,
                min(1.0, self.kp * err + self.ki * self.integral + self.kd * self.deriv_filt),
            )
        self.prev_pv = noisy_pv

        max_rpm = 300.0
        tau = 0.25
        self.pv += ((out * max_rpm - self.pv) / tau) * self.dt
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
