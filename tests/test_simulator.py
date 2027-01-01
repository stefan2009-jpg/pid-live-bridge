import json
from pid_bridge.simulator import MockMotorBridge


def test_step_converges_near_setpoint() -> None:
    sim = MockMotorBridge(dt=0.01)
    sim.send({"cmd": "step", "sp": 150.0})
    last = {}
    for _ in range(400):
        last = json.loads(sim.read_line())
    assert abs(last["pv"] - 150.0) < 5.0
