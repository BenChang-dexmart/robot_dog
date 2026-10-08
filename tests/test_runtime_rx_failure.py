"""Offline test: a CAN receive failure must stop enabled motors, not leave them stranded.

Fake transport, simulated clock; no SocketCAN and no hardware. Motor id/joint here are
test fixtures, not hardware facts.
"""

from __future__ import annotations

import types

from can_control.motor_model import ControlMode, MotorCommand, MotorConfig, default_motor_configs
from can_control.ros2.motor_runtime import MitMotorRuntime

FD = bytes.fromhex("FF FF FF FF FF FF FF FD")


def _frame(motor_id: int):
    return types.SimpleNamespace(
        arbitration_id=0x10 + motor_id, data=bytes([motor_id, 0x80, 0x00, 0x7F, 0xF7, 0xFF, 0x00, 0x00]),
        is_extended_id=False, is_remote_frame=False, is_error_frame=False, is_fd=False,
    )


class BrokenRxTransport:
    def __init__(self) -> None:
        self.sent: list[tuple[int, bytes]] = []

    def send(self, arbitration_id: int, payload: bytes) -> None:
        self.sent.append((arbitration_id, bytes(payload)))

    def receive(self, timeout: float | None = 0.0):
        raise OSError("network is down")

    def close(self) -> None:
        pass


def _runtime(clock):
    config = MotorConfig(
        slot_index=6, joint_name="FR_calf", motor_id=6, min_position=-1.0, max_position=0.3,
        max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
        mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0,
    )
    configs = [config if c.slot_index == 6 else c for c in default_motor_configs()]
    runtime = MitMotorRuntime(configs, backend="socketcan", interface="can0", tx_policy="MOTION", clock=clock)
    transport = BrokenRxTransport()
    runtime._transport = transport
    runtime._transmit_ready = True
    runtime._fd_ready = True
    runtime._bus_healthy = True
    return runtime, transport


def test_rx_transport_failure_disables_enabled_motors_and_marks_bus_unhealthy():
    now = [100.0]
    runtime, transport = _runtime(lambda: now[0])
    runtime.receive_frame(_frame(6), received_at=now[0])
    runtime.enable_motor("FR_calf")
    runtime.apply_command("FR_calf", MotorCommand(mode=ControlMode.POSITION, position=0.1, velocity=0.0,
                                                  kp=10.0, kd=1.0, torque_ff=0.0))
    transport.sent.clear()

    runtime._running.set()
    runtime._rx_loop()  # the first receive() raises

    record = next(r for r in runtime.snapshots() if r.config.joint_name == "FR_calf")
    assert record.state.requested_enable is False
    assert record.command.mode is ControlMode.DISABLED
    assert (6, FD) in transport.sent  # best-effort Exit Motor Mode was attempted
    assert runtime.bus_healthy is False
    assert runtime.metrics().bus_state == "RX ERROR"
    assert runtime.metrics().transport_errors >= 1


def test_rx_failure_does_not_transmit_anything_under_rx_only_policy():
    now = [100.0]
    runtime, transport = _runtime(lambda: now[0])
    runtime.tx_policy = "RX_ONLY"
    runtime._running.set()
    runtime._rx_loop()
    assert transport.sent == []
    assert runtime.bus_healthy is False


# ------------------------------------------------------------------ multi-bus policy
def _multibus(policy: str):
    from can_control.ros2.multibus_runtime import MultiBusMotorRuntime

    def cfg(slot, joint, motor_id, bus):
        return MotorConfig(
            slot_index=slot, joint_name=joint, motor_id=motor_id, min_position=-1.0, max_position=0.3,
            max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
            mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0, bus=bus,
        )

    by_slot = {6: cfg(6, "FR_calf", 6, "front"), 3: cfg(3, "RR_calf", 3, "rear")}
    configs = [by_slot.get(c.slot_index, c) for c in default_motor_configs()]
    now = [100.0]
    rt = MultiBusMotorRuntime(configs, buses={"front": "can0", "rear": "can1"}, backend="socketcan",
                              tx_policy="MOTION", bus_fault_policy=policy, clock=lambda: now[0])
    transports = {}
    for name, runtime in rt.buses.items():
        transports[name] = BrokenRxTransport()
        runtime._transport = transports[name]
        runtime._transmit_ready = True
        runtime._fd_ready = True
        runtime._bus_healthy = True
    rt.buses["front"].receive_frame(_frame(6), received_at=now[0])
    rt.buses["rear"].receive_frame(_frame(3), received_at=now[0])
    rt.enable_motor("FR_calf")
    rt.enable_motor("RR_calf")
    return rt, transports


def _requested(rt, joint):
    return next(r for r in rt.snapshots() if r.config.joint_name == joint).state.requested_enable


def test_all_stop_policy_stops_every_bus_when_one_rx_thread_fails():
    rt, _ = _multibus("all_stop")
    rt.buses["front"]._running.set()
    rt.buses["front"]._rx_loop()  # front bus receive fails
    assert _requested(rt, "FR_calf") is False
    assert _requested(rt, "RR_calf") is False
    assert rt.manager.estop_latched


def test_isolate_policy_leaves_the_healthy_bus_running_after_an_rx_failure():
    rt, _ = _multibus("isolate")
    rt.buses["front"]._running.set()
    rt.buses["front"]._rx_loop()
    assert _requested(rt, "FR_calf") is False
    assert _requested(rt, "RR_calf") is True


def test_interface_health_poll_cannot_revive_a_bus_whose_rx_thread_died():
    now = [100.0]
    runtime, _ = _runtime(lambda: now[0])
    runtime._running.set()
    runtime._rx_loop()
    ready = runtime.set_bus_health(operstate="UP", bitrate=1_000_000, expected_bitrate=1_000_000,
                                   can_state="ERROR-ACTIVE", listen_only=False)
    assert ready is False
    assert runtime.bus_healthy is False
    assert runtime.metrics().bus_state == "RX ERROR"
    assert runtime.metrics().transmit_ready is False
