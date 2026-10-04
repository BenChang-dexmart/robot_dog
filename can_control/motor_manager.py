"""Twelve-slot motor registry and state routing used by Direct Debug.

This module intentionally has no SocketCAN, python-can, or device imports.
Decoded feedback is routed into model state. Enable, Disable, Apply, and E-stop
state transitions never send CAN frames; the M2 worker owns fixed FD-only TX.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import time
from typing import Callable, Iterable

from .mit_codec import MITFeedback
from .motor_model import (
    ControlMode,
    ERROR_DISPLAY_NAMES,
    MotorCommand,
    MotorConfig,
    MotorModelError,
    MotorState,
    validate_motor_configs,
)
from .panel_safety import PanelSafetyError, validate_motor_command


class MotorManagerError(RuntimeError):
    """A requested mock state transition could not be applied."""


@dataclass
class MotorRecord:
    config: MotorConfig
    state: MotorState
    command: MotorCommand


class MotorManager:
    """In-memory motor registry and state transitions; never sends CAN frames."""

    def __init__(
        self,
        configs: Iterable[MotorConfig],
        *,
        feedback_timeout_s: float = 1.0,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        try:
            normalized = validate_motor_configs(configs)
        except MotorModelError as exc:
            raise MotorManagerError(str(exc)) from exc
        if isinstance(feedback_timeout_s, bool) or not isinstance(feedback_timeout_s, (int, float)):
            raise MotorManagerError("feedback_timeout_s must be a finite positive number")
        if not math.isfinite(float(feedback_timeout_s)) or feedback_timeout_s <= 0:
            raise MotorManagerError("feedback_timeout_s must be a finite positive number")
        self.feedback_timeout_s = float(feedback_timeout_s)
        self._clock = clock
        self.records: dict[int, MotorRecord] = {
            config.slot_index: MotorRecord(config, MotorState(), MotorCommand())
            for config in normalized
        }
        self.discovered_motors: dict[int, MotorState] = {}
        self.estop_latched = False
        self.mock_feedback_count = 0
        self.mock_command_count = 0

    def get_motor(self, slot_index: int) -> MotorRecord:
        try:
            return self.records[slot_index]
        except KeyError as exc:
            raise MotorManagerError(f"unknown slot_index {slot_index}") from exc

    def get_motor_by_id(self, motor_id: int) -> MotorRecord | None:
        return next(
            (record for record in self.records.values() if record.config.motor_id == motor_id),
            None,
        )

    def configure_motor_id(self, slot_index: int, motor_id: int | None) -> None:
        record = self.get_motor(slot_index)
        self.configure_motor_mapping(slot_index, motor_id, record.config.joint_name)

    def configure_motor_mapping(
        self,
        slot_index: int,
        motor_id: int | None,
        joint_name: str,
        *,
        mapping_confirmed: bool = False,
    ) -> None:
        record = self.get_motor(slot_index)
        updated = replace(
            record.config,
            motor_id=motor_id,
            joint_name=joint_name,
            mapping_confirmed=mapping_confirmed,
        )
        configs = [updated if item.config.slot_index == slot_index else item.config for item in self.records.values()]
        try:
            validate_motor_configs(configs)
        except MotorModelError as exc:
            raise MotorManagerError(str(exc)) from exc
        record.config = updated
        discovered = self.discovered_motors.get(motor_id) if motor_id is not None else None
        record.state = replace(discovered) if discovered is not None else MotorState()
        record.command = MotorCommand()
        if motor_id is not None and discovered is not None:
            self.discovered_motors[motor_id] = record.state

    def receive_feedback(
        self,
        feedback: MITFeedback,
        *,
        received_at: float | None = None,
        track_unassigned: bool = False,
    ) -> bool:
        """Route one already-decoded feedback snapshot by supported motor ID."""

        if not isinstance(feedback, MITFeedback):
            raise MotorManagerError("feedback must be a decoded MITFeedback")
        if not isinstance(track_unassigned, bool):
            raise MotorManagerError("track_unassigned must be a boolean")
        record = self.get_motor_by_id(feedback.motor_id)
        if record is None and not track_unassigned:
            return False
        if record is not None and not record.config.runtime_supported:
            return False
        if not 0x01 <= feedback.motor_id <= 0x0F:
            return False
        timestamp = self._clock() if received_at is None else float(received_at)
        if not math.isfinite(timestamp):
            raise MotorManagerError("received_at must be finite")

        if record is None:
            state = self.discovered_motors.setdefault(feedback.motor_id, MotorState())
        else:
            state = record.state
            self.discovered_motors[feedback.motor_id] = state
        previous_position = state.position_rad
        state.online = True
        state.last_feedback_time = timestamp
        state.position_rad = feedback.position
        state.position_delta_rad = (
            None if previous_position is None else feedback.position - previous_position
        )
        state.velocity_rad_s = feedback.velocity
        state.torque_nm = feedback.torque
        state.mos_temp_raw = feedback.mos_temperature_raw
        state.motor_temp_raw = feedback.motor_temperature_raw
        state.feedback_count += 1
        if feedback.error_code != 0:
            state.error_code = feedback.error_code
            state.error_name = ERROR_DISPLAY_NAMES[feedback.error_code]
            state.fault_latched = True
            state.requested_enable = False
            if record is not None:
                record.command = MotorCommand()
        elif not state.fault_latched:
            state.error_code = 0
            state.error_name = ERROR_DISPLAY_NAMES[0]
        self.mock_feedback_count += 1
        return True

    def mark_stale_motors(self, *, now: float | None = None) -> None:
        timestamp = self._clock() if now is None else float(now)
        for record in self.records.values():
            last = record.state.last_feedback_time
            if last is None or timestamp - last > self.feedback_timeout_s:
                if record.state.online or record.state.requested_enable:
                    record.state.online = False
                    record.state.requested_enable = False
                    record.command = MotorCommand()
        for state in self.discovered_motors.values():
            last = state.last_feedback_time
            if last is None or timestamp - last > self.feedback_timeout_s:
                state.online = False

    def mark_all_offline(self) -> None:
        """Clear live/command state after an explicit transport disconnect."""
        for record in self.records.values():
            record.state.online = False
            record.state.requested_enable = False
            record.command = MotorCommand()
        for state in self.discovered_motors.values():
            state.online = False

    def select_mode(self, slot_index: int, mode: ControlMode) -> MotorCommand:
        record = self.get_motor(slot_index)
        if not isinstance(mode, ControlMode):
            raise MotorManagerError("mode must be a ControlMode")
        if mode is ControlMode.DISABLED:
            record.command = MotorCommand()
            return record.command
        self._require_online_supported(record)
        if record.state.fault_latched or self.estop_latched:
            raise MotorManagerError("fault or software E-stop is latched")
        position = record.state.position_rad
        if position is None:
            raise MotorManagerError("current position feedback is required to select a mode")
        kd = 1.0 if mode is ControlMode.VELOCITY and record.config.max_kd is not None and record.config.max_kd >= 1.0 else 0.0
        record.command = MotorCommand(
            mode=mode,
            position=position,
            velocity=0.0,
            kp=0.0,
            kd=kd,
            torque_ff=0.0,
        )
        return record.command

    def use_current_position(self, slot_index: int) -> float:
        record = self.get_motor(slot_index)
        self._require_online_supported(record)
        if record.state.position_rad is None:
            raise MotorManagerError("current position feedback is unavailable")
        record.command = replace(record.command, position=record.state.position_rad)
        return record.state.position_rad

    def request_enable(self, slot_index: int) -> None:
        record = self.get_motor(slot_index)
        self._require_online_supported(record)
        if not record.config.enabled_in_config:
            raise MotorManagerError("motor slot is disabled in config")
        if not record.config.mapping_confirmed:
            raise MotorManagerError("mapping_confirmed is false")
        missing = [name for name in ("min_position", "max_position", "max_velocity", "max_torque", "max_kp", "max_kd")
                   if getattr(record.config, name) is None]
        if missing:
            raise MotorManagerError(f"safety limits not configured: {', '.join(missing)}")
        if record.config.mit_limits is None:
            raise MotorManagerError("MIT ranges (07-23/24/25) have not been configured")
        if record.state.fault_latched or record.state.error_code != 0:
            raise MotorManagerError("motor fault is latched")
        if self.estop_latched:
            raise MotorManagerError("software E-stop is latched")
        record.state.requested_enable = True

    def request_disable(self, slot_index: int) -> None:
        record = self.get_motor(slot_index)
        record.state.requested_enable = False
        record.command = MotorCommand()

    def apply_command(self, slot_index: int, command: MotorCommand) -> None:
        record = self.get_motor(slot_index)
        try:
            validate_motor_command(
                record.config,
                command,
                record.state,
                estop_latched=self.estop_latched,
                feedback_timeout_s=self.feedback_timeout_s,
                now=self._clock(),
            )
        except PanelSafetyError as exc:
            raise MotorManagerError(str(exc)) from exc
        record.command = command
        self.mock_command_count += 1

    def inject_mock_error(self, motor_id: int, error_code: int) -> None:
        if isinstance(error_code, bool) or not isinstance(error_code, int) or not 0 <= error_code <= 0xF:
            raise MotorManagerError("error_code must be a 4-bit integer")
        record = self.get_motor_by_id(motor_id)
        if record is None or not record.config.runtime_supported:
            raise MotorManagerError(f"no supported configured motor_id 0x{motor_id:X}")
        state = record.state
        feedback = MITFeedback(
            motor_id=motor_id,
            error_code=error_code,
            p=state.position_rad if state.position_rad is not None else 0.0,
            v=state.velocity_rad_s if state.velocity_rad_s is not None else 0.0,
            t=state.torque_nm if state.torque_nm is not None else 0.0,
            mos_temperature_raw=state.mos_temp_raw if state.mos_temp_raw is not None else 0,
            motor_temperature_raw=state.motor_temp_raw if state.motor_temp_raw is not None else 0,
            p_raw=0,
            v_raw=0,
            t_raw=0,
        )
        self.receive_feedback(feedback)

    def emergency_stop(self) -> None:
        self.estop_latched = True
        for record in self.records.values():
            record.state.requested_enable = False
            record.command = MotorCommand()

    def reset_estop(self) -> None:
        self.estop_latched = False

    def _require_online_supported(self, record: MotorRecord) -> None:
        if record.config.motor_id is None:
            raise MotorManagerError("motor_id is not configured")
        if not record.config.runtime_supported:
            raise MotorManagerError("SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK")
        if not record.state.online or record.state.last_feedback_time is None:
            raise MotorManagerError("motor is offline")
        if self._clock() - record.state.last_feedback_time > self.feedback_timeout_s:
            record.state.online = False
            record.state.requested_enable = False
            record.command = MotorCommand()
            raise MotorManagerError("motor feedback is stale")


class MockFeedbackGenerator:
    """Deterministic status source; it does not model joint physics or CAN."""

    def __init__(self, manager: MotorManager) -> None:
        self.manager = manager
        self.tick_count = 0

    def step(self) -> None:
        self.tick_count += 1
        self.manager.mark_stale_motors(now=self.manager._clock())
        record = self.manager.get_motor_by_id(6)
        if record is None or not record.config.runtime_supported or not record.config.enabled_in_config:
            return
        sequence = (-1.0, -0.9, -0.8)
        position = sequence[(self.tick_count - 1) // 25 % len(sequence)]
        current = record.state
        feedback = MITFeedback(
            motor_id=6,
            error_code=current.error_code if current.fault_latched else 0,
            p=position,
            v=1.0,
            t=0.03,
            mos_temperature_raw=40,
            motor_temperature_raw=34,
            p_raw=0,
            v_raw=0,
            t_raw=0,
        )
        self.manager.receive_feedback(feedback)
