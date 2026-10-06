"""Mock data for the phase-1 HMI prototype. Nothing here talks to ROS, CAN or a driver.

Shapes follow /motor_status (dexmart_msgs/MotorStatusArray + MotorStatus) so a ROS bridge can replace
this module later. Slot facts are read READ-ONLY from config/motors.json; every feedback value is MOCK.
Driver reply texts are copied from the code paths cited next to each one.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

MOTORS_JSON = Path(__file__).resolve().parents[2] / "config" / "motors.json"

LEG_ZH = {"FR": "右前", "FL": "左前", "RR": "右後", "RL": "左後"}
PART_ZH = {"hip": "髖", "thigh": "大腿", "calf": "小腿"}

# (service, joint, success, message, source) -- message is verbatim from the cited code path; the source note
# also states the backend / TX policy / feedback preconditions under which the driver returns exactly this text.
# "motion-capable" = the policy that lets the driver send MIT frames (operator-only, never set by the GUI).
REPLY_SAMPLES = {
    "accepted": ("/motor/set_command", "FR_calf", True,
                 "Command validated and staged for the cyclic scheduler.",
                 "motor_node._set_command; mock backend, or socketcan with a motion-capable TX policy, "
                 "slot Enabled, fresh feedback, inside the limits"),
    "fr_hip": ("/motor/enable", "FR_hip", False, "motor slot is disabled in config",
               "MotorManager.request_enable via MitMotorRuntime.enable_motor; mock backend, or socketcan with a "
               "motion-capable TX policy and a transmit-ready bus; fresh ID 4 feedback; E-stop not latched"),
    "fr_hip_cmd": ("/motor/set_command", "FR_hip", False, "motor slot is disabled in config",
                   "panel_safety.validate_motor_command via MitMotorRuntime.apply_command; mock backend, or "
                   "socketcan with a motion-capable TX policy and a transmit-ready bus; E-stop not latched"),
    "fr_thigh": ("/motor/enable", "FR_thigh", False, "FR_thigh is UNASSIGNED / NOT PRESENT",
                 "MitMotorRuntime._record_by_joint, the first check of enable_motor and apply_command; "
                 "any backend, any TX policy, any feedback state"),
    "fl_thigh": ("/motor/set_command", "FL_thigh", False, "unknown or ambiguous joint_name 'FL_thigh'",
                 "MitMotorRuntime._record_by_joint; any backend, any TX policy"),
    "estop_cmd": ("/motor/set_command", "FR_calf", False, "software E-stop is latched",
                  "panel_safety.validate_motor_command; mock backend, or socketcan with a motion-capable TX "
                  "policy and a transmit-ready bus (other policies return the policy text first)"),
    "estop_enable": ("/motor/enable", "FR_calf", False, "software E-stop is latched",
                     "MitMotorRuntime.enable_motor; any backend and TX policy; needs fresh feedback, because "
                     "the freshness check comes before the E-stop check"),
    "offline_enable": ("/motor/enable", "FR_calf", False, "motor is offline; fresh feedback is required",
                       "MitMotorRuntime._check_fresh_feedback; any backend and TX policy; after the slot and "
                       "discovery checks"),
    "rx_only": ("/motor/set_command", "FR_calf", False, "movement is blocked by RX_ONLY TX policy",
                "MitMotorRuntime.apply_command; socketcan backend with RX_ONLY (checked before freshness)"),
    "fd_only_enable": ("/motor/enable", "FR_calf", False, "motor Enable is blocked by FD_ONLY TX policy",
                       "MitMotorRuntime.enable_motor; socketcan backend with FD_ONLY; fresh feedback from the "
                       "FD-only safe poll; E-stop not latched"),
}


def estop_reply(backend: str, tx_policy: str) -> tuple[str, str, bool, str, str]:
    """/motor/e_stop (stop=true) success text for this backend and policy (motor_node._set_estop)."""
    if backend == "mock":
        text = "Mock software E-stop latched and targets cleared; no physical CAN frame was sent."
    elif tx_policy == "RX_ONLY":
        text = ("Software E-stop latched and targets cleared; RX_ONLY policy blocked all CAN TX, "
                "so no FD disable was sent. Use the physical E-stop if hardware must stop.")
    else:
        text = "Software E-stop latched, targets cleared, best-effort FD disable requested."
    return "/motor/e_stop", "全部", True, text, f"motor_node._set_estop; backend {backend}, TX {tx_policy}"


@dataclass
class Slot:
    slot_index: int
    joint_name: str
    motor_id: int | None
    enabled_in_config: bool
    min_position: float | None
    max_position: float | None
    max_velocity: float | None
    direction: float | None
    zero_offset: float | None
    # MOCK feedback
    online: bool = False
    position: float | None = None     # raw motor position, rad
    feedback_age: float | None = None  # s

    @property
    def calibrated(self) -> bool:
        return self.direction is not None and self.zero_offset is not None


@dataclass
class Snapshot:
    """Everything one frame of the HMI shows. ``source`` is always MOCK in phase 1."""
    slots: dict[str, Slot]
    connected: bool = True
    status_age: float = 0.1            # s since the last /motor_status (GUI-side clock)
    backend: str = "mock"
    tx_policy: str = "RX_ONLY"         # displayed verbatim, never set by the GUI
    estop_latched: bool = False
    imu_rpy_deg: tuple[float, float, float] | None = (1.2, -0.6, 0.0)
    imu_age: float = 0.01
    live: bool = False
    replies: list[tuple[str, str, str, bool, str, str]] = field(default_factory=list)  # (time, *sample)
    source: str = "MOCK"


def urdf_joint(slot_joint: str) -> str:
    return f"{slot_joint}_joint"


def load_slots(path: Path | None = None) -> dict[str, Slot]:
    """Slots keyed by URDF joint name. Slots named 'Joint 11'/'Joint 12' do not match a URDF joint."""
    out = {}
    for s in json.loads((path or MOTORS_JSON).read_text(encoding="utf-8")):
        slot = Slot(s["slot_index"], s["joint_name"], s.get("motor_id"), bool(s.get("enabled_in_config")),
                    s.get("min_position"), s.get("max_position"), s.get("max_velocity"),
                    s.get("direction"), s.get("zero_offset"))
        out[urdf_joint(slot.joint_name)] = slot
    return out


def snapshot(state: str = "normal") -> Snapshot:
    """Named mock states for screenshots: normal, stale, offline, estop, rejected, live, imu_none, loading.

    Each state is internally consistent with the driver code: preview sends nothing, so it has no reply;
    the backend and TX policy shown are the ones under which the driver returns the reply text.
    """
    slots = load_slots()
    for i, slot in enumerate(slots.values()):
        if slot.motor_id is not None:  # MOCK feedback: assigned slots answer; values are invented
            slot.online, slot.feedback_age = True, 0.02
            slot.position = round(-0.40 + 0.11 * i, 3) if slot.joint_name != "FR_calf" else -0.402
    snap = Snapshot(slots=slots)  # preview: no command, no reply
    if state == "stale":  # FD-only safe poll running; ID 3 stopped answering
        snap.backend, snap.tx_policy = "socketcan", "FD_ONLY"
        s = slots["RR_calf_joint"]
        s.online, s.feedback_age = False, 3.2
    elif state == "offline":
        snap.connected, snap.status_age = False, 3.2
        for s in slots.values():
            s.online = False
    elif state == "estop":  # F12 pressed: the E-stop service answered
        snap.estop_latched = True
        snap.replies = [("15:44:51.902", *estop_reply(snap.backend, snap.tx_policy))]
    elif state == "rejected":  # live: the first drag of FR_thigh asks for Enable
        snap.live = True
        snap.replies = [("15:43:17.540", *REPLY_SAMPLES["fr_thigh"])]
    elif state == "live":  # live entry confirmed: Enable for FR_calf is refused by the FD_ONLY driver
        snap.live = True
        snap.backend, snap.tx_policy = "socketcan", "FD_ONLY"
        snap.replies = [("15:45:02.118", *REPLY_SAMPLES["fd_only_enable"])]
    elif state == "imu_none":
        snap.imu_rpy_deg = None
        snap.imu_age = 4.7
    return snap
