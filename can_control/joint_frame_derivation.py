"""Offline derivation of a PROPOSED joint frame (direction, zero) for all 12 slots.

Nothing here touches CAN, ROS or ``config/motors.json``. It turns the few
bench measurements that exist (rear-right ID 1/2/3, rear-left ID 7/8/9, and
ID 3 vs ID 6 calf directions) into a proposal file, using explicit rules, and
outputs ``UNKNOWN_NEEDS_BENCH`` wherever the inputs do not support a value.
It never guesses a sign.

Joint frame (see ``MotorConfig``): ``q = direction * (p - zero_offset)`` with
``p`` the raw MIT position in rad. Calf convention used here: ``q > 0`` is
extend (the leg straightens). Hip/thigh conventions are not defined yet, so
their absolute ``direction`` stays null until the operator supplies it
(``known_directions``); only relations between joints are derived.

Status vocabulary (matches the project's evidence vocabulary):
- ``MEASURED_PROVISIONAL``: zero from the operator's visual-zero scan (not calibrated).
- ``DERIVED_UNVERIFIED``: computed by a stated rule from measured inputs.
- ``UNKNOWN_NEEDS_BENCH``: not derivable; ``needs_bench`` says what to measure.

Every proposal is UNVERIFIED until an FD-only hand scan on the bench confirms
sign and zero (motors not energised) and the operator promotes it.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
from typing import Any

CODE_SPAN = 65535

# --- Inputs, each with its source (docs/evidence/, 2026-09-29; manual bench, not ROS 2) -------------
# Motors that answered the 2026-09-29 FD scan; 5/11/12 did not and the operator says fewer than 12
# motors exist (docs/HANDOFF.md, 2026-09-29/30).
PRESENT_MOTOR_IDS = frozenset({1, 2, 3, 4, 6, 7, 8, 9, 10})
JOINT_BY_ID = {
    1: "RR_hip", 2: "RR_thigh", 3: "RR_calf", 4: "FR_hip", 5: "FR_thigh", 6: "FR_calf",
    7: "RL_hip", 8: "RL_thigh", 9: "RL_calf", 10: "FL_hip", 11: "FL_thigh", 12: "FL_calf",
}
# Drive range +-p_max (rad). ID 6: preflight (07-23=32) and A_HMI export 2026-09-30. IDs 2/3/8/9: A_HMI
# exports 2026-09-30 (docs/evidence/2026-09-30_A_HMI_param_comparison.md): thigh 2/8 have 07-23=0
# (protocol default 12.5), calf 3/9 have 07-23=32 (3.2). Hips (1/7/4/10) were never read (A_HMI UART is
# inaccessible): ID 1 estimate, ID 7 assumed default, 4 and 10 unknown.
P_MAX = {1: (12.5, "ESTIMATE"), 2: (12.5, "A_HMI_2026-09-30"), 3: (3.2, "A_HMI_2026-09-30"),
         6: (3.2, "PREFLIGHT"), 7: (12.5, "ASSUMED_DEFAULT"), 8: (12.5, "A_HMI_2026-09-30"),
         9: (3.2, "A_HMI_2026-09-30")}
# Bases that come from a read of the drive's own 07-23 (not an estimate or assumption).
READ_BASES = frozenset({"PREFLIGHT", "A_HMI_2026-09-30"})
# ID 3 calf: 46400 = extended end, 33283 = folded end (operator-stated mechanical limits, 1523 samples).
ID3_EXTENDED_END_CODE = 46400
# ID 6 calf: hand-scan raw p envelope, extended end = low p (p increases = flex), inner envelope
# common to 5 scans (2026-09-29_id6_bench_joint_limits.md section 2).
ID6_EXTENDED_END_RAD = -1.0627
# Direction of p relative to the leg motion: ID 3 p+ = extend (oral), ID 6 p+ = flex (manual scan).
CALF_DIRECTION_FACTS = {3: ("extend", "ORAL_OPERATOR"), 6: ("flex", "MANUAL_SCAN")}
# Visual-zero codes that must agree with the mirror hypothesis code_L = 65535 - code_R.
MIRROR_AGREE_TOLERANCE_CODES = 100


def code_to_rad(code: float, p_max: float) -> float:
    return (code / CODE_SPAN * 2 - 1) * p_max


def rad_to_code(p: float, p_max: float) -> int:
    return round((p / p_max + 1) / 2 * CODE_SPAN)


def mirror_code(code: int) -> int:
    return CODE_SPAN - code


@dataclass
class JointProposal:
    slot: int
    joint_name: str
    motor_id: int
    motor_present: bool
    status: str
    confidence: str
    direction: int | None = None
    zero_code: int | None = None
    zero_offset_rad: float | None = None
    p_max_rad: float | None = None
    p_max_basis: str | None = None
    basis: list[str] = field(default_factory=list)
    needs_bench: list[str] = field(default_factory=list)
    candidates: list[dict[str, Any]] = field(default_factory=list)


def _with_zero(p: JointProposal, code: int | None) -> None:
    p.zero_code = code
    if code is not None and p.p_max_rad is not None:
        p.zero_offset_rad = round(code_to_rad(code, p.p_max_rad), 4)


def derive(zero_codes: dict[int, int], known_directions: dict[int, int] | None = None) -> list[JointProposal]:
    """Return one proposal per slot (1..12). ``zero_codes`` are the operator's visual-zero codes."""

    known = dict(known_directions or {})
    for motor_id, direction in known.items():
        if type(motor_id) is not int or motor_id not in JOINT_BY_ID:
            raise ValueError(f"known_directions: motor ID {motor_id!r} is not one of 1..12")
        if type(direction) is not int or direction not in (-1, 1):
            raise ValueError(f"known_directions: direction for ID {motor_id} must be -1 or 1, got {direction!r}")
    proposals = {i: JointProposal(slot=i, joint_name=JOINT_BY_ID[i], motor_id=i,
                                  motor_present=i in PRESENT_MOTOR_IDS, status="UNKNOWN_NEEDS_BENCH",
                                  confidence="NONE") for i in JOINT_BY_ID}
    for i, prop in proposals.items():
        if i in P_MAX:
            prop.p_max_rad, prop.p_max_basis = P_MAX[i]
        if i in known:
            prop.direction = known[i]
            prop.basis.append(f"direction {known[i]:+d} supplied by operator (bench)")

    # 1. Rear legs: the visual-zero codes are direct (provisional) measurements.
    for i in (1, 2, 3, 7, 8):
        if i in zero_codes:
            prop = proposals[i]
            _with_zero(prop, zero_codes[i])
            prop.status, prop.confidence = "MEASURED_PROVISIONAL", "LOW"
            prop.basis.append("zero = operator visual-zero scan (not calibrated, eyeballed to a few degrees)")
            if prop.p_max_basis not in READ_BASES:
                prop.basis.append(f"p_max {prop.p_max_rad} rad is {prop.p_max_basis}; 07-23 not read, so zero_offset_rad is not final")

    # 2. Calf directions (measured) and the front calf zero (rule R1).
    # Convention: q > 0 is extend. ID 3: p+ = extend -> +1. ID 6: p+ = flex -> -1.
    for calf, sign, why in ((3, 1, "p increases = extend (oral, operator)"), (6, -1, "p increases = flex (manual scan, ID 6)")):
        if proposals[calf].direction is None:  # a bench-supplied direction wins over the stated fact
            proposals[calf].direction = sign
            proposals[calf].basis.append(f"direction {sign:+d}: {why} with q>0 = extend")
    if 3 in zero_codes:
        codes_to_extended_end = ID3_EXTENDED_END_CODE - zero_codes[3]
        delta_rad = codes_to_extended_end * 2 * proposals[6].p_max_rad / CODE_SPAN  # type: ignore[operator]
        zero6 = ID6_EXTENDED_END_RAD + delta_rad  # front calf zero = same offset from its extended end
        p6 = proposals[6]
        p6.zero_offset_rad = round(zero6, 4)
        p6.zero_code = rad_to_code(zero6, p6.p_max_rad)  # type: ignore[arg-type]
        p6.status, p6.confidence = "DERIVED_UNVERIFIED", "LOW"
        p6.basis.append(
            f"R1: rear calf zero sits {codes_to_extended_end} codes ({delta_rad:.4f} rad at ID 6 scale) "
            f"from its extended end; assume the front calf has the same mechanics and put its zero the same "
            f"distance from its extended end p={ID6_EXTENDED_END_RAD}"
        )
        p6.basis.append("caveat: ID 6 travel (79.1 deg) is ~5.7 deg larger than ID 3 (73.4 deg); mechanics may differ")
        p6.needs_bench.append("Set the leg to the visual zero pose, FD-only scan: compare the code with zero_code")

    # 3. Left/right relation from the rear legs (rule R2): code_L ~= 65535 - code_R when the visual-zero
    #    pose is left/right symmetric and the drive signs are mirrored.
    relation: dict[str, dict[str, Any]] = {}
    for right, left, kind in ((1, 7, "hip"), (2, 8, "thigh"), (3, 9, "calf")):
        if right in zero_codes and left in zero_codes:
            predicted, observed = mirror_code(zero_codes[right]), zero_codes[left]
            diff = observed - predicted
            centered = abs(zero_codes[right] - CODE_SPAN / 2) < 600 and abs(zero_codes[left] - CODE_SPAN / 2) < 600
            if right == 3:
                verdict = "REJECTED_INCIDENT"  # ID 9 reference changed after the over-rotation incident
            elif centered:
                verdict = "INCONCLUSIVE_NEAR_CENTER"
            else:
                verdict = "SUPPORTED" if abs(diff) <= MIRROR_AGREE_TOLERANCE_CODES else "REJECTED"
            relation[kind] = {"right": right, "left": left, "predicted_left_code": predicted,
                              "observed_left_code": observed, "diff_codes": diff, "verdict": verdict}

    for kind, info in relation.items():
        left = proposals[info["left"]]
        right = proposals[info["right"]]
        text = (f"R2 mirror check {kind}: predicted code {info['predicted_left_code']}, observed "
                f"{info['observed_left_code']} (diff {info['diff_codes']:+d} codes) -> {info['verdict']}")
        left.basis.append(text)
        if info["verdict"] == "SUPPORTED":
            # raw sign of the left joint is opposite to the right joint for the same joint motion
            if right.direction is not None:
                left.direction = -right.direction
                left.basis.append(f"direction {left.direction:+d} = opposite of ID {right.motor_id} (R2)")
            else:
                left.needs_bench.append(
                    f"direction: opposite of ID {right.motor_id} by R2; supply ID {right.motor_id}'s direction to fix it")

    # 4. ID 9 (RL_calf): the observed code is not a usable zero after the incident. Mirror value is a hypothesis only.
    p9 = proposals[9]
    p9.status, p9.confidence = "UNKNOWN_NEEDS_BENCH", "NONE"
    if 3 in zero_codes:
        p9.candidates.append({"zero_code": mirror_code(zero_codes[3]), "basis": "mirror of ID 3 (R2), UNVERIFIED; "
                              "the calf mirror check was rejected by the incident-affected observation"})
    p9.needs_bench += [
        "after the leg is repaired: hand-scan the range and confirm direction and zero (observed code 62921 is unusable)",
    ]

    # 5. Front hip/thigh: no front/back relation measured for these joint types.
    for front, rear, kind in ((4, 1, "hip"), (5, 2, "thigh")):
        prop = proposals[front]
        if rear in zero_codes:
            prop.candidates += [
                {"zero_code": zero_codes[rear], "basis": f"same code as RR_{kind} (front and rear mounted alike)"},
                {"zero_code": mirror_code(zero_codes[rear]),
                 "basis": f"mirrored vs RR_{kind} (front mounted reversed, as the calf pair suggests)"},
            ]
        prop.needs_bench += [
            f"visual-zero FD-only scan of ID {front} (no zero code recorded yet)",
            f"hand-move ID {front} in the same convention as ID {rear}; record which way p moves",
        ]
    for left, front_right, kind in ((10, 4, "hip"), (11, 5, "thigh"), (12, 6, "calf")):
        prop = proposals[left]
        prop.needs_bench.append(f"needs FR_{kind} (ID {front_right}) first; then apply the left/right relation of the rear legs")
        if kind == "calf" and proposals[6].zero_code is not None:
            prop.candidates.append({"zero_code": mirror_code(proposals[6].zero_code),
                                    "basis": "mirror of derived ID 6 (R1 then R2), two unverified steps"})
    for i in (5, 11, 12):
        proposals[i].needs_bench.insert(0, "motor not present (no reply on 2026-09-29; operator has fewer than 12 motors)")

    for i in (1, 2, 7, 8):
        prop = proposals[i]
        if prop.direction is None:
            prop.needs_bench.append(
                f"direction: hand-move ID {i} in the chosen joint convention (define q>0), record which way p moves")
    return [proposals[i] for i in sorted(proposals)]


def standing_blockers(proposals: list[JointProposal]) -> list[str]:
    """Why the proposal cannot yet be used to stand up (empty list = nothing blocks it in the data)."""

    blockers = []
    for prop in proposals:
        if not prop.motor_present:
            blockers.append(f"{prop.joint_name} (ID {prop.motor_id}): motor not present")
            continue
        if prop.direction is None:
            blockers.append(f"{prop.joint_name}: direction unknown")
        if prop.zero_offset_rad is None:
            blockers.append(f"{prop.joint_name}: zero_offset_rad unknown")
        if prop.status != "MEASURED_PROVISIONAL" and prop.confidence in ("NONE",):
            blockers.append(f"{prop.joint_name}: {prop.status}")
    return blockers


def build_document(proposals: list[JointProposal], zero_source: str) -> dict[str, Any]:
    return {
        "generated_by": "can_control.joint_frame_derivation (offline; no CAN, no ROS)",
        "category": "DERIVED from manual bench evidence; NOT hardware verified",
        "not_written_to": "config/motors.json (enabled_in_config is the real enable gate)",
        "zero_source": zero_source,
        "convention": "q = direction*(p - zero_offset_rad); calf q>0 = extend; hip/thigh convention undefined",
        "how_to_promote": (
            "For each joint: FD-only hand scan (motors not energised) to confirm sign and zero, then the "
            "operator copies direction/zero_offset_rad into config/motors.json by hand; mapping_confirmed and "
            "enabled_in_config stay separate decisions."
        ),
        "standing_blockers": standing_blockers(proposals),
        "joints": [asdict(p) for p in proposals],
    }


def load_zero_codes(path: str | Path) -> dict[int, int]:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return {int(m["motor_id"]): int(m["provisional_zero_code"]) for m in data["motors"]}


def main(argv: list[str] | None = None) -> int:
    import argparse

    root = Path(__file__).resolve().parents[1]
    default_zero = root / "docs/evidence/2026-09-29_id123_bench_logs/provisional_zero_codes_2026-09-29.json"
    parser = argparse.ArgumentParser(description="Derive a proposed joint frame (offline; writes only the output file)")
    parser.add_argument("--zero-codes", type=Path, default=default_zero)
    parser.add_argument("--directions", type=Path, help='JSON {"2": 1, "1": -1}: bench-measured directions, by motor ID')
    parser.add_argument("--out", type=Path, default=root / "config/motors.derived_proposal.json")
    args = parser.parse_args(argv)
    directions = None
    if args.directions:
        raw = json.loads(args.directions.read_text())
        if not isinstance(raw, dict):
            raise ValueError("--directions must be a JSON object {motor_id: direction}")
        directions = {int(k): v for k, v in raw.items()}  # derive() validates ids and the -1/1 values
    proposals = derive(load_zero_codes(args.zero_codes), directions)
    document = build_document(proposals, str(args.zero_codes))
    args.out.write_text(json.dumps(document, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"wrote {args.out}; standing blockers: {len(document['standing_blockers'])}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
