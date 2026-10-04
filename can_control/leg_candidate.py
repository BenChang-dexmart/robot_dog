"""Offline: turn a bench calibration session into a CANDIDATE motor config for one leg.

Reads ``config/motors.json`` (never writes it), the URDF-simulation proposal and a calibration session saved by the
GUI (``can_control/hmi/calibrate.py``) and writes a separate candidate file that the operator reviews and passes to
the driver with ``joint_config_path``. For each joint of the leg:

- ``direction`` and ``zero_offset`` come from the session (``zero_offset`` = the raw p at q = 0, derived from the raw p
  captured in the stand pose: ``ref_p - direction * ref_q``),
- the raw limits are ``zero_offset + direction * q`` of the effective q limit (proposal intersected with the observed
  travel, see ``CalibrationSession.report``), ordered low/high,
- every slot outside the leg is written with ``enabled_in_config`` False (slot 6 stays a value donor only)
- velocity, torque, Kp and Kd limits are copied from the slot that has them (slot 6; not Gate-verified) only where the target is still
  null, and are a PROPOSAL for the other joints (the operator edits them),
- ``enabled_in_config`` and ``mapping_confirmed`` stay False unless the operator passes ``--enable JOINT [JOINT ...]``
  (named joints only, never the whole leg implicitly; for the first bench run enable one joint per candidate file)
  and ``--mapping-confirmed``, which ``--enable`` requires (physical decisions: the leg is wired as the table says, the
  stops were checked). Enabling a joint whose velocity/torque/Kp/Kd were copied from another
  slot also needs ``--confirm-copied-limits``: those values come from a different motor and were not checked for this one.

No CAN, no ROS, no change to ``config/motors.json``.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from dataclasses import replace
from pathlib import Path

from can_control.hmi.calibrate import NEAR_P_MAX_RAD, CalibrationSession, _finite, is_bench_source
from can_control.motor_model import MotorConfig, MotorModelError, load_motor_configs, save_motor_configs

LIMIT_FIELDS = ("max_velocity", "max_torque", "max_kp", "max_kd")
# A joint carrying any of these flags (or limits taken from the simulation only) is not verified on the bench, so the
# candidate cannot be written enabled or mapping-confirmed: those two switches follow a physical check the data must back.
UNVERIFIED_FLAGS = frozenset({"NO_REFERENCE", "NO_DIRECTION", "DIRECTION_NOT_MEASURED", "NO_TRAVEL", "SHORT_TRAVEL",
                              "FRAME_ACTIVE_SKIPPED", "EFFECTIVE_LIMIT_EXCLUDES_REFERENCE", "WRAP_SUSPECT", "NEAR_P_MAX"})
# OBSERVED_TRAVEL_OUTSIDE_URDF_LIMIT is a warning, not a blocker (operator decision 2026-10-04): the effective limit is
# still the proposal intersected with the measured travel; a URDF narrower than the real joint says the model is off.
WARNING_FLAGS = frozenset({"OBSERVED_TRAVEL_OUTSIDE_URDF_LIMIT", "OBSERVED_TRAVEL_INSIDE_PROPOSAL"})


MAX_MARGIN_DEG = 45.0  # a larger margin means the proposal or the sweep is wrong, not that the joint is safer


class CandidateError(ValueError):
    pass


def _number(value, what: str) -> float:
    """A proposal-file number: finite, not a bool, not missing; any failure is a CandidateError."""
    try:
        out = _finite(value, what)
    except ValueError as exc:
        raise CandidateError(f"{exc} (finite number required)") from None
    if out is None:
        raise CandidateError(f"{what}: missing (finite number required)")
    return out


def build_candidate(base: list[MotorConfig], session: CalibrationSession, proposal: dict, leg: str, *,
                    margin_deg: float = 5.0, allow_sim_only: bool = False, mapping_confirmed: bool = False,
                    enable: frozenset[str] | set[str] | list[str] | tuple[str, ...] = (),
                    confirm_copied_limits: bool = False) -> tuple[list[MotorConfig], dict]:
    if not is_bench_source(session.backend, session.interface):
        raise CandidateError(f"the session was captured against backend {session.backend!r} on interface "
                             f"{session.interface!r}, not real SOCKETCAN (a mock, unlabelled or vcan/vxcan capture "
                             "cannot become a candidate)")
    names = [n for n in session.joints if n.startswith(f"{leg}_")]
    if not names:
        raise CandidateError(f"the session has no {leg} joint")
    try:
        prop_joints = proposal["legs"][leg]["joints"]
    except KeyError:
        raise CandidateError(f"the proposal has no {leg} leg") from None
    missing = [n for n in names if n not in prop_joints]
    if missing:
        raise CandidateError(f"the proposal has no limits for {', '.join(missing)}")
    if enable is None or isinstance(enable, (str, bytes, bool, int)):
        raise CandidateError(f"enable must be a list of joint names, not {enable!r}")
    enable = frozenset(enable)
    if enable and not mapping_confirmed:
        raise CandidateError("--enable needs --mapping-confirmed: an enabled joint with an unconfirmed mapping would load "
                             "into the driver as 'enabled, wiring unchecked'")
    unknown = sorted(enable - set(names))
    if unknown:
        raise CandidateError(f"--enable names joints that are not in the {leg} session: {', '.join(unknown)}")
    if not (isinstance(margin_deg, (int, float)) and not isinstance(margin_deg, bool)
            and math.isfinite(margin_deg) and 0 <= margin_deg <= MAX_MARGIN_DEG):
        raise CandidateError(f"--margin-deg must be a finite number between 0 and {MAX_MARGIN_DEG} (got {margin_deg!r}): "
                             "a negative or NaN margin would widen the effective limit beyond the measured stops")
    report = session.report(prop_joints, margin_deg)["joints"]
    donors = [c for c in base if c.enabled_in_config and c.mapping_confirmed
              and all(getattr(c, f) is not None for f in LIMIT_FIELDS)]
    notes: dict = {"leg": leg, "base_file_untouched": True, "joints": {}}
    by_name = {c.joint_name: c for c in base}
    out = {c.slot_index: c for c in base}
    for name in names:
        if name not in by_name:
            raise CandidateError(f"{name} is not a slot in the base config")
        c, row = session.joints[name], report[name]
        if c.zero_offset is None:
            raise CandidateError(f"{name}: ref_p and direction are required ({row['flags']})")
        want = prop_joints[name].get("stand_q_rad", 0.0)
        want = _number(want, f"{name}: proposal stand_q_rad")
        if abs(c.ref_q - want) > 1e-3:
            raise CandidateError(f"{name}: the session was captured at stand angle {c.ref_q:.4f} rad but the proposal now says "
                                 f"{want:.4f} rad (the proposal was regenerated or is not the one used on the bench)")
        limit = row.get("effective_q_limit_rad")
        source = "observed travel intersected with the URDF-simulation proposal"
        if limit is None:
            if not allow_sim_only or "EFFECTIVE_LIMIT_EXCLUDES_REFERENCE" in row["flags"]:
                raise CandidateError(f"{name}: no usable effective limit ({row['flags']}); sweep the joint or pass allow_sim_only")
            limit = prop_joints[name]["proposed_q_limit_rad"]
            if not isinstance(limit, (list, tuple)) or len(limit) != 2:
                raise CandidateError(f"{name}: the proposal limit is not two finite numbers ({limit!r})")
            limit = [_number(v, f"{name}: proposal limit") for v in limit]
            if not limit[0] < c.ref_q < limit[1]:
                raise CandidateError(f"{name}: the proposed limit {limit} does not contain the stand pose {c.ref_q:.4f} rad")
            source = "URDF-simulation proposal only (the stops were NOT swept)"
        cur = by_name[name]
        if cur.mit_p_max is not None and any(abs(v) > cur.mit_p_max - NEAR_P_MAX_RAD
                                             for v in (c.ref_p, c.p_min, c.p_max) if v is not None):
            row["flags"].append("NEAR_P_MAX")
        blockers = sorted(set(row["flags"]) & UNVERIFIED_FLAGS) + (["LIMITS_FROM_SIMULATION_ONLY"] if source.startswith("URDF") else [])
        if (name in enable or mapping_confirmed) and blockers:
            hint = ("the joint sits within NEAR_P_MAX_RAD of the drive's +-mit_p_max; find out whether the drive wraps or "
                    "saturates there before trusting this sweep" if "NEAR_P_MAX" in blockers else "measure it on the bench first")
            raise CandidateError(f"{name}: enabled_in_config / mapping_confirmed refused while {', '.join(blockers)}; {hint}")
        raw = sorted((c.zero_offset + c.direction * limit[0], c.zero_offset + c.direction * limit[1]))
        field_source = {}
        fields = {}
        for f in LIMIT_FIELDS:
            if getattr(cur, f) is not None:
                fields[f], field_source[f] = getattr(cur, f), "kept from the config"
            elif donors:
                fields[f] = getattr(donors[0], f)
                field_source[f] = f"PROPOSAL copied from slot {donors[0].slot_index} ({donors[0].joint_name}); operator to confirm"
            else:
                raise CandidateError(f"{name}: no commissioned slot to copy {f} from")
        copied = sorted(f for f, v in field_source.items() if v.startswith("PROPOSAL"))
        if name in enable and copied and not confirm_copied_limits:
            raise CandidateError(f"{name}: enabled_in_config refused: {', '.join(copied)} are copied from another slot; check them "
                                 "for this motor, then pass --confirm-copied-limits")
        try:
            out[cur.slot_index] = replace(
                cur, direction=c.direction, zero_offset=round(c.zero_offset, 6), min_position=round(raw[0], 4),
                max_position=round(raw[1], 4), enabled_in_config=name in enable, mapping_confirmed=bool(mapping_confirmed),
                **fields)
        except MotorModelError as exc:
            raise CandidateError(f"{name}: {exc} (raw limits {raw[0]:.3f} .. {raw[1]:.3f})") from exc
        notes["joints"][name] = {
            "slot": cur.slot_index, "motor_id": cur.motor_id, "direction": c.direction,
            "direction_source": c.direction_source, "zero_offset_p": round(c.zero_offset, 6), "ref_p": c.ref_p, "ref_q_rad": c.ref_q, "q_limit_rad": limit, "limit_source": source,
            "raw_limit_p": [round(raw[0], 4), round(raw[1], 4)], "flags": row["flags"],
            "mit_p_max_rad": cur.mit_p_max,   # from the drive (07-23); decoding scale of every raw p above
            "limit_fields": field_source, "unverified": blockers, "warnings": sorted(set(row["flags"]) & WARNING_FLAGS),
            "copied_limit_fields": copied,
            "enabled_by_operator_flag": name in enable, "copied_limits_confirmed": bool(copied) and confirm_copied_limits and name in enable,
        }
    # Only this leg may be enabled in a candidate file: one motor at a time is guaranteed by the file, not only by
    # cutting power to the other slots (operator decision 2026-10-04). motors.json itself is untouched.
    disabled = sorted(s for s, cfg in out.items() if cfg.joint_name not in names and cfg.enabled_in_config)
    for slot in disabled:
        out[slot] = replace(out[slot], enabled_in_config=False)
    notes["other_slots_disabled"] = disabled
    notes["warning"] = ("copied limit values look like measured ones in the config file; see limit_fields"
                        if any("PROPOSAL" in v for j in notes["joints"].values() for v in j["limit_fields"].values()) else None)
    notes["operator_decisions_left"] = ["direction MEASURED on the bench (not DERIVED_UNVERIFIED)",
                                         "mapping_confirmed", "enabled_in_config", "limits and Kp/Kd/velocity/torque values"]
    try:
        return validate(list(out.values())), notes
    except MotorModelError as exc:
        raise CandidateError(f"the candidate is not a valid motor config: {exc}") from exc


def validate(configs: list[MotorConfig]) -> list[MotorConfig]:
    from can_control.motor_model import validate_motor_configs
    return validate_motor_configs(configs)


def main(argv: list[str] | None = None) -> int:
    root = Path(__file__).resolve().parents[1]
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--leg", required=True, choices=["RR", "RL", "FR", "FL"])
    p.add_argument("--calibration", type=Path, required=True)
    p.add_argument("--proposal", type=Path, default=root / "config/motors.urdf_limits_proposal.json")
    p.add_argument("--base", type=Path, default=root / "config/motors.json")
    p.add_argument("--out", type=Path)
    p.add_argument("--margin-deg", type=float, default=5.0)
    p.add_argument("--allow-sim-only", action="store_true")
    p.add_argument("--mapping-confirmed", action="store_true", help="operator decision: wiring checked on the bench")
    p.add_argument("--enable", nargs="+", action="extend", default=[], metavar="JOINT",
                   help="operator decision: enabled_in_config = true for these joints only, e.g. --enable RR_calf")
    p.add_argument("--confirm-copied-limits", action="store_true",
                   help="operator decision: velocity/torque/Kp/Kd copied from another slot are right for the enabled joint")
    args = p.parse_args(argv)
    out = args.out or root / f"config/motors.{args.leg}_candidate.json"
    if out.resolve() == args.base.resolve() or out.name == "motors.json":
        raise SystemExit("refusing to write config/motors.json; the operator copies a reviewed candidate by hand")
    notes_out = out.with_suffix(".notes.json")
    for existing in (out, notes_out):
        if existing.exists():
            raise SystemExit(f"{existing} already exists; move or delete it first (a reviewed candidate is never overwritten)")
    sources = {}
    for label, path in (("calibration", args.calibration), ("proposal", args.proposal), ("base", args.base)):
        data = path.read_bytes()
        sources[label] = {"path": str(path.resolve()), "sha256": hashlib.sha256(data).hexdigest()}
        if label == "calibration":
            raw = json.loads(data.decode("utf-8"))
        elif label == "proposal":
            proposal = json.loads(data.decode("utf-8"))
    if raw.get("gui_source", "ROS") != "ROS":
        raise SystemExit(f"the calibration file came from the {raw['gui_source']} GUI source, not a bench capture")
    try:
        session = CalibrationSession.from_dict(raw)
    except (KeyError, TypeError, ValueError) as exc:
        raise SystemExit(f"calibration file refused: {type(exc).__name__}: {exc}")
    try:
        configs, notes = build_candidate(load_motor_configs(args.base), session, proposal, args.leg,
                                         margin_deg=args.margin_deg, allow_sim_only=args.allow_sim_only,
                                         mapping_confirmed=args.mapping_confirmed, enable=args.enable,
                                         confirm_copied_limits=args.confirm_copied_limits)
    except CandidateError as exc:
        raise SystemExit(f"candidate not written: {exc}")
    notes["sources"] = sources   # which files this candidate was built from (the operator can check them later)
    save_motor_configs(out, configs)
    notes_out.write_text(json.dumps(notes, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"wrote {out} and {notes_out}")
    if notes["warning"]:
        print("WARNING: " + notes["warning"] + " -- the operator confirms or edits them.")
    for name, j in notes["joints"].items():
        if j["unverified"] or j["copied_limit_fields"]:
            if j["warnings"]:
                print(f"WARNING {name}: {', '.join(j['warnings'])} (recorded, not blocking)")
            print(f"NOTE {name}: unverified ({', '.join(j['unverified']) or '-'}); limits copied from another slot "
                  f"({', '.join(j['copied_limit_fields']) or '-'}); enabled_in_config={j['enabled_by_operator_flag']}.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
