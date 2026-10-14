"""Offline: save_motor_configs writes through a temp file and os.replace (review 2026-10-13); no CAN."""

from __future__ import annotations

from can_control.motor_model import default_motor_configs, load_motor_configs, save_motor_configs


def test_saved_configs_round_trip_and_leave_no_tmp_file(tmp_path):
    path = tmp_path / "motors.json"
    configs = default_motor_configs()
    save_motor_configs(path, configs)
    loaded = load_motor_configs(path)
    assert [c.joint_name for c in loaded] == [c.joint_name for c in configs]
    assert [c.slot_index for c in loaded] == [c.slot_index for c in configs]
    assert sorted(p.name for p in tmp_path.iterdir()) == ["motors.json"]


def test_save_goes_through_os_replace_from_a_sibling_tmp_file(tmp_path, monkeypatch):
    import can_control.motor_model as motor_model

    calls = []
    real_replace = motor_model.os.replace
    monkeypatch.setattr(motor_model.os, "replace", lambda src, dst: calls.append((str(src), str(dst))) or real_replace(src, dst))
    path = tmp_path / "motors.json"
    save_motor_configs(path, default_motor_configs())
    assert calls == [(str(tmp_path / "motors.json.tmp"), str(path))]


def test_save_through_a_symlink_updates_the_real_file_and_keeps_the_link(tmp_path):
    """Review 2026-10-14: the driver's config is a colcon --symlink-install link; os.replace must not replace the link."""
    real_dir = tmp_path / "config"
    real_dir.mkdir()
    real = real_dir / "motors.json"
    real.write_text("OLD\n", encoding="utf-8")
    link = tmp_path / "motors.json"
    link.symlink_to(real)
    configs = default_motor_configs()
    save_motor_configs(link, configs)
    assert link.is_symlink()
    assert link.resolve() == real.resolve()
    loaded = load_motor_configs(real)
    assert [c.joint_name for c in loaded] == [c.joint_name for c in configs]
    assert sorted(p.name for p in real_dir.iterdir()) == ["motors.json"]
    assert sorted(p.name for p in tmp_path.iterdir()) == ["config", "motors.json"]
