from __future__ import annotations

import pytest

import pybox2d as b2


def test_world_properties() -> None:
    w = b2.World()
    assert w.gravity.to_tuple() == pytest.approx((0.0, -10.0))
    w.gravity = (1.0, -2.0)
    assert w.gravity.to_tuple() == pytest.approx((1.0, -2.0))
    w.sleeping_enabled = False
    assert w.sleeping_enabled is False
    w.continuous_enabled = False
    assert w.continuous_enabled is False
    w.restitution_threshold = 2.0
    assert w.restitution_threshold == pytest.approx(2.0)
    w.hit_event_threshold = 4.0
    assert w.hit_event_threshold == pytest.approx(4.0)
    w.maximum_linear_speed = 100.0
    assert w.maximum_linear_speed == pytest.approx(100.0)
    assert w.awake_body_count == 0
    w.set_contact_tuning(20.0, 5.0, 2.0)
    assert w.get_contact_tuning() == pytest.approx((20.0, 5.0, 2.0))
    assert isinstance(w.get_bounds(), tuple)
    assert isinstance(w.get_state_hash(), int)
    assert isinstance(w.get_profile()["step"], float)
    counters = w.get_counters()
    assert counters["bodyCount"] == 0
    assert isinstance(counters["colorCounts"], list)
    capacity = w.get_max_capacity()
    assert capacity["staticBodyCount"] >= 0
    assert w.get_worker_count() >= 1
    w.set_worker_count(2)
    assert w.get_worker_count() == 2
    with pytest.raises(ValueError):
        w.set_worker_count(0)
    w.close()


def test_world_def_and_context_manager() -> None:
    with b2.World(gravity=(0.0, -1.0)) as w:
        assert w.gravity.to_tuple() == pytest.approx((0.0, -1.0))
        assert w.closed is False
    assert w.closed is True


def test_closed_world_operations_raise() -> None:
    w = b2.World()
    w.close()
    assert w.closed
    with pytest.raises(b2.WorldClosedError):
        w.step(1.0 / 60.0)
    with pytest.raises(b2.WorldClosedError):
        w.create_body()
    with pytest.raises(b2.WorldClosedError):
        _ = w.gravity


def test_invalid_step_arguments() -> None:
    with b2.World() as w:
        with pytest.raises(ValueError):
            w.step(0.0)
        with pytest.raises(ValueError):
            w.step(-1.0)
        with pytest.raises(ValueError):
            w.step(1.0 / 60.0, 0)


def test_world_from_snapshot_and_cast_mover() -> None:
    with b2.World(gravity=(0.0, 0.0)) as w:
        body = w.create_body(b2.BodyDef(position=(0.0, 0.0)))
        body.create_box(2.0, 1.0)
        assert w.cast_mover((-5.0, 0.0), b2.Capsule(radius=0.5), (10.0, 0.0)) < 1.0
        snap = w.get_snapshot()
        other = b2.world_from_snapshot(snap)
        try:
            assert other.closed is False
            assert other.overlap_aabb((-1.0, -1.0), (1.0, 1.0))
        finally:
            other.close()
    with pytest.raises(TypeError):
        b2.world_from_snapshot("bad")  # type: ignore[arg-type]
    with pytest.raises(b2.Box2DError):
        b2.world_from_snapshot(b"bad")
