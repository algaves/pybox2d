from __future__ import annotations

import pytest

import pybox2d as b2


def test_contact_and_hit_events() -> None:
    with b2.World() as w:
        ground = w.create_body(b2.BodyDef())
        ground_shape = ground.create_box(
            10.0, 0.5, b2.ShapeDef(enable_contact_events=True, enable_hit_events=True)
        )
        body = w.create_body(b2.BodyDef(type=b2.BodyType.DYNAMIC, position=(0.0, 2.0)))
        body_shape = body.create_circle(
            b2.Circle(radius=0.5),
            b2.ShapeDef(enable_contact_events=True, enable_hit_events=True),
        )
        saw_begin = False
        saw_hit = False
        for _ in range(120):
            w.step(1.0 / 60.0)
            begins, ends, hits = w.contact_events()
            if begins:
                saw_begin = True
                assert len(begins[0]) == 2
            if hits:
                saw_hit = True
                hit = hits[0]
                assert isinstance(hit[2], b2.Vec2)
                assert hit[4] >= 0.0
        assert saw_begin
        assert saw_hit
        assert ground_shape.is_valid()
        assert body_shape.is_valid()


def test_sensor_events() -> None:
    with b2.World(gravity=(0.0, 0.0)) as w:
        sensor_body = w.create_body(b2.BodyDef(position=(0.0, 0.0)))
        sensor_body.create_box(
            2.0,
            2.0,
            b2.ShapeDef(is_sensor=True, enable_sensor_events=True),
        )
        mover = w.create_body(
            b2.BodyDef(
                type=b2.BodyType.KINEMATIC,
                position=(-5.0, 0.0),
                linear_velocity=(1.0, 0.0),
            )
        )
        mover.create_box(0.5, 0.5, b2.ShapeDef(enable_sensor_events=True))
        begins_seen = 0
        ends_seen = 0
        for _ in range(600):
            w.step(1.0 / 60.0)
            begins, ends = w.sensor_events()
            begins_seen += len(begins)
            ends_seen += len(ends)
            if begins_seen and ends_seen:
                break
        assert begins_seen >= 1
        assert ends_seen >= 1


def test_snapshot_roundtrip_and_body_events() -> None:
    with b2.World() as w:
        body = w.create_body(b2.BodyDef(type=b2.BodyType.DYNAMIC, position=(0.0, 10.0)))
        body.create_circle(b2.Circle(radius=0.5))
        snapshot = w.get_snapshot()
        assert isinstance(snapshot, bytes)
        for _ in range(10):
            w.step(1.0 / 60.0)
        moved = body.position.y
        assert moved < 10.0
        w.restore_snapshot(snapshot)
        assert body.position.y == pytest.approx(10.0)
        events = w.body_events()
        assert isinstance(events, list)
        for _ in range(300):
            w.step(1.0 / 60.0)
        assert isinstance(w.body_events(), list)
        with pytest.raises(TypeError):
            w.restore_snapshot("not bytes")  # type: ignore[arg-type]
        with pytest.raises(b2.Box2DError):
            w.restore_snapshot(b"invalid")
