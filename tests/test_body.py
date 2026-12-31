from __future__ import annotations

import math

import pytest

import pybox2d as b2


def test_body_basic_properties() -> None:
    with b2.World() as w:
        body = w.create_body(b2.BodyDef(type=b2.BodyType.DYNAMIC, position=(1.0, 2.0), angle=0.5))
        assert body.world is w
        assert body.type == b2.BodyType.DYNAMIC
        assert body.position.to_tuple() == pytest.approx((1.0, 2.0))
        assert body.angle == pytest.approx(0.5, abs=2e-3)
        body.angle = 0.0
        body.position = (3.0, 4.0)
        assert body.position.to_tuple() == pytest.approx((3.0, 4.0))
        body.linear_velocity = (1.0, 2.0)
        assert body.linear_velocity.to_tuple() == pytest.approx((1.0, 2.0))
        body.angular_velocity = 0.25
        assert body.angular_velocity == pytest.approx(0.25)
        body.linear_damping = 0.1
        body.angular_damping = 0.2
        assert body.linear_damping == pytest.approx(0.1)
        assert body.angular_damping == pytest.approx(0.2)
        body.gravity_scale = 0.5
        assert body.gravity_scale == pytest.approx(0.5)
        body.sleep_threshold = 0.1
        assert body.sleep_threshold == pytest.approx(0.1)
        body.safety_factor = 0.25
        assert body.safety_factor == pytest.approx(0.25)
        body.bullet = True
        assert body.bullet is True
        body.sleeping_enabled = False
        assert body.sleeping_enabled is False
        body.contact_recycling_enabled = False
        assert body.contact_recycling_enabled is False
        body.name = "hero"
        assert body.name == "hero"
        body.motion_locks = b2.MotionLocks(linear_x=True, angular_z=True)
        assert body.motion_locks.linear_x is True
        assert body.motion_locks.angular_z is True
        body.motion_locks = b2.MotionLocks()
        assert body.max_extent_from_origin > 0.0 or body.shape_count == 0
        body.enable_contact_events(True)
        body.enable_hit_events(True)
        assert isinstance(body.contact_capacity, int)
        body.set_target_transform((1.0, 1.0), 0.0, 1.0 / 60.0, True)
        assert body.is_valid()
        body.awake = False
        assert body.awake is False
        body.awake = True
        assert body.awake is True
        body.enabled = False
        assert body.enabled is False
        body.enabled = True
        assert body.enabled is True
        body.type = b2.BodyType.KINEMATIC
        assert body.type == b2.BodyType.KINEMATIC


def test_falling_body_and_sleep() -> None:
    with b2.World() as w:
        body = w.create_body(b2.BodyDef(type=b2.BodyType.DYNAMIC, position=(0.0, 10.0)))
        body.create_circle(b2.Circle(radius=0.5))
        assert body.mass > 0.0
        assert body.rotational_inertia > 0.0
        for _ in range(120):
            w.step(1.0 / 60.0, 4)
        assert body.position.y < 9.9
        assert body.linear_velocity.y < 0.0
        assert body.mass_data[0] == pytest.approx(body.mass)
        body.mass_data = (2.0, (0.0, 0.0), 0.5)
        assert body.mass == pytest.approx(2.0)
        body.update_mass_from_shapes()
        assert body.mass > 0.0


def test_transform_helpers() -> None:
    with b2.World() as w:
        body = w.create_body(b2.BodyDef(position=(10.0, 0.0), angle=math.pi / 2.0))
        p = body.get_world_point((1.0, 0.0))
        assert p.to_tuple() == pytest.approx((10.0, 1.0), abs=1e-5)
        local = body.get_local_point((10.0, 1.0))
        assert local.to_tuple() == pytest.approx((1.0, 0.0), abs=1e-5)
        v = body.get_world_vector((1.0, 0.0))
        assert v.to_tuple() == pytest.approx((0.0, 1.0), abs=1e-5)
        lv = body.get_local_vector((0.0, 1.0))
        assert lv.to_tuple() == pytest.approx((1.0, 0.0), abs=1e-5)
        body.set_transform((1.0, 2.0), 0.0)
        transform = body.get_transform()
        assert transform[0] == pytest.approx((1.0, 2.0))
        assert transform[1] == pytest.approx(0.0)
        assert body.get_local_point_velocity((0.0, 0.0)).to_tuple() == pytest.approx((0.0, 0.0))
        assert body.get_world_point_velocity((1.0, 2.0)).to_tuple() == pytest.approx((0.0, 0.0))


def test_forces_and_impulses() -> None:
    with b2.World(gravity=(0.0, 0.0)) as w:
        body = w.create_body(b2.BodyDef(type=b2.BodyType.DYNAMIC, position=(0.0, 0.0)))
        body.create_box(1.0, 1.0)
        body.apply_force_to_center((10.0, 0.0), True)
        w.step(1.0)
        assert body.linear_velocity.x > 0.0
        body.clear_forces()
        body.apply_linear_impulse_to_center((0.0, 5.0), True)
        assert body.linear_velocity.y == pytest.approx(5.0 / body.mass)
        body.apply_angular_impulse(2.0, True)
        assert body.angular_velocity != 0.0
        body.apply_force((1.0, 0.0), (0.0, 1.0), True)
        body.apply_torque(1.0, True)
        body.apply_linear_impulse((1.0, 0.0), (0.0, 0.5), True)
        body.wake_touching()
        assert body.get_bounds()[0].x < body.position.x < body.get_bounds()[1].x
        assert body.min_extent > 0.0
        assert body.max_extent > 0.0


def test_body_destroy_invalidates() -> None:
    with b2.World() as w:
        body = w.create_body()
        shape = body.create_circle(b2.Circle())
        assert body.shape_count == 1
        assert len(body.shapes()) == 1
        body.destroy()
        assert not body.is_valid()
        assert not shape.is_valid()
        with pytest.raises(b2.InvalidHandleError):
            _ = body.position
        with pytest.raises(b2.InvalidHandleError):
            shape.test_point((0.0, 0.0))
