from __future__ import annotations

import math

import pytest

import pybox2d as b2


def _pair(world: b2.World) -> tuple[b2.Body, b2.Body]:
    a = world.create_body(b2.BodyDef(position=(0.0, 0.0)))
    b = world.create_body(b2.BodyDef(type=b2.BodyType.DYNAMIC, position=(1.0, 0.0)))
    b.create_box(0.5, 0.5)
    return a, b


def test_revolute_joint() -> None:
    with b2.World(gravity=(0.0, 0.0)) as w:
        a, b = _pair(w)
        joint = w.create_revolute_joint(
            b2.RevoluteJointDef(
                body_a=a,
                body_b=b,
                local_frame_a=(0.0, 0.0, 0.0),
                local_frame_b=(-1.0, 0.0, 0.0),
                enable_motor=True,
                motor_speed=1.0,
                max_motor_torque=100.0,
            )
        )
        assert type(joint) is b2.RevoluteJoint
        assert isinstance(joint, b2.Joint)
        assert joint.type == b2.JointType.REVOLUTE
        assert joint.body_a.position.to_tuple() == pytest.approx((0.0, 0.0))
        assert joint.body_b.position.to_tuple() == pytest.approx((1.0, 0.0))
        assert joint.motor_enabled
        assert joint.motor_speed == pytest.approx(1.0)
        assert joint.max_motor_effort == pytest.approx(100.0)
        for _ in range(60):
            w.step(1.0 / 60.0)
        assert joint.current_speed > 0.0
        assert abs(joint.current_position) > 0.0
        joint.limit_enabled = True
        joint.limits = (-math.pi / 4.0, math.pi / 4.0)
        assert joint.limit_enabled
        assert joint.limits == pytest.approx((-math.pi / 4.0, math.pi / 4.0))
        joint.collide_connected = True
        assert joint.collide_connected
        joint.local_frame_a = (0.0, 0.0, 0.0)
        assert joint.local_frame_a == pytest.approx((0.0, 0.0, 0.0))
        joint.constraint_tuning = (30.0, 1.0)
        assert joint.constraint_tuning == pytest.approx((30.0, 1.0))
        assert isinstance(joint.constraint_force, b2.Vec2)
        assert isinstance(joint.constraint_torque, float)
        assert len(a.joints()) == 1
        joint.wake_bodies()
        joint.destroy()
        assert not joint.is_valid()
        with pytest.raises(b2.InvalidHandleError):
            _ = joint.motor_speed


def test_distance_joint() -> None:
    with b2.World(gravity=(0.0, 0.0)) as w:
        a, b = _pair(w)
        joint = w.create_distance_joint(
            b2.DistanceJointDef(
                body_a=a,
                body_b=b,
                local_frame_a=(0.0, 0.0, 0.0),
                local_frame_b=(0.0, 0.0, 0.0),
                length=1.0,
                enable_spring=True,
                hertz=5.0,
                damping_ratio=0.5,
            )
        )
        assert isinstance(joint, b2.DistanceJoint)
        assert joint.type == b2.JointType.DISTANCE
        assert joint.rest_length == pytest.approx(1.0)
        joint.rest_length = 1.5
        assert joint.rest_length == pytest.approx(1.5)
        assert joint.spring_enabled
        assert joint.spring_hertz == pytest.approx(5.0)
        assert joint.spring_damping_ratio == pytest.approx(0.5)
        joint.spring_force_range = (-10.0, 10.0)
        assert joint.spring_force_range == pytest.approx((-10.0, 10.0))
        assert isinstance(joint.spring_force, float)
        assert joint.current_position == pytest.approx(1.0)
        with pytest.raises(TypeError):
            _ = joint.target
        for _ in range(30):
            w.step(1.0 / 60.0)
        assert joint.current_position > 0.0


def test_prismatic_wheel_weld_motor_filter() -> None:
    with b2.World(gravity=(0.0, 0.0)) as w:
        a, b = _pair(w)
        prism = w.create_prismatic_joint(
            b2.PrismaticJointDef(
                body_a=a,
                body_b=b,
                local_frame_a=(0.0, 0.0, 0.0),
                local_frame_b=(-1.0, 0.0, 0.0),
                enable_limit=True,
                lower_translation=-1.0,
                upper_translation=1.0,
                enable_motor=True,
                motor_speed=2.0,
                max_motor_force=10.0,
            )
        )
        assert isinstance(prism, b2.PrismaticJoint)
        assert prism.limits == pytest.approx((-1.0, 1.0))
        prism.target = 0.5
        assert prism.target == pytest.approx(0.5)
        assert prism.current_speed == pytest.approx(0.0)
        prism.limit_enabled = True

        wheel = w.create_wheel_joint(
            b2.WheelJointDef(
                body_a=a,
                body_b=b,
                local_frame_a=(0.0, 0.0, 0.0),
                local_frame_b=(-1.0, 0.0, 0.0),
                enable_spring=True,
                hertz=3.0,
                damping_ratio=0.2,
                enable_motor=True,
                max_motor_torque=4.0,
                motor_speed=1.0,
            )
        )
        assert isinstance(wheel, b2.WheelJoint)
        assert wheel.spring_enabled
        assert wheel.motor_enabled
        assert wheel.max_motor_effort == pytest.approx(4.0)

        weld = w.create_weld_joint(
            b2.WeldJointDef(
                body_a=a,
                body_b=b,
                local_frame_b=(-1.0, 0.0, 0.0),
                linear_hertz=5.0,
                angular_hertz=6.0,
                linear_damping_ratio=0.1,
                angular_damping_ratio=0.2,
            )
        )
        assert isinstance(weld, b2.WeldJoint)
        assert weld.linear_hertz == pytest.approx(5.0)
        assert weld.angular_hertz == pytest.approx(6.0)
        assert weld.linear_damping_ratio == pytest.approx(0.1)
        assert weld.angular_damping_ratio == pytest.approx(0.2)

        motor = w.create_motor_joint(
            b2.MotorJointDef(
                body_a=a,
                body_b=b,
                local_frame_b=(-1.0, 0.0, 0.0),
                linear_hertz=2.0,
                angular_hertz=3.0,
                linear_damping_ratio=0.3,
                angular_damping_ratio=0.4,
            )
        )
        assert isinstance(motor, b2.MotorJoint)
        assert motor.linear_hertz == pytest.approx(2.0)
        assert motor.angular_hertz == pytest.approx(3.0)

        filt = w.create_filter_joint(b2.FilterJointDef(body_a=a, body_b=b))
        assert isinstance(filt, b2.FilterJoint)
        with pytest.raises(TypeError):
            _ = filt.motor_enabled
        for _ in range(10):
            w.step(1.0 / 60.0)


def test_joint_def_validation() -> None:
    with b2.World() as w:
        a, b = _pair(w)
        with pytest.raises(TypeError):
            w.create_revolute_joint(None)  # type: ignore[arg-type]
        with pytest.raises(ValueError):
            w.create_revolute_joint(b2.RevoluteJointDef(body_a=a, body_b=a))
        with pytest.raises(AttributeError):
            w.create_revolute_joint(object())  # type: ignore[arg-type]
        other = b2.World()
        c = other.create_body()
        with pytest.raises(ValueError):
            w.create_revolute_joint(b2.RevoluteJointDef(body_a=a, body_b=c))
        other.close()
        j = w.create_revolute_joint(b2.RevoluteJointDef(body_a=a, body_b=b))
        with pytest.raises(ValueError):
            j.limits = (1.0, -1.0)
