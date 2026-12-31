from __future__ import annotations

import math

import pytest

import pybox2d as b2


def test_construction_and_components() -> None:
    v = b2.Vec2(3.0, 4.0)
    assert v.x == 3.0
    assert v.y == 4.0
    assert b2.Vec2(x=1.0, y=2.0).to_tuple() == (1.0, 2.0)
    assert b2.Vec2((5.0, 6.0)).to_tuple() == (5.0, 6.0)
    v.x = 7.0
    assert v.x == 7.0


def test_sequence_protocol() -> None:
    v = b2.Vec2(1.0, 2.0)
    x, y = v
    assert (x, y) == (1.0, 2.0)
    assert v[0] == 1.0
    assert v[1] == 2.0
    assert v[-1] == 2.0
    assert len(v) == 2
    with pytest.raises(IndexError):
        _ = v[2]


def test_arithmetic() -> None:
    a = b2.Vec2(1.0, 2.0)
    b = b2.Vec2(3.0, 4.0)
    assert (a + b).to_tuple() == (4.0, 6.0)
    assert (b - a).to_tuple() == (2.0, 2.0)
    assert (a * 2.0).to_tuple() == (2.0, 4.0)
    assert (2.0 * a).to_tuple() == (2.0, 4.0)
    assert (b / 2.0).to_tuple() == (1.5, 2.0)
    assert (-a).to_tuple() == (-1.0, -2.0)
    assert a == b2.Vec2(1.0, 2.0)
    assert a != b
    with pytest.raises(ZeroDivisionError):
        _ = b / 0.0


def test_methods() -> None:
    a = b2.Vec2(3.0, 4.0)
    assert a.dot((1.0, 2.0)) == 11.0
    assert a.cross((1.0, 2.0)) == 2.0
    assert a.length() == pytest.approx(5.0)
    assert a.length_squared() == pytest.approx(25.0)
    n = a.normalized()
    assert n.x == pytest.approx(0.6)
    assert n.y == pytest.approx(0.8)
    r = b2.Vec2(1.0, 0.0).rotated(math.pi / 2.0)
    assert r.x == pytest.approx(0.0, abs=1e-6)
    assert r.y == pytest.approx(1.0)
    assert b2.Vec2(0.0, 0.0).normalized().to_tuple() == (0.0, 0.0)
    assert hash(a) == hash(b2.Vec2(3.0, 4.0))


def test_module_math_helpers() -> None:
    assert b2.dot((1.0, 2.0), (3.0, 4.0)) == 11.0
    assert b2.cross((1.0, 0.0), (0.0, 1.0)) == 1.0
    assert b2.normalize((3.0, 4.0)).to_tuple() == pytest.approx((0.6, 0.8))
    assert b2.rotate((1.0, 0.0), math.pi / 2.0).to_tuple() == pytest.approx((0.0, 1.0), abs=1e-6)


def test_invalid_construction() -> None:
    with pytest.raises((TypeError, ValueError)):
        b2.Vec2(1.0, "bad")  # type: ignore[arg-type]
    with pytest.raises((TypeError, ValueError)):
        b2.dot("ab", (1.0, 2.0))  # type: ignore[arg-type]


def test_bad_sequence() -> None:
    with pytest.raises(ValueError):
        b2.Vec2((1.0, 2.0, 3.0))
