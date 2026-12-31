from __future__ import annotations

import math

import pytest

import pybox2d as b2


def test_make_box() -> None:
    p = b2.make_box(2.0, 1.0)
    assert p.count == 4
    assert p.radius == 0.0
    assert len(p.vertices) == 4
    assert len(p.normals) == 4
    xs = sorted(v.x for v in p.vertices)
    ys = sorted(v.y for v in p.vertices)
    assert xs == pytest.approx([-2.0, -2.0, 2.0, 2.0])
    assert ys == pytest.approx([-1.0, -1.0, 1.0, 1.0])
    assert p.centroid.to_tuple() == pytest.approx((0.0, 0.0))


def test_make_square_and_rounded() -> None:
    assert b2.make_square(1.5).count == 4
    rounded = b2.make_rounded_box(1.0, 2.0, 0.25)
    assert rounded.count == 4
    assert rounded.radius == pytest.approx(0.25)


def test_make_offset_box() -> None:
    p = b2.make_offset_box(1.0, 1.0, (5.0, 6.0), math.pi / 2.0)
    assert p.centroid.x == pytest.approx(5.0, abs=1e-5)
    assert p.centroid.y == pytest.approx(6.0, abs=1e-5)


def test_make_polygon_from_points() -> None:
    p = b2.make_polygon([(0.0, 0.0), (2.0, 0.0), (0.0, 2.0)])
    assert p.count == 3
    p2 = b2.Polygon([(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)], radius=0.1)
    assert p2.radius == pytest.approx(0.1)
    with pytest.raises(ValueError):
        b2.make_polygon([(0.0, 0.0), (1.0, 0.0)])
    with pytest.raises(ValueError):
        b2.make_box(0.0, 1.0)


def test_point_tests_and_mass() -> None:
    assert b2.point_in_circle(b2.Circle(radius=2.0), (1.0, 1.0))
    assert not b2.point_in_circle(b2.Circle(radius=1.0), (2.0, 0.0))
    assert b2.point_in_capsule(b2.Capsule(), (0.0, 0.0))
    poly = b2.make_box(1.0, 2.0)
    assert b2.point_in_polygon(poly, (0.5, 0.5))
    assert not b2.point_in_polygon(poly, (2.0, 0.0))
    for mass, center, inertia in [
        b2.circle_mass(b2.Circle(radius=1.0), 1.0),
        b2.capsule_mass(b2.Capsule(), 1.0),
        b2.polygon_mass(poly, 1.0),
    ]:
        assert mass > 0.0
        assert isinstance(center, b2.Vec2)
        assert inertia >= 0.0
    offset = b2.make_offset_rounded_box(1.0, 2.0, (3.0, 4.0), 0.0, 0.25)
    assert offset.radius == pytest.approx(0.25)
