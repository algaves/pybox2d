from __future__ import annotations

import pytest

import pybox2d as b2


def test_circle_and_properties() -> None:
    with b2.World() as w:
        body = w.create_body(b2.BodyDef(type=b2.BodyType.DYNAMIC))
        shape = body.create_circle(b2.Circle(center=(0.0, 0.0), radius=1.0), b2.ShapeDef())
        assert shape.body.position.to_tuple() == pytest.approx((0.0, 0.0))
        assert shape.world is w
        assert shape.type == b2.ShapeType.CIRCLE
        assert shape.is_sensor is False
        assert shape.density == pytest.approx(1.0)
        shape.density = 2.0
        assert shape.density == pytest.approx(2.0)
        shape.friction = 0.2
        shape.restitution = 0.8
        assert shape.friction == pytest.approx(0.2)
        assert shape.restitution == pytest.approx(0.8)
        shape.user_material = 42
        assert shape.user_material == 42
        shape.sensor_events_enabled = True
        shape.contact_events_enabled = True
        shape.pre_solve_events_enabled = True
        shape.hit_events_enabled = True
        assert shape.sensor_events_enabled
        assert shape.contact_events_enabled
        assert shape.pre_solve_events_enabled
        assert shape.hit_events_enabled
        assert shape.test_point((0.5, 0.0))
        assert not shape.test_point((2.0, 0.0))
        center, radius = shape.get_circle()
        assert center.to_tuple() == pytest.approx((0.0, 0.0))
        assert radius == pytest.approx(1.0)
        lo, hi = shape.get_bounds()
        assert lo.x <= -1.0 <= hi.x
        shape.apply_wind((1.0, 0.0), 0.5, 0.1, True)
        with pytest.raises(TypeError):
            shape.get_polygon()
        mat = shape.surface_material
        assert mat.friction == pytest.approx(0.2)
        mat.friction = 0.4
        shape.surface_material = mat
        assert shape.friction == pytest.approx(0.4)
        filt = shape.filter
        assert filt.category_bits == 1
        filt.group_index = -1
        shape.filter = filt
        assert shape.filter.group_index == -1
        shape.set_density(1.5, True)
        assert shape.density == pytest.approx(1.5)
        assert shape.compute_mass_data()[0] > 0.0
        assert shape.get_closest_point((2.0, 0.0)).to_tuple() == pytest.approx((1.0, 0.0))
        assert shape.parent_chain is None
        assert shape.contact_capacity >= 0
        shape.destroy()
        assert not shape.is_valid()


def test_capsule_segment_polygon() -> None:
    with b2.World() as w:
        body = w.create_body()
        cap = body.create_capsule(b2.Capsule(center1=(0.0, -1.0), center2=(0.0, 1.0), radius=0.25))
        c1, c2, r = cap.get_capsule()
        assert r == pytest.approx(0.25)
        seg = body.create_segment(b2.Segment(point1=(-1.0, 0.0), point2=(1.0, 0.0)))
        p1, p2 = seg.get_segment()
        assert p1.to_tuple() == pytest.approx((-1.0, 0.0))
        poly_shape = body.create_polygon(b2.make_box(1.0, 2.0))
        poly = poly_shape.get_polygon()
        assert poly.count == 4
        box = body.create_box(0.5, 0.5)
        sq = body.create_square(1.0)
        assert box.type == b2.ShapeType.POLYGON
        assert sq.type == b2.ShapeType.POLYGON


def test_invalid_shape_defs_shapes() -> None:
    with b2.World() as w:
        body = w.create_body()
        with pytest.raises(ValueError):
            body.create_circle(b2.Circle(radius=0.0))
        with pytest.raises(ValueError):
            body.create_capsule(b2.Capsule(radius=-1.0))
        with pytest.raises((TypeError, ValueError)):
            body.create_polygon([(0.0, 0.0)])
        with pytest.raises(ValueError):
            body.create_box(0.0, 1.0)


def test_chain() -> None:
    with b2.World() as w:
        body = w.create_body(b2.BodyDef())
        chain = w.create_chain(body, b2.ChainDef(points=[(-5.0, 0.0), (0.0, -0.5), (5.0, 0.0)]))
        assert chain.segment_count == 2
        segments = chain.segments()
        assert len(segments) == 2
        assert all(s.type == b2.ShapeType.CHAIN_SEGMENT for s in segments)
        assert segments[0].parent_chain is not None
        assert segments[0].parent_chain.segment_count == 2
        assert chain.is_valid()
        chain.destroy()
        assert not chain.is_valid()
        with pytest.raises(b2.InvalidHandleError):
            _ = chain.segment_count
