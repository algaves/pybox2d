from __future__ import annotations

import pytest

import pybox2d as b2


def test_overlap_aabb_and_filter() -> None:
    with b2.World() as w:
        a = w.create_body(b2.BodyDef(position=(0.0, 0.0)))
        a.create_box(1.0, 1.0)
        b = w.create_body(b2.BodyDef(position=(10.0, 0.0)))
        b.create_box(1.0, 1.0)
        found = w.overlap_aabb((-2.0, -2.0), (2.0, 2.0))
        assert len(found) == 1
        assert found[0].body.position.to_tuple() == pytest.approx((0.0, 0.0))
        filt = b2.QueryFilter(category_bits=1, mask_bits=1)
        assert len(w.overlap_aabb((-20.0, -20.0), (20.0, 20.0), filt)) == 2
        with pytest.raises(ValueError):
            w.overlap_aabb((1.0, 0.0), (0.0, 1.0))


def test_cast_ray_closest() -> None:
    with b2.World() as w:
        body = w.create_body(b2.BodyDef(position=(0.0, 0.0)))
        body.create_box(1.0, 1.0)
        hit = w.cast_ray_closest((0.0, 5.0), (0.0, -10.0))
        assert hit is not None
        s, point, normal, fraction = hit
        assert s.body.position.to_tuple() == pytest.approx((0.0, 0.0))
        assert point.to_tuple() == pytest.approx((0.0, 1.0), abs=1e-5)
        assert normal.to_tuple() == pytest.approx((0.0, 1.0), abs=1e-5)
        assert fraction == pytest.approx(0.4, abs=1e-5)
        assert w.cast_ray_closest((0.0, 5.0), (0.0, -1.0)) is None
