from __future__ import annotations

import pybox2d as b2


def test_version_and_constants() -> None:
    assert isinstance(b2.__version__, str)
    assert b2.B2_MAX_POLYGON_VERTICES == 8
    assert b2.B2_MAX_WORKERS == 32
    assert b2.B2_DEFAULT_CATEGORY_BITS == 1
    assert b2.B2_DEFAULT_MASK_BITS == (1 << 64) - 1


def test_public_types_exist() -> None:
    for name in [
        "World",
        "Body",
        "Shape",
        "Chain",
        "Joint",
        "Vec2",
        "Polygon",
        "BodyDef",
        "ShapeDef",
        "WorldDef",
        "RevoluteJointDef",
        "DistanceJointDef",
        "RigidBody",
    ]:
        assert hasattr(b2, name)


def test_rigid_body_alias() -> None:
    assert b2.RigidBody is b2.Body
