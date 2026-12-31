# Python API reference

## Core classes

| Class | Description |
|---|---|
| `World` | Owns a Box2D world (`step`, `create_body`, `create_chain`, joint factories, queries, events, snapshot). |
| `Body` / `RigidBody` | Rigid body handle with transform, velocity, mass, forces, impulses, shape/joint access (`RigidBody` is an alias). |
| `Shape` | Shape handle with material, filter/event flags, geometry access, bounds, point tests. |
| `Chain` | Chain shape handle with segment access. |
| `Joint` | Base joint handle; typed subclasses: `DistanceJoint`, `FilterJoint`, `MotorJoint`, `MoverJoint`, `PogoJoint`, `PrismaticJoint`, `RevoluteJoint`, `WeldJoint`, `WheelJoint`. |
| `Polygon` | Convex polygon value type produced by `make_box`, `make_square`, `make_rounded_box`, `make_offset_box`, `make_polygon`, or `Polygon(...)`. |
| `Vec2` | 2D vector with arithmetic, dot/cross, length, normalization, and rotation. |

## Definition and value types

`WorldDef`, `BodyDef`, `ShapeDef`, `ChainDef`, `JointDef` and its per-joint
subclasses, `Filter`, `QueryFilter`, `SurfaceMaterial`, `MotionLocks`,
`Capacity`, `ExplosionDef`, `Circle`, `Capsule`, and `Segment`.

## Enums and constants

`BodyType`, `ShapeType`, `JointType`, `TOIState`, `ReplayQueryType`,
`HexColor`, `B2_DEFAULT_CATEGORY_BITS`, `B2_DEFAULT_MASK_BITS`,
`B2_MAX_POLYGON_VERTICES`, `B2_MAX_WORKERS`, `B2_MAX_WORLDS`, `B2_PI`.

## Exceptions

`Box2DError`, `WorldClosedError`, `InvalidHandleError`, `ReentrancyError`.

## Functions

| Function | Description |
|---|---|
| `dot(a, b)` | Vector dot product. |
| `cross(a, b)` | 2D cross product. |
| `normalize(v)` | Normalize a vector. |
| `rotate(v, angle)` | Rotate a vector in radians. |
| `make_box(half_width, half_height)` | Box polygon. |
| `make_square(half_width)` | Square polygon. |
| `make_rounded_box(half_width, half_height, radius)` | Rounded box polygon. |
| `make_offset_box(half_width, half_height, center, angle=0.0)` | Offset box polygon. |
| `make_polygon(vertices, radius=0.0)` | Convex hull polygon from points. |
| `make_offset_rounded_box(half_width, half_height, center, angle=0.0, radius=0.0)` | Offset rounded box polygon. |
| `point_in_circle(circle, point)` | Point containment test. |
| `point_in_capsule(capsule, point)` | Point containment test. |
| `point_in_polygon(polygon, point)` | Point containment test. |
| `circle_mass(circle, density)` | `(mass, center, inertia)` for a circle. |
| `capsule_mass(capsule, density)` | `(mass, center, inertia)` for a capsule. |
| `polygon_mass(polygon, density)` | `(mass, center, inertia)` for a polygon. |
| `lerp(a, b, t)` | Linear interpolation between vectors. |
| `distance(a, b)` | Distance between points. |
| `clamp_length(v, max_len)` | Clamp a vector length. |
| `is_valid_float(x)`, `is_valid_vec2(v)` | Finite-value validation helpers. |
| `get_version()`, `get_byte_count()`, `is_double_precision()` | Box2D build/runtime info. |
| `get_length_units_per_meter()`, `set_length_units_per_meter(units)` | Length unit scale. |
| `world_from_snapshot(snapshot, worker_count=0)` | Create a world from snapshot bytes. |
