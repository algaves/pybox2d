# Worlds and bodies

A `World` owns the native Box2D simulation. Closing a world destroys it and
invalidates every `Body`, `Shape`, `Chain`, and `Joint` that refers to it;
using a stale handle raises `InvalidHandleError` or `WorldClosedError`.

```python
from pybox2d import BodyDef, BodyType, RigidBody, World, WorldDef

world = World(WorldDef(gravity=(0.0, -10.0)))
body: RigidBody = world.create_body(
    BodyDef(type=BodyType.DYNAMIC, position=(0.0, 4.0))
)
```

`RigidBody` is an alias for `Body`; both names refer to the same handle type.
Body properties such as `position`, `angle`, `linear_velocity`,
`angular_velocity`, and damping are exposed as Python properties. Forces and
impulses are applied with `apply_force`, `apply_force_to_center`,
`apply_torque`, `apply_linear_impulse`, and `apply_angular_impulse`.

## Context manager

```python
from pybox2d import BodyDef, BodyType, World

with World() as world:
    body = world.create_body(BodyDef(type=BodyType.DYNAMIC))
```
