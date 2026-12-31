# Queries and events

## Spatial queries

```python
from pybox2d import QueryFilter

hit = world.cast_ray_closest(origin=(0.0, 5.0), translation=(0.0, -10.0))
if hit is not None:
    shape, point, normal, fraction = hit

shapes = world.overlap_aabb((-2.0, -2.0), (2.0, 2.0))
filtered = world.overlap_aabb(
    (-2.0, -2.0), (2.0, 2.0), QueryFilter(category_bits=1, mask_bits=1)
)
```

Both queries accept an optional `QueryFilter`.

## Events

Box2D buffers events during a step so application code can react safely after
the step completes:

```python
for _ in range(120):
    world.step(1.0 / 60.0)
    begins, ends, hits = world.contact_events()
    sensor_begins, sensor_ends = world.sensor_events()
    moves = world.body_events()
    joint_events = world.joint_events()
```

Enable event reporting on shapes via `ShapeDef(enable_contact_events=True,
enable_sensor_events=True, enable_hit_events=True)`.

## Snapshots

```python
image = world.get_snapshot()
world.step(1.0)
world.restore_snapshot(image)
```
