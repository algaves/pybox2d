# Falling box

```python
from pybox2d import BodyDef, BodyType, Circle, RigidBody, ShapeDef, World

world = World(gravity=(0.0, -9.81))
ground = world.create_body(BodyDef())
ground.create_box(10.0, 0.5)

box: RigidBody = world.create_body(
    BodyDef(type=BodyType.DYNAMIC, position=(0.0, 5.0))
)
box.create_circle(Circle(radius=0.5), ShapeDef())

for _ in range(120):
    world.step(1.0 / 60.0)

print(box.position)
world.close()
```

The runnable version lives in `examples/falling_box.py`.
