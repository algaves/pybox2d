# Quickstart

```python
from pybox2d import BodyDef, BodyType, Circle, RigidBody, ShapeDef, World

world = World(gravity=(0.0, -9.81))
ground = world.create_body(BodyDef())
ground.create_box(10.0, 0.5)

ball: RigidBody = world.create_body(
    BodyDef(type=BodyType.DYNAMIC, position=(0.0, 5.0))
)
ball.create_circle(Circle(radius=0.5), ShapeDef())

for _ in range(120):
    world.step(1.0 / 60.0)

print(ball.position)
world.close()
```

Vectors (`Vec2`) behave like 2-element sequences and support arithmetic. All
lengths use Box2D's meters convention and angles are in radians. `RigidBody`
is the public alias of `Body`; both refer to the same handle type.
