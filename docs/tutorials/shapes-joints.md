# Shapes and joints

Shapes are created on bodies from shape geometry and a `ShapeDef`:

```python
from pybox2d import ShapeDef, make_box

defn = ShapeDef(density=1.0)
body.create_circle(Circle(radius=0.5), defn)
body.create_box(1.0, 0.25, defn)
body.create_polygon(make_box(1.0, 1.0), defn)
```

Chains are created at the world level:

```python
from pybox2d import ChainDef

chain = world.create_chain(
    body, ChainDef(points=[(-5.0, 0.0), (0.0, -1.0), (5.0, 0.0)])
)
```

Joints connect two bodies. Local frames are `(x, y, angle_radians)` tuples
measured from each body's origin:

```python
from pybox2d import RevoluteJointDef

joint = world.create_revolute_joint(
    RevoluteJointDef(
        body_a=ground,
        body_b=arm,
        local_frame_a=(0.0, 0.0, 0.0),
        local_frame_b=(-1.0, 0.0, 0.0),
        enable_motor=True,
        motor_speed=2.0,
        max_motor_torque=10.0,
    )
)
joint.motor_enabled = True
joint.limits = (-1.0, 1.0)
joint.limit_enabled = True
```

Joint subclasses (`RevoluteJoint`, `DistanceJoint`, `PrismaticJoint`,
`WeldJoint`, `WheelJoint`, `MotorJoint`, `MoverJoint`, `PogoJoint`,
`FilterJoint`) inherit the common `Joint` API and expose type-specific
properties.
